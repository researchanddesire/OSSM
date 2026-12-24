import argparse
import hashlib
import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import publish_immutable_firmware as publisher
from publish_immutable_firmware import (
    Artifact,
    ControlPlaneHttpError,
    complete_release_artifacts,
    compatibility_rules,
    parse_artifact,
    positive_int,
    read_version,
    requires_legacy_production_envelope,
    require_release_address,
    select_release_artifacts,
    upload_request_payload,
)


class StandInDashboard:
    """Keeps what it is sent, like the control plane and its file storage.

    From call number `down_from` on it can't be reached. With `lost="answer"`
    that first call still takes effect, but its answer never arrives.
    """

    def __init__(self):
        self.files = {}
        self.sent = []
        self.release = None
        self.lifecycle = None
        self.validations = {}
        self.reach()

    def reach(self, down_from=None, back_at=None, lost="request"):
        self.calls = 0
        self.down_from = down_from
        self.back_at = back_at
        self.lost = lost

    def answer(self, action):
        self.calls += 1
        down = (
            self.down_from is not None
            and self.calls >= self.down_from
            and (self.back_at is None or self.calls < self.back_at)
        )
        if down and not (self.lost == "answer" and self.calls == self.down_from):
            raise OSError("connection lost")
        result = action()
        if down:
            raise OSError("connection lost")
        return result

    def request_json(self, url, _token, payload):
        action = {
            "uploads": self.uploads,
            "releases": self.releases,
            "validations": self.validation,
        }[url.rsplit("/", 1)[1]]
        return self.answer(lambda: action(payload))

    def upload_file(self, url, content, _content_type):
        def store():
            name = url.rsplit("/", 1)[1]
            self.sent.append(name)
            self.files[name] = content

        self.answer(store)

    def verify_public_object(self, url, sha256, size_bytes):
        def read():
            content = self.files[url.rsplit("/", 1)[1]]
            if (hashlib.sha256(content).hexdigest(), len(content)) != (
                sha256,
                size_bytes,
            ):
                raise RuntimeError(f"SHA-256 mismatch for {url}")
            return content

        return self.answer(read)

    def uploads(self, payload):
        uploads = []
        for artifact in payload["artifacts"]:
            name = artifact["filename"]
            stored = self.files.get(name)
            described = artifact
            if stored is not None:
                described = {
                    "sha256": hashlib.sha256(stored).hexdigest(),
                    "sizeBytes": len(stored),
                }
                signed_anew = name == "provenance.json" and "provenance" in payload
                if described["sha256"] != artifact["sha256"] and not signed_anew:
                    raise publisher.ControlPlaneHttpError(409, "Immutable object")
            uploads.append(
                {
                    "filename": name,
                    "sha256": described["sha256"],
                    "sizeBytes": described["sizeBytes"],
                    "objectPath": f"releases/1.2.3/abcdef0/{name}",
                    "publicUrl": f"https://acjajruwevyyatztbkdf.supabase.co/storage/v1/object/public/ossm-firmware/releases/{name}",
                    "signedUrl": None
                    if stored is not None
                    else f"https://upload.invalid/{name}",
                    "alreadyExists": stored is not None,
                }
            )
        return {"objectPrefix": "releases/1.2.3/abcdef0", "uploads": uploads}

    def releases(self, payload):
        if self.release is None:
            self.release = payload
            self.lifecycle = "validating"
        elif self.release != payload:
            raise publisher.ControlPlaneHttpError(409, "Immutable release conflict")
        return {"releaseId": "release-id", "lifecycle": self.lifecycle}

    def validation(self, payload):
        self.validations[payload["layer"]] = payload["status"]
        if payload["status"] == "failed":
            self.lifecycle = "failed"
        return {}


class RepeatedReleaseTests(unittest.TestCase):
    """A publish job that broke off can be started again."""

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        version_file = self.root / "Version.h"
        version_file.write_text('#define VERSION "1.2.3"\n', encoding="utf-8")
        artifacts = []
        for role, filename, order, installable in (
            ("application", "firmware.bin", 1, True),
            ("bootloader", "bootloader.bin", 2, False),
            ("partitions", "partitions.bin", 3, False),
            ("web-installer", "web-installer.bin", 4, False),
        ):
            path = self.root / filename
            path.write_bytes(filename.encode())
            artifacts.append(publisher.Artifact(role, path, order, installable))
        self.args = argparse.Namespace(
            device_type="ossm",
            hardware_variant="v2",
            min_flash_size_bytes=16777216,
            track="main",
            build_sha="abcdef0",
            version_file=version_file,
            kind="firmware",
            artifact=artifacts,
        )
        self.attempts = 0

    def publish(self, dashboard):
        self.attempts += 1

        def create_provenance(*arguments):
            path, order = arguments[-2:]
            token = f"token.of.attempt-{self.attempts}"
            path.write_bytes(publisher.json_bytes({"provenance": token}))
            return publisher.Artifact("provenance", path, order, False), token

        with (
            mock.patch.dict(
                os.environ,
                {
                    "FIRMWARE_PUBLISH_TOKEN": "test-token",
                    "RUNNER_TEMP": str(self.root / f"runner-{self.attempts}"),
                },
                clear=True,
            ),
            mock.patch.multiple(
                publisher,
                request_json=dashboard.request_json,
                upload_file=dashboard.upload_file,
                verify_public_object=dashboard.verify_public_object,
                create_provenance=create_provenance,
            ),
        ):
            return publisher.publish(self.args)

    def test_a_release_that_broke_off_can_be_published_again(self):
        whole = StandInDashboard()
        self.publish(whole)
        # 1 upload request, 7 files sent and checked, the release, 3 results.
        self.assertEqual(whole.calls, 19)
        for lost in ("request", "answer"):
            for down_from in range(1, whole.calls + 1):
                with self.subTest(lost=lost, down_from=down_from):
                    dashboard = StandInDashboard()
                    dashboard.reach(down_from=down_from, lost=lost)
                    with self.assertRaises(OSError):
                        self.publish(dashboard)
                    dashboard.reach()
                    self.assertEqual(self.publish(dashboard), "release-id")

                    self.assertEqual(sorted(dashboard.sent), sorted(whole.files))
                    self.assertEqual(
                        dashboard.validations,
                        {"build": "success", "unit": "success", "integration": "success"},
                    )
                    stored = json.loads(dashboard.files["provenance.json"])
                    self.assertEqual(
                        dashboard.release["provenance"], stored["provenance"]
                    )
                    for artifact in dashboard.release["artifacts"]:
                        content = dashboard.files[artifact["objectPath"].split("/")[-1]]
                        self.assertEqual(
                            (artifact["sha256"], artifact["sizeBytes"]),
                            (hashlib.sha256(content).hexdigest(), len(content)),
                        )

    def test_a_release_marked_as_failed_is_not_published_again(self):
        """The dashboard never offers it, so the job must not end green."""
        dashboard = StandInDashboard()
        dashboard.reach(down_from=18, back_at=19)
        with self.assertRaises(OSError):
            self.publish(dashboard)
        self.assertEqual(dashboard.lifecycle, "failed")
        dashboard.reach()
        with self.assertRaisesRegex(RuntimeError, "under a new version"):
            self.publish(dashboard)

    def test_a_stored_image_is_checked_against_the_built_one(self):
        """Only the provenance may differ from the file of this attempt."""
        application = self.args.artifact[0]
        other = b"another image"
        upload = {
            "filename": application.filename,
            "sha256": hashlib.sha256(other).hexdigest(),
            "sizeBytes": len(other),
            "publicUrl": f"https://public.invalid/{application.filename}",
            "signedUrl": None,
            "alreadyExists": True,
        }
        dashboard = StandInDashboard()
        dashboard.files[application.filename] = other
        with (
            mock.patch.object(
                publisher, "verify_public_object", dashboard.verify_public_object
            ),
            self.assertRaisesRegex(RuntimeError, "SHA-256 mismatch"),
        ):
            publisher.store_artifacts({"uploads": [upload]}, [application])


class PublisherTests(unittest.TestCase):
    def test_reads_numeric_semantic_version(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "Version.h"
            path.write_text('#define VERSION "1.2.3"\n')
            self.assertEqual(read_version(path), "1.2.3")

    def test_rejects_missing_artifact(self):
        with self.assertRaises(argparse.ArgumentTypeError):
            parse_artifact("application:missing.bin:1:true")

    def test_parses_installable_artifact(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "firmware.bin"
            path.write_bytes(b"firmware")
            artifact = parse_artifact(f"application:{path}:2:true")
            self.assertTrue(artifact.installable)
            self.assertEqual(artifact.install_order, 2)
            self.assertEqual(artifact.sha256, "c3bf47ea1f4a4a605470313cacb3a44f4a461f68c6faeab07e737610cb5ac835")

    def test_adds_physical_flash_compatibility_rule(self):
        self.assertEqual(
            compatibility_rules(positive_int("16777216")),
            [{"minFlashSizeBytes": 16_777_216}],
        )
        self.assertEqual(compatibility_rules(None), [])

    def test_rejects_non_positive_flash_size(self):
        with self.assertRaises(argparse.ArgumentTypeError):
            positive_int("0")

    def test_upload_request_includes_release_kind(self):
        with tempfile.TemporaryDirectory() as directory:
            firmware = Path(directory) / "firmware.bin"
            firmware.write_bytes(b"firmware")
            payload = upload_request_payload(
                argparse.Namespace(
                    track="staging",
                    device_type="ossm",
                    hardware_variant="v2",
                    build_sha="abcdef0",
                    kind="firmware",
                ),
                "1.2.3",
                [Artifact("application", firmware, 1, True)],
                "test.token.value",
            )
        self.assertEqual(payload["kind"], "firmware")
        self.assertEqual(payload["provenance"], "test.token.value")
        self.assertEqual(payload["hardwareVariant"], "v2")

    def test_web_installer_is_published_but_not_installable(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            firmware = root / "firmware.bin"
            installer = root / "web-installer.bin"
            firmware.write_bytes(b"firmware")
            installer.write_bytes(b"installer")
            installable, published = select_release_artifacts(
                [
                    Artifact("application", firmware, 1, True),
                    Artifact("web-installer", installer, 4, False),
                ]
            )
        self.assertEqual([artifact.role for artifact in installable], ["application"])
        self.assertEqual(
            [artifact.role for artifact in published],
            ["application", "web-installer"],
        )

    def test_rejects_installable_web_installer(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            firmware = root / "firmware.bin"
            installer = root / "web-installer.bin"
            firmware.write_bytes(b"firmware")
            installer.write_bytes(b"installer")
            with self.assertRaisesRegex(RuntimeError, "non-installable"):
                select_release_artifacts(
                    [
                        Artifact("application", firmware, 1, True),
                        Artifact("web-installer", installer, 4, True),
                    ]
                )

    def test_requires_one_web_installer(self):
        with tempfile.TemporaryDirectory() as directory:
            firmware = Path(directory) / "firmware.bin"
            firmware.write_bytes(b"firmware")
            with self.assertRaisesRegex(RuntimeError, "exactly one"):
                select_release_artifacts(
                    [Artifact("application", firmware, 1, True)]
                )

    def test_rejects_a_second_installable_file(self):
        with tempfile.TemporaryDirectory() as directory:
            files = {}
            for name in ("firmware.bin", "littlefs.bin", "web-installer.bin"):
                files[name] = Path(directory) / name
                files[name].write_bytes(name.encode())
            for role in ("filesystem", "partitions"):
                with self.assertRaisesRegex(RuntimeError, "only the signed"):
                    select_release_artifacts(
                        [
                            Artifact("application", files["firmware.bin"], 1, True),
                            Artifact(role, files["littlefs.bin"], 2, True),
                            Artifact(
                                "web-installer", files["web-installer.bin"], 4, False
                            ),
                        ]
                    )

    def test_a_release_is_in_the_storage_of_its_track(self):
        path = "/storage/v1/object/public/ossm-firmware/releases/a/firmware.bin"
        production = "https://acjajruwevyyatztbkdf.supabase.co"
        staging = "https://meuaxbjzqrszxdvmacug.supabase.co"
        require_release_address("main", "ossm", production + path)
        require_release_address("staging", "ossm", staging + path)
        for track, url in (
            ("main", staging + path),
            ("staging", production + path),
            ("main", "https://firmware.example.com" + path),
            ("main", production.replace("https", "http") + path),
            ("main", production + path.replace("ossm-", "radr-")),
            ("main", production + path.replace("releases", "uploads")),
        ):
            with self.assertRaisesRegex(RuntimeError, "release storage"):
                require_release_address(track, "ossm", url)

    def test_release_includes_manifest_and_provenance(self):
        application = Artifact("application", Path("firmware.bin"), 1, True)
        manifest = Artifact("manifest", Path("manifest.json"), 5, False)
        provenance = Artifact("provenance", Path("provenance.json"), 7, False)
        self.assertEqual(
            [
                artifact.role
                for artifact in complete_release_artifacts(
                    [application], manifest, provenance
                )
            ],
            ["application", "manifest", "provenance"],
        )

    def test_legacy_envelope_is_limited_to_old_production_schema(self):
        old_schema = ControlPlaneHttpError(
            400,
            '{"issues":[{"code":"invalid_value","values":'
            '["application","manifest","release"],"path":'
            '["artifacts",6,"role"]}]}',
        )
        self.assertTrue(requires_legacy_production_envelope("main", old_schema))
        self.assertFalse(requires_legacy_production_envelope("staging", old_schema))
        self.assertFalse(
            requires_legacy_production_envelope(
                "main",
                ControlPlaneHttpError(
                    400,
                    '{"issues":[{"code":"invalid_value","values":'
                    '["application","provenance"],"path":'
                    '["artifacts",6,"role"]}]}',
                ),
            )
        )


if __name__ == "__main__":
    unittest.main()
