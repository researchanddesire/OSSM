"""Offered updates through the OSSM's own signature check, on the host.

The firmware's FirmwareProvenance.h and FirmwareUpdateProtocol.h are compiled
unchanged with fixture.cpp, except that the staging release key slot trusts a
P-256 key made for this run only. Tokens come from the publisher's own
create_provenance (`.github/scripts`) with that key, so the claims the release
job writes are the claims the OSSM checks. No release key, network or device is
used; every key lives in a temporary directory.

Needs a C++17 compiler with sanitizers, OpenSSL (command line and libcrypto)
and the native test dependencies: run `pio test -e test` first.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
import unittest
from dataclasses import dataclass
from pathlib import Path
from unittest import mock

FIRMWARE = Path(__file__).resolve().parents[2]
REPOSITORY = FIRMWARE.parents[1]
HERE = Path(__file__).resolve().parent
LIBRARY = FIRMWARE / "lib/FirmwareUpdateProtocol/src"
ARDUINO_JSON = FIRMWARE / ".pio/libdeps/test/ArduinoJson/src"
sys.path.insert(0, str(REPOSITORY / ".github/scripts"))

import publish_immutable_firmware as publisher  # noqa: E402

TEST_KEY_ID = "rd-fw-test-throwaway"
STORAGE = (
    "https://meuaxbjzqrszxdvmacug.supabase.co/storage/v1/object/public/"
    "ossm-firmware/releases/1.0.35/0123456789ab/v2"
)
BUILD_SHA = "0123456789abcdef0123456789abcdef01234567"


@dataclass(frozen=True)
class Key:
    private_pem: str
    public_pem: str
    fingerprint: str


def openssl(*arguments: str) -> bytes:
    return subprocess.run(
        ["openssl", *arguments], check=True, capture_output=True
    ).stdout


def make_key(directory: Path, name: str) -> Key:
    path = str(directory / f"{name}.pem")
    openssl("genpkey", "-algorithm", "EC", "-pkeyopt", "ec_paramgen_curve:P-256", "-out", path)
    public_pem = openssl("pkey", "-in", path, "-pubout").decode()
    public_der = openssl("pkey", "-in", path, "-pubout", "-outform", "DER")
    return Key(Path(path).read_text(), public_pem, hashlib.sha256(public_der).hexdigest())


def check_trusting(key: Key) -> str:
    """The firmware's check with its staging key slot holding `key`."""
    source = (LIBRARY / "FirmwareProvenance.h").read_text()
    pem = re.search(
        r'(STAGING_PUBLIC_KEY = R"KEY\()(-----BEGIN PUBLIC KEY-----\n.*?'
        r'-----END PUBLIC KEY-----\n)(\)KEY")',
        source,
        re.S,
    )
    kid = re.search(r'(STAGING_KEY_ID = ")([^"]+)(")', source)
    assert pem is not None and kid is not None
    assert TEST_KEY_ID not in source and key.public_pem not in source
    source = source.replace(pem.group(0), pem.group(1) + key.public_pem + pem.group(3), 1)
    return source.replace(kid.group(0), kid.group(1) + TEST_KEY_ID + kid.group(3), 1)


class SignedUpdateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if shutil.which("openssl") is None:
            raise AssertionError("openssl is required")
        if not (ARDUINO_JSON / "ArduinoJson.h").is_file():
            raise AssertionError("run `pio test -e test` first (ArduinoJson)")
        cls.temporary = tempfile.TemporaryDirectory(prefix="ossm-signed-update-")
        cls.directory = Path(cls.temporary.name)
        cls.trusted = make_key(cls.directory, "trusted")
        cls.untrusted = make_key(cls.directory, "untrusted")

        build = cls.directory / "build"
        build.mkdir()
        shutil.copyfile(
            LIBRARY / "FirmwareUpdateProtocol.h", build / "FirmwareUpdateProtocol.h"
        )
        (build / "FirmwareProvenance.h").write_text(check_trusting(cls.trusted))
        compiler = os.environ.get("CXX") or shutil.which("g++") or shutil.which("clang++")
        if compiler is None:
            raise AssertionError("a C++17 compiler is required")
        try:
            crypto = shlex.split(
                subprocess.check_output(
                    ["pkg-config", "--cflags", "--libs", "libcrypto"], text=True
                )
            )
        except (OSError, subprocess.CalledProcessError):
            crypto = ["-lcrypto"]
        cls.binary = cls.directory / "fixture"
        command = [
            compiler, "-std=c++17", "-g", "-O1", "-Wall", "-Wextra", "-Werror",
            # ArduinoJson 7 trips a GCC false positive once inlined. Clang does
            # not know the warning.
            "-Wno-unknown-warning-option", "-Wno-maybe-uninitialized",
            "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            "-DARDUINO_ARCH_ESP32",
            "-I", str(build), "-I", str(HERE / "mocks"), "-isystem", str(ARDUINO_JSON),
            str(HERE / "fixture.cpp"), "-o", str(cls.binary), *crypto,
        ]
        compiled = subprocess.run(command, capture_output=True, text=True)
        if compiled.returncode != 0:
            raise AssertionError(compiled.stdout + compiled.stderr)

        application = bytearray(os.urandom(4096))
        application[0] = 0xE9  # an ESP app image without an appended digest
        application[23] = 0
        other = bytearray(application)
        other[100] ^= 0xFF
        cls.application = cls.artifact("application", "firmware.bin", bytes(application))
        cls.other_application = cls.artifact("application", "other.bin", bytes(other))
        cls.manifest = cls.artifact("manifest", "manifest.json", b"{}\n")

    @classmethod
    def tearDownClass(cls):
        cls.temporary.cleanup()

    @classmethod
    def artifact(cls, role, name, content):
        path = cls.directory / name
        path.write_bytes(content)
        return publisher.Artifact(role, path, 1, role == "application")

    def token(self, *, key=None, application=None, track="staging", device_type="ossm",
              version="1.0.35", hardware_variant="v2", kind="firmware"):
        """What the release job would publish for this build."""
        key = key or self.trusted
        arguments = argparse.Namespace(
            track=track, device_type=device_type, kind=kind, build_sha=BUILD_SHA,
            hardware_variant=hardware_variant,
        )
        with (
            mock.patch.dict(
                os.environ,
                {"FIRMWARE_PROVENANCE_SIGNING_KEY_PEM": key.private_pem,
                 "PATH": os.environ.get("PATH", "")},
                clear=True,
            ),
            mock.patch.dict(
                publisher.PROVENANCE_KEYS, {track: (TEST_KEY_ID, key.fingerprint)}
            ),
        ):
            _, token = publisher.create_provenance(
                arguments, version, self.manifest, application or self.application,
                self.directory / "provenance.json", 5,
            )
        return token

    def offer(self, name, token, **changes):
        case = {
            "name": name, "token": token, "nextHopVersion": "1.0.35",
            "buildSha": BUILD_SHA, "artifacts": [self.offered()],
        }
        case.update(changes)
        return case

    def offered(self, **changes):
        item = {
            "role": "application", "url": f"{STORAGE}/firmware.bin",
            "sha256": self.application.sha256,
            "sizeBytes": self.application.size_bytes, "installOrder": 1,
        }
        item.update(changes)
        return item

    def run_cases(self, cases):
        path = self.directory / "cases.json"
        path.write_text(json.dumps(cases))
        environment = dict(
            os.environ, ASAN_OPTIONS="halt_on_error=1",
            UBSAN_OPTIONS="halt_on_error=1:print_stacktrace=1",
        )
        finished = subprocess.run(
            [str(self.binary), str(path)], capture_output=True, text=True,
            env=environment, timeout=120,
        )
        self.assertEqual(finished.returncode, 0, finished.stderr)
        results = [json.loads(line) for line in finished.stdout.splitlines()]
        self.assertEqual([item["name"] for item in results], [item["name"] for item in cases])
        return results

    def check(self, expected, cases):
        for result in self.run_cases(cases):
            with self.subTest(result["name"]):
                self.assertEqual(result["refusal"], expected)
                # A refusal stores nothing and leaves nothing to install.
                self.assertEqual(result["stored"], 0)
                self.assertEqual(result["signedSha256"], "")

    def test_a_signed_release_is_accepted(self):
        token = self.token()
        v1 = self.token(hardware_variant="v1")
        for result in self.run_cases([
            self.offer("signed", token),
            self.offer("an older release", token, currentVersion="1.0.50"),
            # As the lab's OSSMs change the track.
            self.offer("from the other track", token, reportedTrack="main"),
            self.offer("for a V1 board", v1, board="v1"),
            self.offer("a short build name", token, buildSha=BUILD_SHA[:12]),
        ]):
            with self.subTest(result["name"]):
                self.assertEqual(result["refusal"], "")
                self.assertTrue(result["pending"])
                self.assertEqual(result["stored"], 1)
                self.assertEqual(result["signedSha256"], self.application.sha256)

    def test_no_update_needs_no_signature(self):
        (result,) = self.run_cases([
            self.offer("no update", "", shouldUpdate=False, artifacts=[], nextHopVersion=""),
        ])
        self.assertEqual(result["refusal"], "")
        self.assertEqual(result["stored"], 0)
        self.assertEqual(result["signedSha256"], "")

    def test_an_offer_without_a_signature_is_refused(self):
        self.check("missing-signature", [self.offer("no signature", "")])

    def test_a_signature_that_is_not_ours_for_this_release_is_refused(self):
        token = self.token()
        header, payload, signature = token.split(".")
        vector = json.loads(
            (REPOSITORY / ".github/scripts/firmware_provenance_test_vector.json").read_text()
        )
        self.check("invalid-signature", [
            self.offer("a key we do not know", self.token(key=self.untrusted)),
            self.offer("the published test vector", vector["compactJws"]),
            self.offer("not a token", "not.a.token"),
            self.offer("the staging key for a production release",
                       self.token(track="main"), assignedTrack="main"),
            self.offer("a staging release on the production track", token,
                       assignedTrack="main"),
            self.offer("another device's release", self.token(device_type="radr")),
            self.offer("another version", token, nextHopVersion="1.0.36"),
            self.offer("another build", token, buildSha="fedcba9876543210"),
            self.offer("changed claims",
                       f"{header}.{self.token(version='1.0.36').split('.')[1]}.{signature}"),
        ])

    def test_a_signature_that_does_not_cover_the_file_is_refused(self):
        token = self.token()
        self.check("release-mismatch", [
            self.offer("another kind", token, kind="migration"),
            self.offer("another checksum", token,
                       artifacts=[self.offered(sha256="a" * 64)]),
            self.offer("another size", token,
                       artifacts=[self.offered(sizeBytes=self.application.size_bytes + 1)]),
            self.offer("another image's signature",
                       self.token(application=self.other_application)),
            self.offer("no file", token, artifacts=[]),
        ])
        self.check("unsigned-file", [
            self.offer("a second file", token,
                       artifacts=[self.offered(), self.offered(role="filesystem")]),
        ])

    def test_a_release_for_another_board_is_refused(self):
        self.check("wrong-hardware", [
            self.offer("a V2 release on a V1 board", self.token(), board="v1"),
            self.offer("a V1 release on a V2 board", self.token(hardware_variant="v1")),
            self.offer("a release that names no board",
                       self.token(hardware_variant="default")),
        ])

    def test_a_token_has_one_spelling(self):
        # 64 signature bytes leave 4 unused bits in the last character. Take a
        # signature that uses '-' or '_' too, so the '+' and '/' spelling of
        # the same bytes can be offered.
        for _ in range(64):
            token = self.token()
            if re.search(r"[-_]", token.rsplit(".", 1)[1]):
                break
        header, payload, signature = token.split(".")
        self.assertRegex(signature, r"[-_]")
        self.assertEqual(len(signature), 86)
        alphabet = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_"
        noncanonical = alphabet[alphabet.index(signature[-1]) | 1]
        self.check("invalid-signature", [
            self.offer("padded signature", token + "=="),
            self.offer("data after padding", token + "=AAAA"),
            self.offer("unused bits set", token[:-1] + noncanonical),
            self.offer("standard alphabet",
                       f"{header}.{payload}."
                       + signature.replace("-", "+").replace("_", "/")),
            self.offer("padded payload", f"{header}.{payload}=.{signature}"),
            self.offer("trailing newline", token + "\n"),
            self.offer("a fourth part", token + ".AAAA"),
        ])


if __name__ == "__main__":
    unittest.main()
