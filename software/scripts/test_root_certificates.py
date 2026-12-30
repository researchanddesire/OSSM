#!/usr/bin/env python3
"""The root certificates that the OSSM trusts: the list (certs/roots.pem), the
script that makes it (root_certificates.py) and the check that every build runs
(certificate_bundle_check.py). The native test test_root_certificates says which
roots must be in the list and which must stay out.
"""
import contextlib
import datetime
import io
import re
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

FIRMWARE = Path(__file__).resolve().parents[1] / "firmware"
sys.path.insert(0, str(FIRMWARE))
import root_certificates as certificates  # noqa: E402

TEXT = certificates.LIST.read_text(encoding="utf-8")
ROOTS = certificates.read(TEXT)
SECOND = datetime.timedelta(seconds=1)
DAY = datetime.timedelta(days=1)


def named(name):
    return next(root for root in ROOTS if root.name == name)


def bundle(roots):
    """A list as ESP-IDF's gen_crt_bundle.py puts it into a build."""
    return len(roots).to_bytes(2, "big") + b"".join(
        len(root.subject).to_bytes(2, "big") + len(root.key).to_bytes(2, "big")
        + root.subject + root.key
        for root in sorted(roots, key=lambda root: root.subject))


class TheList(unittest.TestCase):
    def test_it_is_what_the_script_writes(self):
        # So the names, days and fingerprints between the certificates are right.
        self.assertTrue(TEXT.endswith(certificates.blocks(ROOTS)))
        self.assertEqual(set(re.findall(r"-----(?:BEGIN|END) ([^-]+)-----", TEXT)),
                         {"CERTIFICATE"})

    def test_it_may_go_into_a_build_of_this_commit(self):
        committed = certificates.commit_time(FIRMWARE)
        self.assertIsNotNone(committed, "run this in a checkout")
        self.assertEqual(certificates.problems(bundle(ROOTS), TEXT, committed), [])

    def test_the_brokers_next_roots_are_the_ones_digicert_publishes(self):
        # https://www.digicert.com/kb/digicert-root-certificates.htm
        self.assertEqual(
            named("DigiCert TLS RSA4096 Root G5").hash,
            "371a00dc0533b3721a7eeb40e8419e70799d2b0a0f2c1d80693165f7cec4ad75")
        self.assertEqual(
            named("DigiCert TLS ECC P384 Root G5").hash,
            "018e13f0772532cf809bd1b17281867283fc48c6e13be9c69812854a490c1b05")


class TheRule(unittest.TestCase):
    def test_which_roots_the_script_takes(self):
        now = datetime.datetime(2030, 1, 1, tzinfo=datetime.timezone.utc)

        def roots(where, *names, end=now + DAY):
            return [types.SimpleNamespace(name=name, key_hash=name, end=end, where=where)
                    for name in names]

        needed = {name: name for name in ("needed", "new", "needed, ended")}
        with mock.patch.dict(certificates.NEEDED_ROOTS, needed, clear=True):
            chosen = certificates.choose(
                mozilla=roots("Mozilla", "needed", "new", "in both", "in our file",
                              "another authority's new one"),
                esp_idf=roots("ESP-IDF", "needed", "in both", "common", "dropped")
                + roots("ESP-IDF", "common, ended", end=now - DAY),
                common={"common", "common, ended"},
                present=roots("our file", "in our file", "dropped later")
                + roots("our file", "needed, ended", end=now - DAY),
                now=now)
        self.assertEqual({root.name: root.where for root in chosen}, {
            "needed": "Mozilla", "new": "Mozilla", "in both": "Mozilla",
            "in our file": "Mozilla", "common": "ESP-IDF"})


class EveryBuild(unittest.TestCase):
    def test_another_list_does_not_pass(self):
        first, second, *others = ROOTS
        swapped = types.SimpleNamespace(subject=first.subject, key=second.key)
        for wrong in (ROOTS[1:], [*ROOTS, swapped], [swapped, second, *others], []):
            with self.subTest(len(wrong)):
                self.assertRegex(
                    " ".join(certificates.problems(bundle(wrong), TEXT, None)),
                    "^The list in this build is not the one in certs/roots.pem")
        self.assertEqual(certificates.problems(bundle(ROOTS), TEXT, None), [])

    def test_each_missing_root_is_named(self):
        for name in certificates.NEEDED_ROOTS:
            with self.subTest(name):
                rest = [root for root in ROOTS if root.name != name]
                self.assertEqual(
                    certificates.problems(bundle(rest), certificates.blocks(rest), None),
                    [f"certs/roots.pem lacks {name}: our servers lead there or may "
                     "lead there."])

    def test_an_ended_root_stops_only_commits_made_after_its_end(self):
        def problems(root, committed):
            return certificates.problems(
                bundle([root]), certificates.blocks([root]), committed)[1:]

        needed = certificates.NEEDED_ROOTS.values()
        ours = next(root for root in ROOTS if root.key_hash in needed)
        other = next(root for root in ROOTS if root.key_hash not in needed)
        for root, advice in (
                (ours, "Look at what our servers send before you take it out"),
                (other, "Take it out of certs/roots.pem")):
            with self.subTest(root.name):
                self.assertEqual(problems(root, root.end - SECOND), [])
                self.assertEqual(problems(root, None), [])
                self.assertEqual(problems(root, root.end + SECOND), [
                    f"{root.name} had ended ({root.end.date()}) when this commit was "
                    f"made. {advice}: docs/root-certificates.md"])
                with mock.patch.object(
                        certificates, "NEEDED_AFTER_THEIR_END", {root.name}):
                    self.assertEqual(problems(root, root.end + SECOND), [])

    def test_the_reminder_comes_in_time(self):
        def reminder(text, day):
            return certificates.reminder(text, day) or ""

        first = min(root.end for root in ROOTS)
        self.assertIn(f" ends {first.date()}", reminder(TEXT, first - 89 * DAY))
        self.assertNotIn(" ends ", reminder(TEXT, first - 91 * DAY))
        header = TEXT.split("-----BEGIN")[0]
        made = datetime.datetime(*map(int, re.search(
            r"certifi (\d+)\.(\d+)\.(\d+)", header).groups()), tzinfo=datetime.timezone.utc)
        self.assertEqual(reminder(header, made + 399 * DAY), "")
        self.assertRegex(reminder(header, made + 401 * DAY),
                         f"^Renew the root certificates .* the list is of {made.date()}$")

    def test_the_check_runs_before_an_image_is_linked(self):
        path = FIRMWARE / "certificate_bundle_check.py"
        actions = {}
        with tempfile.TemporaryDirectory() as folder:
            env = types.SimpleNamespace(
                subst=lambda name: {"$PROJECT_DIR": str(FIRMWARE), "$BUILD_DIR": folder}[name],
                AddPreAction=lambda target, action: actions.update({target: action}))
            exec(compile(path.read_text(encoding="utf-8"), str(path), "exec"),
                 {"Import": lambda name: None, "env": env})
            self.assertEqual(list(actions), ["$BUILD_DIR/${PROGNAME}.elf"])
            check, = actions.values()
            for roots, result, text in ((ROOTS, 0, f"complete ({len(ROOTS)} roots)"),
                                        (ROOTS[1:], 1, "is not the one in certs/roots.pem")):
                Path(folder, "x509_crt_bundle").write_bytes(bundle(roots))
                said = io.StringIO()
                with contextlib.redirect_stdout(said), contextlib.redirect_stderr(said):
                    self.assertEqual(check([], [], env), result)
                self.assertIn(text, said.getvalue())

    def test_an_old_build_folder_gets_the_new_list(self):
        with tempfile.TemporaryDirectory() as folder:
            env = types.SimpleNamespace(subst=lambda name: folder)
            made = Path(folder, "x509_crt_bundle")
            with contextlib.redirect_stdout(io.StringIO()):
                certificates.drop_outdated(env)
                made.write_bytes(bundle(ROOTS))
                certificates.drop_outdated(env)
                self.assertTrue(made.exists())
                made.write_bytes(bundle(ROOTS[1:]))
                certificates.drop_outdated(env)
                self.assertFalse(made.exists())
        self.assertRegex((FIRMWARE / "firmware_build_metadata.py").read_text(encoding="utf-8"),
                         r"(?m)^drop_outdated\(env\)$")

    def test_every_profile_runs_the_check(self):
        settings = (FIRMWARE / "platformio.ini").read_text(encoding="utf-8")
        profiles = dict(re.findall(r"^\[(.+)\]\n((?:(?!\[).*\n?)*)", settings, re.M))
        common = profiles.pop("common")
        self.assertIn("pre:firmware_build_metadata.py", common)
        self.assertIn("post:certificate_bundle_check.py", common)
        for name, profile in profiles.items():
            if "extra_scripts" in profile:
                # Its own scripts replace the common ones, so it may not link an image.
                self.assertNotRegex(profile, r"(?m)^extends|espidf", name)
            if "espidf" in profile:
                self.assertRegex(profile, r"(?m)^extends = common$", name)

    def test_every_configuration_takes_this_list_alone(self):
        for name in ("defaults", "development", "production", "staging"):
            lines = (FIRMWARE / f"sdkconfig.{name}").read_text(encoding="utf-8").splitlines()
            for line in ("CONFIG_MBEDTLS_CERTIFICATE_BUNDLE_DEFAULT_NONE=y",
                         "CONFIG_MBEDTLS_CUSTOM_CERTIFICATE_BUNDLE=y",
                         'CONFIG_MBEDTLS_CUSTOM_CERTIFICATE_BUNDLE_PATH="certs/roots.pem"',
                         # An OSSM that was off for years must not refuse a server
                         # because of its own clock.
                         "# CONFIG_MBEDTLS_HAVE_TIME_DATE is not set"):
                self.assertIn(line, lines, name)


class BrokerConnection(unittest.TestCase):
    def test_only_the_list_decides_whom_the_client_trusts(self):
        found = []
        for path in sorted((FIRMWARE / "src").rglob("*")):
            if path.suffix not in {".cpp", ".h", ".hpp", ".inc"}:
                continue
            text = path.read_text(encoding="utf-8", errors="replace")
            if "esp_mqtt_client_config_t" not in text and "BEGIN CERTIFICATE" not in text:
                continue
            found += [f"{path.name}: {line.strip()}" for line in text.splitlines()
                      if re.search(r"cert_pem|crt_bundle_attach|use_global_ca_store"
                                   r"|skip_cert_common_name_check|BEGIN CERTIFICATE", line)]
        self.assertEqual(found, ["mqtt.cpp: .crt_bundle_attach = "
                                 "firmware::tls::attachBundleFastGroups,"])


if __name__ == "__main__":
    unittest.main()
