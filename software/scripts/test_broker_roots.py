#!/usr/bin/env python3
"""The OSSM trusts the broker through the firmware's list of root certificates.

DigiCert retires the root that the broker's certificate leads to today, so an
OSSM may not depend on that one alone (researchanddesire/rad-app#3769). These
checks hold the added certificates to the fingerprints DigiCert publishes, try
the check that every build runs on its list, read the roots that ESP-IDF
brings, and look in the sources for another place that hands the MQTT client a
certificate of its own. Run them after a build, which installs ESP-IDF.
"""
import base64
import datetime
import hashlib
import os
import re
import types
import unittest
from pathlib import Path

FIRMWARE = Path(__file__).resolve().parents[1] / "firmware"
ADDED = FIRMWARE / "certs" / "digicert-g5.pem"
# https://www.digicert.com/kb/digicert-root-certificates.htm
FINGERPRINTS = {
    "DigiCert TLS RSA4096 Root G5":
        "371a00dc0533b3721a7eeb40e8419e70799d2b0a0f2c1d80693165f7cec4ad75",
    "DigiCert TLS ECC P384 Root G5":
        "018e13f0772532cf809bd1b17281867283fc48c6e13be9c69812854a490c1b05",
}


def certificates(text):
    return [base64.b64decode(body) for body in re.findall(
        "-----BEGIN CERTIFICATE-----(.*?)-----END CERTIFICATE-----", text, re.S)]


def children(der):
    """The elements inside a DER element, each with its own header."""
    def element(position):
        length, start = der[position + 1], position + 2
        if length & 0x80:
            start += length & 0x7F
            length = int.from_bytes(der[position + 2:start], "big")
        return start, start + length
    position, end = element(0)
    found = []
    while position < end:
        following = element(position)[1]
        found.append(der[position:following])
        position = following
    return found


def fields(certificate):
    """Subject, key and the last day of a certificate."""
    # version, serial number, signature, issuer, validity, subject, key
    parts = children(children(certificate)[0])
    end = children(parts[4])[1]
    form = {0x17: "%y%m%d%H%M%SZ", 0x18: "%Y%m%d%H%M%SZ"}[end[0]]
    return parts[5], parts[6], datetime.datetime.strptime(end[2:].decode(), form)


def subject_and_key(certificate):
    return fields(certificate)[:2]


def root_list(roots):
    return len(roots).to_bytes(2, "big") + b"".join(
        len(subject).to_bytes(2, "big") + len(key).to_bytes(2, "big") + subject + key
        for subject, key in roots)


def build_check(actions):
    """certificate_bundle_check.py, as a build loads it."""
    script = {
        "Import": lambda name: None,
        "env": types.SimpleNamespace(
            AddPreAction=lambda target, action: actions.append((target, action))),
    }
    path = FIRMWARE / "certificate_bundle_check.py"
    exec(compile(path.read_text(encoding="utf-8"), str(path), "exec"), script)
    return script


def esp_idf_roots():
    """The roots of the ESP-IDF that builds use, or None before the first build."""
    lock = (FIRMWARE / "dependencies.lock").read_text(encoding="utf-8")
    version = re.search(r"type: idf\n +version: (\S+)", lock).group(1)
    home = Path(os.environ.get("PLATFORMIO_CORE_DIR", Path.home() / ".platformio"))
    for framework in sorted((home / "packages").glob("framework-espidf*")):
        if (framework / "version.txt").read_text(encoding="utf-8").strip() == version:
            path = framework / "components/mbedtls/esp_crt_bundle/cacrt_all.pem"
            return certificates(path.read_text(encoding="utf-8"))
    return None


class AddedRoots(unittest.TestCase):
    def test_file_holds_digicerts_roots_and_nothing_else(self):
        text = ADDED.read_text(encoding="ascii")
        found = certificates(text)
        self.assertEqual({hashlib.sha256(der).hexdigest() for der in found},
                         set(FINGERPRINTS.values()))
        self.assertEqual(len(found), len(FINGERPRINTS))
        for der in found:
            name = subject_and_key(der)[0].decode("latin-1")
            fingerprint = hashlib.sha256(der).hexdigest()
            self.assertTrue(any(name.endswith(known) and value == fingerprint
                                for known, value in FINGERPRINTS.items()), name)
        self.assertEqual(set(re.findall(r"-----(?:BEGIN|END) ([^-]+)-----", text)),
                         {"CERTIFICATE"})

    def test_they_are_good_for_another_five_years(self):
        for der in certificates(ADDED.read_text(encoding="ascii")):
            subject, _, end = fields(der)
            left = end - datetime.datetime.now()
            self.assertGreater(left, datetime.timedelta(days=5 * 365), subject)


class EspIdfRoots(unittest.TestCase):
    """The roots our servers need, as ESP-IDF brings them."""

    def test_each_is_there_and_has_not_ended(self):
        brought = esp_idf_roots()
        if brought is None and "CI" not in os.environ:
            self.skipTest("ESP-IDF is not installed yet: build once")
        self.assertIsNotNone(brought, "run this after a build, which installs ESP-IDF")
        roots = {}
        for der in brought:
            subject, key, end = fields(der)
            roots[hashlib.sha256(key).hexdigest()] = subject.decode("latin-1"), end
        for name, key in build_check([])["NEEDED_ROOTS"].items():
            with self.subTest(name):
                self.assertIn(key, roots)
                subject, end = roots[key]
                self.assertIn(name, subject)
                self.assertGreater(end, datetime.datetime.now(),
                                   "No server can lead to it any more: look at what "
                                   "ours send, then take it off the list")


class BuildCheck(unittest.TestCase):
    """certificate_bundle_check.py, on lists made here."""

    def setUp(self):
        self.actions = []
        self.script = build_check(self.actions)
        self.added = ADDED.read_text(encoding="ascii")
        self.new = [subject_and_key(der) for der in certificates(self.added)]
        self.old = [(b"an older root", b"its key"), (b"today's root", b"today's key")]
        self.script["NEEDED_ROOTS"] = {
            name.decode(): hashlib.sha256(key).hexdigest() for name, key in self.old}

    def missing(self, roots, added=None):
        return self.script["missing_roots"](
            root_list(roots), self.added if added is None else added)

    def test_complete_list_passes(self):
        other = (b"another root", b"another key")
        self.assertEqual(self.missing([other, *self.new, *self.old]), [])

    def test_each_missing_root_is_named(self):
        self.assertEqual(self.missing([*self.old, self.new[1]]),
                         ["root 1 of certs/digicert-g5.pem"])
        self.assertEqual(self.missing(self.old),
                         ["root 1 of certs/digicert-g5.pem",
                          "root 2 of certs/digicert-g5.pem"])
        self.assertEqual(self.missing([*self.new, self.old[0]]), ["today's root"])
        self.assertEqual(self.missing([*self.new, self.old[1]]), ["an older root"])

    def test_a_name_with_another_key_does_not_count(self):
        swapped = [(self.new[0][0], b"another key"), self.new[1], *self.old]
        self.assertEqual(self.missing(swapped), ["root 1 of certs/digicert-g5.pem"])
        swapped = [*self.new, self.old[0], (self.old[1][0], b"another key")]
        self.assertEqual(self.missing(swapped), ["today's root"])

    def test_an_empty_file_does_not_pass(self):
        self.assertEqual(self.missing([*self.new, *self.old], added=""),
                         ["a root in certs/digicert-g5.pem"])

    def test_it_runs_before_every_image_is_linked(self):
        self.assertEqual([target for target, _ in self.actions],
                         ["$BUILD_DIR/${PROGNAME}.elf"])
        settings = (FIRMWARE / "platformio.ini").read_text(encoding="utf-8")
        profiles = dict(re.findall(r"^\[(.+)\]\n((?:(?!\[).*\n?)*)", settings, re.M))
        self.assertIn("post:certificate_bundle_check.py", profiles.pop("common"))
        for name, profile in profiles.items():
            if "extra_scripts" in profile:
                # Its own scripts replace the common ones, so it may not link an image.
                self.assertNotRegex(profile, r"(?m)^extends|espidf", name)
            if "espidf" in profile:
                self.assertRegex(profile, r"(?m)^extends = common$", name)

    def test_every_configuration_adds_the_file(self):
        for name in ("defaults", "development", "production", "staging"):
            text = (FIRMWARE / f"sdkconfig.{name}").read_text(encoding="utf-8")
            self.assertIn("\nCONFIG_MBEDTLS_CUSTOM_CERTIFICATE_BUNDLE=y\n", text, name)
            self.assertIn('\nCONFIG_MBEDTLS_CUSTOM_CERTIFICATE_BUNDLE_PATH="certs/'
                          'digicert-g5.pem"\n', text, name)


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
