#!/usr/bin/env python3
"""The root certificates that the OSSM trusts (certs/roots.pem): makes the
file, and checks the list of every build (certificate_bundle_check.py).

A root is in the file when it has not ended and one of these is true:
- one of our servers leads to it, or may lead to it (NEEDED_ROOTS);
- ESP-IDF calls it common (cmn_crt_authorities.csv). Mozilla has dropped some
  of these, but many servers still send certificates that lead there;
- Mozilla trusts it for websites today, and ESP-IDF's list or this file has it
  already. New roots of other authorities stay out: they would only take flash.

To make the file again (docs/root-certificates.md says when):
    python3 -m pip install --upgrade certifi
    python3 software/firmware/root_certificates.py <second copy>
certifi is Mozilla's list as a package. The second copy of that list has to
come from somewhere else, for example https://curl.se/ca/cacert.pem.
"""
import base64
import csv
import datetime
import hashlib
import os
import re
import subprocess
import sys
import textwrap
from pathlib import Path

FIRMWARE = Path(__file__).resolve().parent
LIST = FIRMWARE / "certs" / "roots.pem"
UTC = datetime.timezone.utc

# The roots that our servers lead to or may lead to, by the SHA-256 of their
# public keys (DER). The firmware looks up who signed the last certificate that
# a server sends. That is often an older root that vouches for a newer one, and
# one day the server stops sending the newer one's certificate. So the list
# needs both.
NEEDED_ROOTS = {
    # The broker (DigiCert). In 2026 it sends G2 signed by Global Root CA. The
    # two G5 roots can come signed by Global Root CA and G3 in the same way.
    "DigiCert Global Root CA":
        "aff988906dde12955d9bebbf928fdcc31cce328d5b9384f21c8941ca26e20391",
    "DigiCert Global Root G2":
        "8bb593a93be1d0e8a822bb887c547890c3e706aad2dab76254f97fb36b82fc26",
    "DigiCert Global Root G3":
        "b94c198300cec5c057ad0727b70bbe91816992256439a7b32f4598119dda9c97",
    "DigiCert TLS RSA4096 Root G5":
        "6a97b51c8219e93e5dec64bad5806cdeb0f8355be47e757010b702456e01aafd",
    "DigiCert TLS ECC P384 Root G5":
        "a02fafa192c8cb81cb1341554f9c05b71cca2a890b0d1298d683647c961efbdf",
    # The dashboard in 2026 (Let's Encrypt). It leads to X1 through a newer root,
    # Root YR, for which X1 vouches until 2032. Mozilla's list doesn't have that
    # one yet: add it here as soon as it does.
    "ISRG Root X1":
        "0b9fa5a59eed715c26c1020c711b4f6ec42d58b0015e14337a39dad301c5afc3",
    "ISRG Root X2":
        "762195c225586ee6c0237456e2107dc54f1efc21f61a792ebd515913cce68332",
    # The storage that updates come from in 2026 (Google): GTS Root R4, signed
    # by GlobalSign Root CA until that ends. The dashboard may use Google too.
    "GlobalSign Root CA":
        "2bcee858158cf5465fc9d76f0dfa312fef25a4dca8501da9b46b67d1fbfa1b64",
    "GTS Root R1":
        "871a9194f4eed5b312ff40c84c1d524aed2f778bbff25f138cf81f680a7adc67",
    "GTS Root R2":
        "55f77de41c03792428f8d518c55104225be43a5598d926a528ad653e1ccec7bf",
    "GTS Root R3":
        "4179edd981ef747477b49626408af43daa2ca7ab7f9e082c1060f84096774348",
    "GTS Root R4":
        "9847e5653e5e9e847516e5cb818606aa7544a19be67fd7366d506988e8d84347",
    # The other authorities that the dashboard's domain allows (its CAA record):
    # Sectigo, whose roots of 2021 come signed by USERTrust, and GlobalSign.
    "AAA Certificate Services":
        "bd153ed7b0434f6886b17bce8bbe84ed340c7132d702a8f4fa318f756ecbd6f3",
    "USERTrust RSA Certification Authority":
        "c784333d20bcd742b9fdc3236f4e509b8937070e73067e254dd3bf9c45bf4dde",
    "USERTrust ECC Certification Authority":
        "2021917e98263945c859c43f1d73cb4139053c414fa03ca3bc7ee88614298f3b",
    "Sectigo Public Server Authentication Root R46":
        "0e8bb18bbeefb381be21bfc1a206d317298462ad104855f04a0542699708d3d4",
    "Sectigo Public Server Authentication Root E46":
        "b0b56335468561f5bb9fa12d801784a633a572705d34f32b643445dfa8b005d1",
    "GlobalSign Root CA - R3":
        "706bb1017c855c59169bad5c1781cf597f12d2cad2f63d1a4aa37493800ffb80",
    "GlobalSign ECC Root CA - R5":
        "7e0ead76bb6819dc2f54511a84354f6e8b307b9dd82058ea6c004f01d9dda5df",
    "GlobalSign Root CA - R6":
        "682747f8ba621b87cdd3bc295ed5cabce722a1c0c0363d1d68b38928d2787f1e",
    "GlobalSign Root R46":
        "ae7f962cb9e6a7dbf7b833fb18fa9b71a89175df949c232b6a9ef7cb3df2bbfc",
    "GlobalSign Root E46":
        "e04a022ce32f4ccf2c7f6046287b828a32a909f5e751447f83fd2c71f6fd8173",
    # The storage's network may also use SSL.com, whose roots of 2022 come
    # signed by AAA Certificate Services until that ends.
    "SSL.com TLS RSA Root CA 2022":
        "2bcf553a66f570900ddd32ba6dfe1ecc06c9182d662dc1b60e1f7b767c2bdd54",
    "SSL.com TLS ECC Root CA 2022":
        "1bf00d5c8f13c094dd17e00504cf0888850f12fd067fa1f92c0fdbf60b86e321",
}

# Names of roots that one of our servers still leads to after their end: none in
# 2026. It happens. For three years after the end of DST Root CA X3, servers led
# to it on purpose, because many devices never look at a root's end. The OSSM is
# such a device: it compares no dates.
NEEDED_AFTER_THEIR_END = set()


def children(der):
    """The elements inside a DER element, each with its own header."""
    def header(element):
        size, start = element[1], 2
        if size & 0x80:
            start += size & 0x7F
            size = int.from_bytes(element[2:start], "big")
        return start, start + size
    found, rest = [], der[header(der)[0]:]
    while rest:
        end = header(rest)[1]
        found.append(rest[:end])
        rest = rest[end:]
    return found


class Root:
    """A root certificate (DER) and what the list has to know of it."""

    def __init__(self, der):
        self.der = der
        # version, serial number, signature, issuer, validity, subject, key
        validity, self.subject, self.key = children(children(der)[0])[4:7]
        end = children(validity)[1]
        form = {0x17: "%y%m%d%H%M%SZ", 0x18: "%Y%m%d%H%M%SZ"}[end[0]]
        self.end = datetime.datetime.strptime(end[2:].decode(), form).replace(tzinfo=UTC)
        self.key_hash = hashlib.sha256(self.key).hexdigest()
        self.hash = hashlib.sha256(der).hexdigest()

    @property
    def name(self):
        names = {}
        for part in children(self.subject):
            kind, value = children(children(part)[0])
            text = value[2:].decode("utf-8" if value[0] == 0x0C else "latin-1")
            names.setdefault(kind[2:].hex(), []).append(text)
        units = names.get("55040b", [])
        name = names.get("550403", units)[-1]
        # GlobalSign's older roots have their number in the unit only.
        return next((unit for unit in units if unit.startswith(name)), name)


def read(text):
    """The roots of a PEM file."""
    return [Root(base64.b64decode(body)) for body in re.findall(
        "-----BEGIN CERTIFICATE-----(.*?)-----END CERTIFICATE-----", text, re.S)]


def ended(root, when):
    return root.end < when and root.name not in NEEDED_AFTER_THEIR_END


# ---- Making the file ----

def choose(mozilla, esp_idf, common, present, now):
    """The roots of the new file, by the rule at the top."""
    trusted = {root.key_hash for root in mozilla}
    known = {root.key_hash for root in esp_idf + present}
    wanted = set(NEEDED_ROOTS.values()) | common | trusted & known
    roots = {}
    for root in mozilla + present + esp_idf:
        if root.key_hash in wanted and not ended(root, now):
            roots.setdefault(root.key_hash, root)
    return sorted(roots.values(), key=lambda root: root.name.lower())


def blocks(roots):
    """The part of the file with the certificates."""
    return "".join(
        "\n# %s, until %s, SHA-256\n# %s\n"
        "-----BEGIN CERTIFICATE-----\n%s\n-----END CERTIFICATE-----\n" % (
            root.name, root.end.date(), root.hash,
            "\n".join(textwrap.wrap(base64.b64encode(root.der).decode(), 64)))
        for root in roots)


def installed_esp_idf():
    """The ESP-IDF that builds use: its version, its roots, and the keys of
    those that it calls common."""
    lock = (FIRMWARE / "dependencies.lock").read_text(encoding="utf-8")
    version = re.search(r"type: idf\n +version: (\S+)", lock).group(1)
    home = Path(os.environ.get("PLATFORMIO_CORE_DIR", Path.home() / ".platformio"))
    for framework in sorted((home / "packages").glob("framework-espidf*")):
        if (framework / "version.txt").read_text(encoding="utf-8").strip() == version:
            folder = framework / "components" / "mbedtls" / "esp_crt_bundle"
            text = (folder / "cacrt_all.pem").read_text(encoding="utf-8")
            with open(folder / "cmn_crt_authorities.csv", encoding="utf-8") as file:
                names = {row[1] for row in csv.reader(file)}
            # The table names a root by the heading that it has in the list.
            common = {root.key_hash for heading, body in re.findall(
                r"^([^\n]+)\n=+\n(-----BEGIN.+?END CERTIFICATE-----)", text, re.M | re.S)
                for root in read(body) if heading in names}
            return version, read(text), common
    sys.exit("ESP-IDF %s is not installed yet: build the firmware once" % version)


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    try:
        import certifi
    except ImportError:
        sys.exit("Mozilla's list is missing: python3 -m pip install --upgrade certifi")
    # Not certifi.where(): some systems lead that to a list of their own.
    package = Path(certifi.__file__).with_name("cacert.pem")
    mozilla = read(package.read_text(encoding="utf-8"))
    second = {root.hash for root in read(Path(sys.argv[1]).read_text(encoding="utf-8"))}
    version, esp_idf, common = installed_esp_idf()
    present = read(LIST.read_text(encoding="utf-8")) if LIST.exists() else []
    roots = choose(mozilla, esp_idf, common, present, datetime.datetime.now(UTC))

    keys = {root.key_hash for root in roots}
    lost = [name for name, key in NEEDED_ROOTS.items() if key not in keys]
    if lost:
        sys.exit("Ended, or in none of the lists: %s. Look at what our servers send "
                 "(docs/root-certificates.md) before you take it off NEEDED_ROOTS."
                 % ", ".join(lost))
    trusted = {root.key_hash for root in mozilla}
    alone = [root.name for root in roots
             if root.key_hash in trusted and root.hash not in second]
    if alone:
        sys.exit("The second copy of Mozilla's list lacks %s. Is it older than "
                 "certifi %s?" % (", ".join(alone), certifi.__version__))

    kept = "; ".join(root.name for root in roots if root.key_hash not in trusted)
    LIST.write_text("\n".join([
        "# The root certificates that the OSSM trusts for sign-in, updates and the",
        "# broker. software/firmware/root_certificates.py makes this file and says",
        "# which roots are in it, docs/root-certificates.md says when.",
        "#",
        "# Mozilla's list: certifi %s. ESP-IDF's: %s." % (certifi.__version__, version),
        *textwrap.wrap("Kept although Mozilla no longer trusts them for websites: %s."
                       % kept, 76, initial_indent="# ", subsequent_indent="# "),
        "#",
        "# Mozilla's list is under the Mozilla Public License 2.0,",
        "# https://mozilla.org/MPL/2.0/.",
        ""]) + blocks(roots), encoding="utf-8")

    before = {root.key_hash: root.name for root in present or esp_idf}
    after = {root.key_hash: root.name for root in roots}
    for what, names in (("In", after.keys() - before), ("Out", before.keys() - after)):
        for name in sorted({**before, **after}[key] for key in names):
            print("%s: %s" % (what, name))
    print("%d roots of certifi %s and ESP-IDF %s, %d bytes in the firmware" % (
        len(roots), certifi.__version__, version,
        2 + sum(4 + len(root.subject) + len(root.key) for root in roots)))


# ---- Checking a build ----

def listed(bundle):
    """Subject and key (DER) of every root in the list of a build."""
    position = 2
    for _ in range(int.from_bytes(bundle[:2], "big")):
        middle = position + 4 + int.from_bytes(bundle[position:position + 2], "big")
        end = middle + int.from_bytes(bundle[position + 2:position + 4], "big")
        yield bundle[position + 4:middle], bundle[middle:end]
        position = end


def is_list_of(bundle, text):
    return sorted(listed(bundle)) == sorted((root.subject, root.key) for root in read(text))


def problems(bundle, text, committed):
    """Why this list may not go into a firmware: sentences, none when all is well.

    committed is the time of the commit that is built, or None without Git. The
    clock of the computer doesn't count, so a commit that built once builds
    again after one of its roots has ended.
    """
    roots = read(text)
    found = []
    if not is_list_of(bundle, text):
        found.append("The list in this build is not the one in certs/roots.pem. If the "
                     "build folder is an old one, delete software/firmware/.pio and "
                     "build again.")
    keys = {root.key_hash for root in roots}
    lost = [name for name, key in NEEDED_ROOTS.items() if key not in keys]
    if lost:
        found.append("certs/roots.pem lacks %s: our servers lead there or may lead "
                     "there." % ", ".join(lost))
    for root in roots:
        if committed and ended(root, committed):
            found.append("%s had ended (%s) when this commit was made. " % (
                root.name, root.end.date()) + (
                "Look at what our servers send before you take it out"
                if root.key_hash in NEEDED_ROOTS.values() else
                "Take it out of certs/roots.pem") + ": docs/root-certificates.md")
    return found


def reminder(text, now):
    """When it is time to make the file again: a sentence, else None. Never a
    reason to stop a build."""
    made = datetime.datetime(*map(int, re.search(
        r"certifi (\d+)\.(\d+)\.(\d+)", text).groups()), tzinfo=UTC)
    ending = ["%s ends %s" % (root.name, root.end.date()) for root in read(text)
              if ended(root, now + datetime.timedelta(days=90))]
    if ending or made < now - datetime.timedelta(days=400):
        return ("Renew the root certificates before the next release "
                "(docs/root-certificates.md): %s" % "; ".join(
                    ["the list is of %s" % made.date()] + ending))
    return None


def commit_time(folder):
    """When the commit in this folder was made (UTC), None without Git."""
    try:
        seconds = subprocess.run(["git", "log", "-1", "--format=%ct"], cwd=folder,
                                 stdout=subprocess.PIPE, stderr=subprocess.DEVNULL).stdout
        return datetime.datetime.fromtimestamp(int(seconds), UTC)
    except (OSError, ValueError):
        return None


def drop_outdated(env):
    """Before a build: PlatformIO keeps the list that an earlier build made, so
    a new certs/roots.pem would never reach a folder that has one."""
    bundle = Path(env.subst("$BUILD_DIR"), "x509_crt_bundle")
    if bundle.is_file() and not is_list_of(bundle.read_bytes(),
                                           LIST.read_text(encoding="utf-8")):
        print("certs/roots.pem is new: this build makes its list again")
        bundle.unlink()


if __name__ == "__main__":
    main()
