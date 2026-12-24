Import("env")

# The firmware trusts the root certificates in $BUILD_DIR/x509_crt_bundle:
# ESP-IDF's list and the ones of certs/digicert-g5.pem. PlatformIO only prints
# a warning when it cannot find that file, and it keeps the list that an
# earlier build left behind, so every build looks for the roots in the list.
import base64
import re
import sys
from pathlib import Path


def listed_roots(bundle):
    """Subject and public key (DER) of every root in the list."""
    position = 2
    for _ in range(int.from_bytes(bundle[:2], "big")):
        middle = position + 4 + int.from_bytes(bundle[position : position + 2], "big")
        end = middle + int.from_bytes(bundle[position + 2 : position + 4], "big")
        yield bundle[position + 4 : middle], bundle[middle:end]
        position = end


def check(target, source, env):
    bundle = Path(env.subst("$BUILD_DIR"), "x509_crt_bundle").read_bytes()
    added = Path(env.subst("$PROJECT_DIR"), "certs", "digicert-g5.pem").read_text()
    certificates = re.findall(
        "-----BEGIN CERTIFICATE-----(.*?)-----END CERTIFICATE-----", added, re.S
    )
    for certificate in map(base64.b64decode, certificates):
        if not any(
            subject in certificate and key in certificate
            for subject, key in listed_roots(bundle)
        ):
            sys.stderr.write(
                "x509_crt_bundle lacks a root certificate of certs/digicert-g5.pem."
                " If this build folder is an old one, run `pio run -t clean`.\n"
            )
            return 1
    print("%d root certificates of certs/ are in the firmware's list" % len(certificates))
    return 0 if certificates else 1


env.AddPreAction("$BUILD_DIR/${PROGNAME}.elf", check)
