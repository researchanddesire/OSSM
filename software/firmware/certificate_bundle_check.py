Import("env")

# The firmware trusts the root certificates in $BUILD_DIR/x509_crt_bundle:
# ESP-IDF's list and the ones of certs/digicert-g5.pem. PlatformIO only prints
# a warning when it cannot find that file, and it keeps the list that an
# earlier build left behind, so every build looks for the roots in the list.
import base64
import hashlib
import re
import sys
from pathlib import Path

# The roots of ESP-IDF's list that our servers lead to or may lead to, by the
# SHA-256 of their public keys (DER). The firmware looks up who signed the last
# certificate that a server sends. That is often an older root that vouches for
# a newer one, so the list needs both.
NEEDED_ROOTS = {
    # The broker (DigiCert). In 2026 it sends G2 signed by Global Root CA. The
    # roots in certs/ can come signed by Global Root CA and G3 in the same way.
    "DigiCert Global Root CA":
        "aff988906dde12955d9bebbf928fdcc31cce328d5b9384f21c8941ca26e20391",
    "DigiCert Global Root G2":
        "8bb593a93be1d0e8a822bb887c547890c3e706aad2dab76254f97fb36b82fc26",
    "DigiCert Global Root G3":
        "b94c198300cec5c057ad0727b70bbe91816992256439a7b32f4598119dda9c97",
    # The dashboard in 2026 (Let's Encrypt).
    "ISRG Root X1":
        "0b9fa5a59eed715c26c1020c711b4f6ec42d58b0015e14337a39dad301c5afc3",
    "ISRG Root X2":
        "762195c225586ee6c0237456e2107dc54f1efc21f61a792ebd515913cce68332",
    # The storage that updates come from in 2026 (Google): GTS Root R4, signed
    # by GlobalSign Root CA. The dashboard may use Google too.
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
    # The other authorities that the dashboard's domain allows (its CAA record).
    "AAA Certificate Services":
        "bd153ed7b0434f6886b17bce8bbe84ed340c7132d702a8f4fa318f756ecbd6f3",
    "USERTrust RSA Certification Authority":
        "c784333d20bcd742b9fdc3236f4e509b8937070e73067e254dd3bf9c45bf4dde",
    "USERTrust ECC Certification Authority":
        "2021917e98263945c859c43f1d73cb4139053c414fa03ca3bc7ee88614298f3b",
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
}


def listed_roots(bundle):
    """Subject and public key (DER) of every root in the list."""
    position = 2
    for _ in range(int.from_bytes(bundle[:2], "big")):
        middle = position + 4 + int.from_bytes(bundle[position : position + 2], "big")
        end = middle + int.from_bytes(bundle[position + 2 : position + 4], "big")
        yield bundle[position + 4 : middle], bundle[middle:end]
        position = end


def missing_roots(bundle, added):
    """What the list has to hold and does not: names, empty when all is well."""
    roots = list(listed_roots(bundle))
    certificates = [
        base64.b64decode(text)
        for text in re.findall(
            "-----BEGIN CERTIFICATE-----(.*?)-----END CERTIFICATE-----", added, re.S
        )
    ]
    missing = [
        "root %d of certs/digicert-g5.pem" % number
        for number, certificate in enumerate(certificates, 1)
        if not any(subject in certificate and key in certificate for subject, key in roots)
    ]
    if not certificates:
        missing.append("a root in certs/digicert-g5.pem")
    keys = {hashlib.sha256(key).hexdigest() for _, key in roots}
    return missing + [name for name, key in NEEDED_ROOTS.items() if key not in keys]


def check(target, source, env):
    bundle = Path(env.subst("$BUILD_DIR"), "x509_crt_bundle").read_bytes()
    added = Path(env.subst("$PROJECT_DIR"), "certs", "digicert-g5.pem").read_text()
    missing = missing_roots(bundle, added)
    if missing:
        sys.stderr.write(
            "The firmware's list of root certificates lacks %s. If this build "
            "folder is an old one, delete software/firmware/.pio and build "
            "again.\n" % ", ".join(missing)
        )
        return 1
    print("The firmware's list of root certificates is complete (%d roots)"
          % int.from_bytes(bundle[:2], "big"))
    return 0


env.AddPreAction("$BUILD_DIR/${PROGNAME}.elf", check)
