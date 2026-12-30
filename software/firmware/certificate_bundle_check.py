Import("env")

# The firmware trusts the root certificates in $BUILD_DIR/x509_crt_bundle, which
# the build makes from certs/roots.pem. PlatformIO only prints a warning when it
# cannot find that file, and it keeps the list that an earlier build left behind,
# so every build looks at the list before it links a firmware.
import datetime
import os
import sys
from pathlib import Path

sys.path.insert(0, env.subst("$PROJECT_DIR"))
import root_certificates


def check(target, source, env):
    bundle = Path(env.subst("$BUILD_DIR"), "x509_crt_bundle").read_bytes()
    text = root_certificates.LIST.read_text(encoding="utf-8")
    problems = root_certificates.problems(
        bundle, text, root_certificates.commit_time(root_certificates.FIRMWARE))
    if problems:
        sys.stderr.write("The firmware's root certificates are not right:\n%s\n"
                         % "\n".join(problems))
        return 1
    print("The firmware's list of root certificates is complete (%d roots)"
          % int.from_bytes(bundle[:2], "big"))
    reminder = root_certificates.reminder(
        text, datetime.datetime.now(datetime.timezone.utc))
    if reminder:
        # On GitHub this shows on the run's page, not only in its log.
        github = "::warning::" if os.environ.get("GITHUB_ACTIONS") else ""
        sys.stderr.write("%s%s\n" % (github, reminder))
    return 0


env.AddPreAction("$BUILD_DIR/${PROGNAME}.elf", check)
