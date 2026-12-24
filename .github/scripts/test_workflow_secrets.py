"""Workflow secrets stay scoped and every action stays pinned.

RAD_VERSION_CONTROL_PRIVATE_KEY mints tokens that push past branch rules, so
only jobs that run from main and declare an environment holding it may read
it, and every token they mint asks for named permissions only. Release
secrets reach only the steps that use them, no job that installs packages or
runs a build holds a secret, and workflow inputs reach shell scripts only
through environment variables.
"""

import re
import unittest
from pathlib import Path

WORKFLOWS = Path(__file__).resolve().parents[1] / "workflows"
APP_KEY = "secrets.RAD_VERSION_CONTROL_PRIVATE_KEY"
# version-control: main only (sync and hub notification).
# firmware-production: main only (version bump and candidate publish).
APP_KEY_ENVIRONMENTS = {"version-control", "firmware-production"}
MAIN_ONLY = "github.ref == 'refs/heads/main'"
PINNED = re.compile(r"uses: [\w.-]+/[\w./-]+@[0-9a-f]{40}(\s|$)")
RELEASE_SECRETS = ("FIRMWARE_PUBLISH_TOKEN", "FIRMWARE_PROVENANCE_SIGNING_KEY_PEM")
# The only steps that receive the value of a release secret.
RELEASE_SECRET_STEPS = {
    ("publish_firmware.yml", "Allocate and commit next version"): {"FIRMWARE_PUBLISH_TOKEN"},
    ("publish_firmware.yml", "Publish validating release"): set(RELEASE_SECRETS),
    ("publish_firmware.yml", "Publish validating V1 release"): set(RELEASE_SECRETS),
    ("finalize_release.yml", "Verify persisted release gates"): {"FIRMWARE_PUBLISH_TOKEN"},
}


def workflows() -> list[Path]:
    return sorted(WORKFLOWS.glob("*.yml"))


def jobs(text: str) -> dict[str, str]:
    body = text.split("\njobs:\n", 1)[1]
    parts = re.split(r"^  ([A-Za-z0-9_-]+):[ \t]*$", body, flags=re.MULTILINE)
    return dict(zip(parts[1::2], parts[2::2]))


def environment(job: str) -> str | None:
    match = re.search(
        r"^    environment:[ \t]*(\S.*)?$\n?((?:^      .*\n?)*)", job, flags=re.MULTILINE
    )
    if not match:
        return None
    if match.group(1):
        return match.group(1).strip()
    name = re.search(r"^      name:\s*(\S+)\s*$", match.group(2), flags=re.MULTILINE)
    return name.group(1) if name else None


def job_condition(job: str) -> str:
    match = re.search(r"^    if:\s*(.+)$", job, flags=re.MULTILINE)
    return match.group(1) if match else ""


def steps(job: str) -> list[str]:
    return re.split(r"^      - ", job, flags=re.MULTILINE)[1:]


def step_name(step: str) -> str:
    """The step's own name: on its first line or at its key indentation."""
    match = re.search(r"\A(?:name:|(?:.*\n)*?        name:)[ \t]*(.+)$", step, flags=re.MULTILINE)
    return match.group(1).strip() if match else step.splitlines()[0]


def steps_using(job: str, action: str) -> list[str]:
    return [step for step in steps(job) if f"uses: {action}@" in step]


def job_header(job: str) -> str:
    return re.split(r"^    steps:", job, flags=re.MULTILINE)[0]


def top_level_env(text: str) -> str:
    match = re.search(r"^env:\n((?:^  .*\n?)*)", text, flags=re.MULTILINE)
    return match.group(1) if match else ""


def job_permissions(job: str) -> dict[str, str]:
    match = re.search(r"^    permissions:[ \t]*$\n((?:^      .*\n?)*)", job, flags=re.MULTILINE)
    return dict(re.findall(r"^      ([a-z-]+):\s*(\S+)\s*$", match.group(1), flags=re.MULTILINE)) if match else {}


def triggers(text: str) -> str:
    return text.split("\non:\n", 1)[1].split("\n\n", 1)[0]


def reads_secret(text: str) -> bool:
    """Whether any expression in the text reads a secret."""
    return bool(re.search(r"\$\{\{[^}]*\bsecrets\.", text))


def secret_values(text: str) -> set[str]:
    """Secrets whose value is handed over, not only tested for presence."""
    return set(re.findall(r"\$\{\{\s*secrets\.([A-Z0-9_]+)\s*\}\}", text))


def run_blocks(text: str) -> list[tuple[int, str]]:
    """Every run: script with the line it starts on."""
    lines = text.splitlines()
    blocks, index = [], 0
    while index < len(lines):
        match = re.match(r"^(\s*)(?:- )?run:\s*(.*)$", lines[index])
        if not match:
            index += 1
            continue
        indent, block, end = len(match.group(1)), [match.group(2)], index + 1
        if match.group(2) in ("", "|", "|-", ">", ">-"):
            while end < len(lines) and (
                not lines[end].strip()
                or len(lines[end]) - len(lines[end].lstrip()) > indent
            ):
                block.append(lines[end])
                end += 1
        blocks.append((index + 1, "\n".join(block)))
        index = end
    return blocks


# The list every workflow installs PlatformIO from: each package, PlatformIO's
# own dependencies included, by exact version and hash.
REQUIREMENTS = WORKFLOWS.parent / "requirements"
PLATFORMIO_LIST = ".github/requirements/platformio.txt"
HASHED_INSTALL = re.compile(
    r"python -m pip install --require-hashes --only-binary :all: -r (\.\./\.\./)?" + re.escape(PLATFORMIO_LIST)
)
# Installs the PlatformIO package by name instead (not a tool from ~/.platformio).
PLATFORMIO_BY_NAME = re.compile(r"pip install.*?(?<![\w./-])platformio(?![\w/-])")
RUNS_PLATFORMIO = re.compile(r"\bpio (run|test|check|pkg)\b")
# Fetches and runs code of others: package managers, and PlatformIO, which loads
# toolchains and libraries and runs their build scripts.
INSTALLS = re.compile(r"pip install|" + RUNS_PLATFORMIO.pattern + r"|\b(npm|pnpm|npx) |apt-get install")


def scripts(job: str) -> list[str]:
    """The run: scripts of a job, each on one line."""
    return [" ".join(block.lstrip(">|-").replace("\\\n", " ").split()) for _, block in run_blocks(job)]


def installs_packages(job: str) -> bool:
    return any(INSTALLS.search(script) for script in scripts(job))


class VersionControlKeyTests(unittest.TestCase):
    def app_key_jobs(self):
        found = []
        for workflow in workflows():
            text = workflow.read_text()
            for name, job in jobs(text).items():
                if APP_KEY in job:
                    found.append((workflow.name, name, job, text))
        return found

    def test_the_key_is_used_where_expected(self):
        self.assertEqual(
            sorted((workflow, name) for workflow, name, _, _ in self.app_key_jobs()),
            [
                ("hotfix-sync.yml", "sync"),
                ("publish_firmware.yml", "version"),
                ("trigger-assembly-docs.yml", "notify"),
            ],
        )

    def test_only_main_jobs_in_a_protected_environment_read_the_key(self):
        for workflow, name, job, _ in self.app_key_jobs():
            with self.subTest(workflow=workflow, job=name):
                self.assertIn(environment(job), APP_KEY_ENVIRONMENTS)
                self.assertIn(MAIN_ONLY, job_condition(job))

    def test_pull_request_workflows_never_read_the_key(self):
        for workflow in workflows():
            text = workflow.read_text()
            with self.subTest(workflow=workflow.name):
                if "pull_request" in triggers(text):
                    self.assertNotIn(APP_KEY, text)

    def test_app_tokens_are_pinned_and_ask_for_named_permissions(self):
        for workflow, name, job, _ in self.app_key_jobs():
            token_steps = steps_using(job, "actions/create-github-app-token")
            with self.subTest(workflow=workflow, job=name):
                self.assertEqual(len(token_steps), 1)
                step = token_steps[0]
                self.assertRegex(step, PINNED)
                self.assertRegex(step, r"\n\s+permission-[a-z-]+: (read|write)\n")

    def test_the_hub_and_version_tokens_ask_for_contents_only(self):
        for workflow, name in (("trigger-assembly-docs.yml", "notify"), ("publish_firmware.yml", "version")):
            job = jobs((WORKFLOWS / workflow).read_text())[name]
            step = steps_using(job, "actions/create-github-app-token")[0]
            with self.subTest(workflow=workflow):
                self.assertEqual(
                    re.findall(r"permission-([a-z-]+): (read|write)", step),
                    [("contents", "write")],
                )

    def test_the_version_token_reaches_only_the_version_push(self):
        job = jobs((WORKFLOWS / "publish_firmware.yml").read_text())["version"]
        users = [step for step in steps(job) if "steps.version_token.outputs.token" in step]
        self.assertEqual([step_name(step) for step in users], ["Allocate and commit next version"])
        self.assertIn("bash .github/scripts/allocate_version.sh", users[0])
        for checkout in steps_using(job, "actions/checkout"):
            self.assertIn("persist-credentials: false", checkout)
            self.assertNotIn("token:", checkout)
        # Minted after the checkout and the pull request lookup, right before the push.
        names = [step_name(step) for step in steps(job)]
        token = names.index("Generate version-control token")
        self.assertEqual(names[token + 1], "Allocate and commit next version")
        self.assertGreater(token, names.index("Resolve merged PR title"))

    def test_fix_branches_count_only_from_this_repository(self):
        policy = (WORKFLOWS / "pr-target-policy.yml").read_text()
        fix_rule = next(line for line in policy.splitlines() if "fix/.+" in line)
        self.assertIn('"$HEAD_REPOSITORY" == "$BASE_REPOSITORY"', fix_rule)


class PinningTests(unittest.TestCase):
    def test_every_action_is_pinned_to_a_commit(self):
        for workflow in workflows():
            for number, line in enumerate(workflow.read_text().splitlines(), 1):
                if re.match(r"^\s*(- )?uses:", line):
                    with self.subTest(workflow=workflow.name, line=number):
                        self.assertRegex(line.strip().removeprefix("- "), PINNED)

    def test_every_platformio_package_has_an_exact_version_and_a_hash(self):
        wanted = re.findall(r"^platformio==\S+$", (REQUIREMENTS / "platformio.in").read_text(), flags=re.MULTILINE)
        self.assertEqual(len(wanted), 1)
        packages = re.split(r"^(?=[A-Za-z0-9])", (REQUIREMENTS / "platformio.txt").read_text(), flags=re.MULTILINE)[1:]
        self.assertIn(wanted[0], [package.split(" ", 1)[0] for package in packages])
        for package in packages:
            with self.subTest(package=package.split(" ", 1)[0]):
                self.assertRegex(package, r"^[A-Za-z0-9_.-]+==[^\s;]+ ")
                self.assertRegex(package, r"--hash=sha256:[0-9a-f]{64}")

    def test_every_job_installs_platformio_from_the_one_list(self):
        installing = 0
        for workflow in workflows():
            for name, job in jobs(workflow.read_text()).items():
                lines = scripts(job)
                installed = [n for n, line in enumerate(lines) if PLATFORMIO_LIST in line]
                used = [n for n, line in enumerate(lines) if RUNS_PLATFORMIO.search(line)]
                with self.subTest(workflow=workflow.name, job=name):
                    self.assertFalse([line for line in lines if PLATFORMIO_BY_NAME.search(line)])
                    for n in installed:
                        self.assertRegex(lines[n], HASHED_INSTALL)
                    if used:
                        self.assertTrue(installed)
                        self.assertLess(installed[0], used[0])
                installing += len(installed)
        self.assertGreaterEqual(installing, 8)

    def test_a_changed_build_tool_is_built_and_run_on_the_rig(self):
        text = (WORKFLOWS / "pr-firmware.yml").read_text()
        paths = re.compile(re.search(r"^  VALIDATION_PATHS: '(.+)'$", text, flags=re.MULTILINE).group(1))
        self.assertTrue((REQUIREMENTS / "platformio.txt").is_file())
        self.assertRegex(PLATFORMIO_LIST, paths)

    def test_every_workflow_sets_its_token_permissions(self):
        for workflow in workflows():
            with self.subTest(workflow=workflow.name):
                self.assertRegex(workflow.read_text(), r"(?m)^permissions:")


class SecretScopeTests(unittest.TestCase):
    def test_no_workflow_or_job_holds_a_secret_for_all_its_steps(self):
        for workflow in workflows():
            text = workflow.read_text()
            with self.subTest(workflow=workflow.name):
                self.assertFalse(reads_secret(top_level_env(text)))
                self.assertNotRegex(text, r"(?m)^\s+secrets: inherit\s*$")
            for name, job in jobs(text).items():
                with self.subTest(workflow=workflow.name, job=name):
                    self.assertFalse(reads_secret(job_header(job)))

    def test_jobs_that_install_packages_hold_no_secret(self):
        for workflow in workflows():
            for name, job in jobs(workflow.read_text()).items():
                if installs_packages(job):
                    with self.subTest(workflow=workflow.name, job=name):
                        self.assertFalse(reads_secret(job))
                        self.assertIsNone(environment(job))

    def test_release_secrets_reach_only_the_steps_that_use_them(self):
        seen = set()
        for workflow in workflows():
            for job in jobs(workflow.read_text()).values():
                for step in steps(job):
                    found = secret_values(step) & set(RELEASE_SECRETS)
                    if not found:
                        continue
                    key = (workflow.name, step_name(step))
                    with self.subTest(workflow=workflow.name, step=key[1]):
                        self.assertIn(key, RELEASE_SECRET_STEPS)
                        self.assertEqual(found, RELEASE_SECRET_STEPS[key])
                    seen.add(key)
        self.assertEqual(seen, set(RELEASE_SECRET_STEPS))

    def test_the_signing_key_reaches_only_the_publisher(self):
        for workflow in workflows():
            for name, job in jobs(workflow.read_text()).items():
                for step in steps(job):
                    if "FIRMWARE_PROVENANCE_SIGNING_KEY_PEM" not in secret_values(step):
                        continue
                    with self.subTest(workflow=workflow.name, job=name, step=step.splitlines()[0]):
                        self.assertIn("publish_immutable_firmware.py", step)

    def test_scripts_read_inputs_only_through_the_environment(self):
        for workflow in workflows():
            for line, block in run_blocks(workflow.read_text()):
                with self.subTest(workflow=workflow.name, line=line):
                    self.assertNotIn("${{", block)

    def test_release_inputs_are_validated_before_use(self):
        text = (WORKFLOWS / "finalize_release.yml").read_text()
        check = '"$RELEASE_ID" =~ ^[0-9a-fA-F]{8}-'
        self.assertIn(check, text)
        self.assertLess(text.index(check), text.index("curl "))
        self.assertIn("RELEASE_ID: ${{ inputs.release_id }}", text)


class ReleaseJobTests(unittest.TestCase):
    """publish_firmware.yml builds without a secret and signs without a build."""

    # Written by the build, checked and published by the last job, for each board.
    FILES = ["bootloader.bin", "firmware.bin", "partitions.bin", "web-installer.bin"]
    PUBLISH = {"v1": "Publish validating V1 release", "v2": "Publish validating release"}

    def setUp(self):
        self.text = (WORKFLOWS / "publish_firmware.yml").read_text()
        self.jobs = jobs(self.text)

    def step(self, job, name):
        return next(step for step in steps(self.jobs[job]) if step_name(step) == name)

    def test_the_version_the_build_and_the_publishing_are_separate_jobs(self):
        self.assertEqual(list(self.jobs), ["detect_auto_version", "version", "build", "publish"])
        self.assertIn("\n    needs: version\n", self.jobs["build"])
        self.assertIn("\n    needs: [version, build]\n", self.jobs["publish"])
        self.assertRegex(self.text, r"(?m)^permissions:\n  contents: read\n\n")
        for name in ("version", "build", "publish"):
            with self.subTest(job=name):
                self.assertIn(MAIN_ONLY, job_condition(self.jobs[name]))
                self.assertEqual(set(job_permissions(self.jobs[name]).values()), {"read"})

    def test_the_build_holds_no_secret(self):
        build = self.jobs["build"]
        self.assertTrue(installs_packages(build))
        self.assertIsNone(environment(build))
        self.assertNotIn("secrets.", build)
        self.assertNotIn("version_token", build)

    def test_the_jobs_with_secrets_install_nothing(self):
        for name in ("version", "publish"):
            with self.subTest(job=name):
                self.assertEqual(environment(self.jobs[name]), "firmware-production")
                self.assertFalse(installs_packages(self.jobs[name]))

    def test_the_build_and_the_publisher_use_the_version_commit(self):
        commit = "${{ needs.version.outputs.release_build_sha }}"
        for name in ("build", "publish"):
            with self.subTest(job=name):
                self.assertIn(f"RELEASE_BUILD_SHA: {commit}", job_header(self.jobs[name]))
                (checkout,) = steps_using(self.jobs[name], "actions/checkout")
                self.assertIn(f"ref: {commit}", checkout)
                self.assertIn("persist-credentials: false", checkout)
        self.assertIn('test "$(git rev-parse HEAD)" = "$RELEASE_BUILD_SHA"', self.jobs["build"])

    def test_only_files_with_the_recorded_hashes_are_published(self):
        names = [step_name(step) for step in steps(self.jobs["publish"])]
        verify = names.index("Verify the artifacts against the build's SHA-256 record")
        check = self.step("publish", names[verify])
        self.assertIn("SUMS_SHA256: ${{ needs.build.outputs.sums_sha256 }}", check)
        self.assertLess(
            check.index('echo "$SUMS_SHA256  SHA256SUMS" | sha256sum --check --strict'),
            check.index("sha256sum --check --strict SHA256SUMS"),
        )
        listed = re.search(r"\{([a-z0-9,]+)\}/\{([a-z,-]+)\}\.bin", check)
        self.assertEqual(listed.group(1).split(","), sorted(self.PUBLISH))
        self.assertEqual([f"{name}.bin" for name in listed.group(2).split(",")], self.FILES)
        record = self.step("build", "Record the release artifacts and their SHA-256")
        self.assertEqual(re.search(r"for variant in (.+); do", record).group(1).split(), sorted(self.PUBLISH))
        self.assertEqual(re.search(r"for file in (.+); do", record).group(1).split(), self.FILES)
        # V1 has a quarter of V2's flash: its images come from the 4 MB build only.
        self.assertIn(
            'if [[ "$variant" == v1 ]]; then build=.pio/build/production-4mb; else build=".pio/build/$PIO_ENV"; fi', record
        )
        for variant, name in self.PUBLISH.items():
            with self.subTest(variant=variant):
                self.assertGreater(names.index(name), verify)
                publish = self.step("publish", name)
                self.assertRegex(publish, rf"--hardware-variant {variant}\s")
                published = re.findall(r'--artifact "[a-z-]+:(\S+?):\d:(?:true|false)"', publish)
                self.assertEqual(sorted(published), [f"release-firmware/{variant}/{file}" for file in self.FILES])


if __name__ == "__main__":
    unittest.main()
