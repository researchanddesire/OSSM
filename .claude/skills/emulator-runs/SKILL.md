---
name: emulator-runs
description: Build any OSSM commit, play a scenario against it under Espressif QEMU, and read, compare or add emulator run files (the `Emulator runs` workflow and software/scripts/emulator). Use when asked to check a firmware change's RAM, stacks, homing or screen flow without hardware, to record a run for a branch or commit, to reproduce or compare a pull request's emulator run, to add a scenario, or to start a live emulator session.
---

# Emulator runs

The OSSM firmware runs unchanged under Espressif's QEMU with a modelled motor, rail, current sensor,
knob, encoder, button and OLED around it. A scenario file drives it and leaves a run file
(`*.radrun.json`) with motion, screen frames, RAM, task stacks, CPU share, failed allocations and a
verdict. `software/scripts/emulator/README.md` is the full reference; this is the working order.

Run files are `rad-run/1` with `product: "ossm"`, the format the DTT, RADR and LKBX emulators also
write. Files from before that (`ossm-run/1`, `*.ossmrun.json.gz`, as in older CI artifacts) are still
read by `check`, `compare` and `summary`; new files are never written that way.

## Rules

- Never edit `software/firmware/` to make an emulator run work. The stand-ins live in
  `software/scripts/emulator/gdbside/`; if the firmware needs a change, say so instead.
- Never commit or upload an ELF, a flash image, `serial.log` or any other raw run file. They stay
  under `~/.cache/ossm-emulator` (`OSSM_EMU_HOME`). Run files are safe to share only after
  `ossm_emu.py check` passes.
- `platformio.ini` holds build credentials. Never print, copy or quote them; `check` counts
  occurrences without showing a value.
- Emulator numbers compare two builds. They are not hardware numbers (no radio traffic, TLS or HAT):
  say "emulator" next to every figure and confirm on the Test Rig before quoting one as fact.
- One QEMU run at a time on a shared machine; build with `-j 2`.
- Changes here are tooling: branch from `origin/staging`, pull request into `staging`. They start no
  Test Rig run, because this folder is outside the firmware directory.

## 1. Install (once per machine)

```bash
pip install platformio==6.2.0                      # if `pio` is missing
bash software/scripts/emulator/setup.sh            # QEMU + Xtensa GDB, sha256-checked
python3 software/scripts/emulator/ossm_emu.py doctor
```

Or build the container (`software/scripts/emulator/Dockerfile`; the README's "In a container" has
the commands) and put `docker run ... ossm-emulator` in front of the same subcommands.

## 2. Build a commit

```bash
python3 software/scripts/emulator/ossm_emu.py build --ref <branch|tag|sha>
```

About 10 minutes the first time (PlatformIO build in a worktree, 16 MB image, one priming boot).
Built commits are reused. Fetch first if the ref is not local (`git fetch origin <branch>`).

## 3. Run a scenario and check it

```bash
python3 software/scripts/emulator/ossm_emu.py run --ref <ref> --scenario stroke-engine --out /tmp/runs/mine
python3 software/scripts/emulator/ossm_emu.py check /tmp/runs/mine
```

- Scenarios: `boot-menu` (short), `stroke-engine`, `simple-penetration`; or a path to a
  `*.scenario.json`.
- Add `--tasks` only when RAM by owning task is the question; it takes about a third more time.
- Exit code 0 is pass, 1 fail (panic, restart, failed homing, failed allocation, unmet `expect`),
  2 incomplete (the scenario did not reach its end: run it again before concluding anything).
- A scenario takes 10 to 20 times its firmware time: about 4 minutes for `boot-menu`, 9 to 13 for
  the other two on a GitHub runner, up to twice that on a busy machine.
- When a run stops early, read `gdb.log` in the raw folder the command printed.
- When a run crawls (stalls of about a minute, a short scenario that runs into its wall time
  limit), suspect what the debugger reads before the firmware: `build` repairs a block with a negative
  length in the ELF's debug info (`debuginfo.py`, "Build a commit" in the README) and logs it when it does.

## 4. Compare two builds

```bash
python3 software/scripts/emulator/ossm_emu.py run --ref origin/staging --scenario stroke-engine --out /tmp/runs/base
python3 software/scripts/emulator/ossm_emu.py compare /tmp/runs/base/stroke-engine.radrun.json \
    /tmp/runs/mine/stroke-engine.radrun.json --name-a staging --name-b mine
python3 software/scripts/emulator/ossm_emu.py summary /tmp/runs/mine --base /tmp/runs/base
```

Two runs of the same image differ by up to about 2 KB in lowest free RAM. Run each side twice before
calling a difference of that size real.

## 5. Read a pull request's run

The `Emulator runs` workflow uploads `emulator-runs-<sha>` (`index.json` and one
`<scenario>.radrun.json.gz` per scenario) and writes the summary table on the workflow run's page.

```bash
gh run download <run id> -n emulator-runs-<sha> -D /tmp/runs/pr
python3 software/scripts/emulator/ossm_emu.py summary /tmp/runs/pr
python3 software/scripts/emulator/ossm_emu.py check /tmp/runs/pr
```

A failed `Run <scenario>` job prints the end of the driver's log; the summary's notes say why a run
is `fail` or `incomplete`. The workflow is not a required check.

To record a branch, tag or commit that has no run yet, start the workflow by hand. It takes the
tooling from `--ref` and the firmware from `ref`, so an older commit works too:

```bash
gh workflow run emulator-runs.yml --repo researchanddesire/OSSM --ref staging -f ref=<branch|tag|sha>
```

GitHub only offers this once the workflow file is on `main`; until then use step 3 locally. The
firmware replay viewer (rad-app `apps/firmware-replay`) lists a commit's runs from the same artifact
and opens a downloaded run file or artifact zip.

## 6. Add a scenario

1. Copy a file in `software/scripts/emulator/scenarios/`, give it a new `id` (the file is
   `<id>.scenario.json`) and edit the steps. The format is in the README ("Write a scenario").
2. `python -m unittest discover -s software/scripts/emulator -p 'test_*.py'` validates every built-in
   scenario file.
3. Run it locally and look at the events in the output: every `label` appears with its firmware time.
4. To run it on every pull request, add its id to the default `scenarios` in
   `.github/workflows/emulator-runs.yml` (two places).

A scenario that needs something the emulator does not model (BLE commands, MQTT, the HAT) is not
possible yet; the README lists what stands in for what. Wi-Fi setup and a router that goes off are
possible with `routers`.

## 7. Live session

```bash
python3 software/scripts/emulator/ossm_emu.py serve --ref <ref>          # ws://127.0.0.1:8765/live
python3 software/scripts/emulator/ossm_emu.py client --demo              # test client
```

The viewer's Live entry connects to the same URL and sends the commit picked in its bar as `?ref=`;
a commit that is not built yet is built first (about 10 minutes). Live runs are 10 to 20 times
slower than real time (the README has the measured speeds) and can be saved as run files. Compare
runs of the same start only: `emulator.start` in a run file is `normal` or `first`.
