# OSSM emulator runs

Boots an unchanged OSSM firmware build in Espressif's QEMU, puts a modelled machine around it (motor,
rail with hard stops, current sensor, speed knob, encoder, button, OLED) and records what the firmware
does. Nothing is added to the firmware: the hardware QEMU does not emulate is replaced from the
debugger (GDB breakpoints), so the image that runs is the image `pio run -e staging` built.

What it is for:

- **Recorded runs.** A scenario file (power on, home, pick a mode, turn the knob, ...) is played against
  any commit and leaves a run file (`*.ossmrun.json`): motion, screen frames, settings, inputs, log
  lines, free RAM, largest free block, every task with its stack use and CPU share, failed allocations,
  and a summary with a verdict. A viewer replays it; `compare` puts two runs side by side.
- **Every pull request.** The `Emulator runs` workflow builds the pull request's commit, plays the
  scenarios and uploads `emulator-runs-<sha>` (run files and `index.json`) with a summary table.
- **Live runs.** `serve` boots the firmware and takes knob, encoder and button input over WebSocket
  while it streams the same records, for an interactive viewer.

Emulator figures compare builds and show who holds what. They are not what a real OSSM reports: with
no radio traffic, no TLS and no HAT, free RAM runs well above hardware (see "Known limits"). Confirm a
number on hardware before quoting it.

## Install

Linux x86_64, Python 3.9 or newer, Git, and PlatformIO 6.2.0 to build (`pip install platformio==6.2.0`).

```bash
bash software/scripts/emulator/setup.sh        # QEMU esp_develop_9.2.2_20260417 and xtensa-esp-elf-gdb 17.1
python3 software/scripts/emulator/ossm_emu.py doctor
```

`setup.sh` downloads Espressif's two release archives (GitHub, or Espressif's mirror of the same
files), refuses one whose sha256 differs, and unpacks them under `~/.cache/ossm-emulator/tools` (or
the prefix you pass). With apt it also installs `libslirp0` and `libsdl2-2.0-0`. The tooling itself
uses the Python standard library only.

Everything the tooling writes lives outside the repository, under `~/.cache/ossm-emulator`
(`OSSM_EMU_HOME` moves it): `tools/`, `src/<sha>/` (a Git worktree per built commit),
`builds/<sha>-<env>/` (ELF, flash images, `build.json`) and `runs/` (raw records and logs).

| Variable | Default | Meaning |
| --- | --- | --- |
| `OSSM_EMU_HOME` | `~/.cache/ossm-emulator` | builds, worktrees, raw runs, tools |
| `OSSM_EMU_TOOLS` | `$OSSM_EMU_HOME/tools` | where `setup.sh` installed QEMU and GDB |
| `QEMU_BIN`, `XTENSA_GDB`, `PIO` | found on `PATH` or under the tools folder | the three programs |

Or use the container (`Dockerfile` in this folder; its header has the commands).

## Build a commit

```bash
python3 software/scripts/emulator/ossm_emu.py build --ref staging          # or a tag, a branch, a sha
```

This adds a detached worktree of the commit, runs `pio run -e staging -j 2` in its firmware folder,
merges bootloader, partition table, OTA data and firmware into a 16 MB flash image, and boots that
image once for 16.5 firmware seconds ("priming"), keeping the flash afterwards. The first start of a
new image is different from every later one (the firmware stores the image's hash in NVS and starts
its communication only after homing), so scenarios boot the primed image unless they ask for a first
start. `--no-prime` skips it; `run --first-start` boots the unprimed image.

`--source <checkout>` builds a checkout in place (CI does this). `--elf`, `--flash` and `--sha`
register an image built elsewhere. A build is found again by its commit, so `run --ref` and
`serve --ref` build only what is not there.

The ELF and the flash images hold the build's settings, including the MQTT credentials in
`platformio.ini`. They stay in the build folder: never commit or upload them.

## Run a scenario

```bash
python3 software/scripts/emulator/ossm_emu.py run --ref staging --scenario stroke-engine --out emulator-runs
python3 software/scripts/emulator/ossm_emu.py check emulator-runs
```

`run` writes `emulator-runs/stroke-engine.ossmrun.json` (`--gzip` for `.json.gz`) and
`emulator-runs/index.json`, prints the summary, and exits 0 for a pass, 1 for a fail, 2 for an
incomplete run. Raw records and logs (`world.jsonl`, `tasks.jsonl`, `serial.log`, `gdb.log`,
`result.json`) go to `--raw` or under the emulator home; `serial.log` is the firmware's own log, so
treat it like any device log.

| Option | Records | Cost |
| --- | --- | --- |
| (default) | world + `stacks`: motion, screen, inputs, settings, free RAM at 4 Hz, every task's life, state, stack depth and high water, CPU share, failed allocations, a heap walk at 1 Hz (largest block) | see "Speed" |
| `--tasks` | adds `heap`: every allocation, reallocation and free with its owning task and call site (RAM by task) | about twice the time |
| `--no-stacks` | world only | a little faster |

Built-in scenarios (`scenarios/*.scenario.json`):

| Id | What happens | Firmware time |
| --- | --- | --- |
| `boot-menu` | power on, home both ways, menu, one row down and up | about 17 s |
| `stroke-engine` | home, Stroke Engine, depth to 70 %, knob 40 %, pattern page and next pattern, knob 70 %, next setting up, knob 0, long press back to the menu | about 54 s |
| `simple-penetration` | home, Simple Penetration, stroke to 60 %, knob 35 % then 70 %, stroke to 30 %, knob 0 | about 49 s |

### Verdict

- `pass`: the scenario reached its end and nothing below was seen.
- `fail`: a finding. A firmware panic, a restart, failed homing, a failed allocation or task creation,
  or an `expect` of the scenario that was not met.
- `incomplete`: the scenario did not reach its end (a click the firmware never took, a limit, the
  emulator stopped) and there is no finding. Run it again before reading anything into it.

`check` also verifies the schema and size of each run file and counts occurrences of the
`platformio.ini` MQTT credentials (the values are compared, never shown), private keys, URLs with
credentials and embedded ELF data. `run` removes credential values from log lines before it writes.
`check --strict` also fails on a verdict other than pass.

### Compare two runs

```bash
python3 software/scripts/emulator/ossm_emu.py compare base/stroke-engine.ossmrun.json.gz \
    mine/stroke-engine.ossmrun.json.gz --name-a staging --name-b "my branch"
python3 software/scripts/emulator/ossm_emu.py summary mine --base base      # the CI table, with differences
```

Runs of one image with the same seed are close, not identical (see "Determinism"). Record a build
twice before reading a small difference between two builds as real.

## Write a scenario

A scenario is a JSON file with steps that are played in order. Each step waits for a milestone, a
label the world reports when the firmware enters a function, then runs its actions at the given
milliseconds after the milestone.

```json
{
  "schema": "ossm-scenario/1",
  "id": "my-scenario",
  "name": "My scenario",
  "boot": {"primed": true},
  "limits": {"firmware_ms": 120000, "wall_s": 5400},
  "steps": [
    {"after": "homing pass 1", "chapter": "Homing"},
    {"after": "homing pass 2"},
    {"after": "menu", "chapter": "Menu", "do": [
      {"at": 1500, "encoder": 6, "label": "encoder: one row down"},
      {"at": 2600, "press": 120, "label": "button pressed", "retry_until": "stroke engine"}
    ]},
    {"after": "stroke engine", "timeout_ms": 45000, "do": [
      {"at": 1000, "encoder_ramp": {"steps": 30, "each": 4, "every_ms": 50}, "label": "depth up"},
      {"at": 3500, "knob_ramp": {"to": 40, "ms": 2000}, "chapter": "Stroking"},
      {"at": 20000, "knob_ramp": {"to": 0, "ms": 2000}},
      {"at": 23500, "press": 1300, "label": "button held: stop"}
    ]},
    {"after": "menu", "label": "back on the menu", "do": [{"at": 4000, "end": true}]}
  ]
}
```

- Milestones: `homing pass 1`, `homing pass 2`, `homing failed`, `menu`, `preflight`,
  `simple penetration`, `play controls`, `stroke engine`. Add your own with
  `"milestones": [{"symbol": "<C++ function>", "label": "<name>"}]`. A function the build does not
  have is skipped and named in the run's notes.
- Step keys: `after`, `nth` (wait for the nth time), `label`, `chapter` (a mark on the viewer's
  chapter bar), `timeout_ms` (give up when the next step has not started this long after this one).
- Actions: `encoder` (raw counts: 6 is one menu row, 2 is 1 % of a setting), `encoder_ramp`, `knob`
  (percent), `knob_ramp`, `press` (held milliseconds; 120 is a click, 1300 a long press), `button`
  (`"down"`, `"up"`), `end`. `retry_until` repeats a click the firmware did not take, up to four times.
- `expect` turns numbers into a verdict: `{"homing": "ok", "ram_largest_min_at_least": 30000,
  "stack_peak_pct_at_most": 90}` (any number of the summary with `_at_least` or `_at_most`).
- Simple Penetration starts at stroke 0: turn the encoder before expecting motion.
- The engine has unit tests against a fake world: `python -m unittest discover -s software/scripts/emulator -p 'test_*.py'`.
  A new built-in scenario is validated by them automatically; add it to the workflow's default list to
  run it on every pull request.

## Live mode

```bash
python3 software/scripts/emulator/ossm_emu.py serve --ref staging            # ws://127.0.0.1:8765/live
python3 software/scripts/emulator/ossm_emu.py client --demo --save /tmp/live.ossmrun.json
```

`serve` boots the image in the same world and speaks `ossm-live/1`: JSON text messages over
WebSocket. The first client drives, later clients watch.

- Server to client: `hello`; `rec` with one entry for `motion`, `settings`, `events`, `enc`, `button`,
  `ram`, `chapters`, `health` or `log`; `frame` (the 1024-byte OLED page, base64); `tasks` (the task
  table so far, every 5 s); `speed` (firmware milliseconds per wall second); `paused`; `status`;
  `error`; `saved`; `end` (with the whole session as a run file, `mode: "live"`).
- Client to server: `{"type":"input","knob":0..100}`, `{"type":"input","encoder":<counts>}`,
  `{"type":"input","button":"down"|"up"|"press"|"long"}`,
  `{"type":"control","op":"pause"|"resume"|"stop"|"save"}`.
- `ws://host:8765/live?ref=<branch|tag|sha>` restarts the session on another commit, building it first
  if needed. `--token` requires `?token=`; `--origin` limits browser clients.
- `--scenario` plays a scenario while live input stays possible; `--no-icount` runs on QEMU's wall
  clock (see "Speed"); `--tasks` and `--no-stacks` choose the recorders as for `run`.

`client` is the test client: it prints the stream, sends scripted input (`--demo`, or `--script` with
`[[seconds, message], ...]`), and reports the measured speed and how long an input took to show up.

### Hosting it

`serve` needs no credentials and no outbound network: one process, one TCP port, a writable home
folder. To put it behind a URL it needs:

- a container (the `Dockerfile`) with 2 CPUs and 2 GB of RAM per session (QEMU and GDB each use a
  core), started as `serve --host 0.0.0.0 --wait-client --token <secret>`;
- TLS in front (`wss://`), because a viewer served over HTTPS cannot open `ws://` to another host;
- the repository inside, to build refs: building a ref runs that ref's build scripts, so the sandbox
  must hold no secrets and reach nothing private; or `--build` with builds made elsewhere;
- one container per session: the server runs one firmware at a time.

## The pull request workflow

`.github/workflows/emulator-runs.yml` runs for pull requests into `staging` or `main` and pushes to
them that touch `software/firmware/**`, this folder or the workflow, and by hand
(`workflow_dispatch` with `ref`, `scenarios`, `tasks`). It is not a required check.

1. **Build**: tests of this tooling, PlatformIO build of `staging` at the commit (a pull request's own
   head commit), flash image, priming boot. The build passes to the next jobs through the Actions
   cache, never as an artifact.
2. **Run** (one job per scenario): `run --gzip`, `check`, upload of the run file.
3. **Emulator runs**: `index.json`, a second `check`, the summary table (with differences from the
   base branch's newest run files when there are any), and the artifact `emulator-runs-<sha>`:
   `index.json` and `<scenario>.ossmrun.json.gz`, kept 90 days. It fails if a scenario did not pass.

To read a run from CI: download `emulator-runs-<sha>` from the workflow run's page (or
`gh run download <run id> -n emulator-runs-<sha>`), then open it in the viewer or use `check`,
`summary` and `compare` on the folder. `fetch-base --branch staging --out base` downloads the newest
artifact of a branch with a token in `GITHUB_TOKEN`.

## Files

| File | Role |
| --- | --- |
| `ossm_emu.py` | the command line |
| `build.py` | worktree, PlatformIO build, flash image, priming |
| `emulator.py` | finds the tools, starts QEMU halted and the GDB driver, collects the run folder |
| `pack.py` | raw records to the viewer's keys (motion, frames, tasks, ...) |
| `runfile.py` | `ossm-run/1` envelope, summary and verdict, index, check, compare |
| `serve.py`, `wsproto.py` | live mode server and test client; WebSocket framing |
| `gdbside/driver.py` | runs inside GDB: connects to QEMU, installs everything, runs, writes `result.json` |
| `gdbside/world.py` | the machine around the firmware and the world records |
| `gdbside/scenario.py` | scenario engine and live input (no GDB needed: unit-tested) |
| `gdbside/taskrec.py` | the `stacks` and `heap` recorders |
| `gdbside/stubs.py`, `stubs-ossm.json` | functions that return at once because QEMU lacks the hardware |
| `gdbside/fake_hci.py` | answers NimBLE's HCI commands so the Bluetooth host starts and advertises |
| `gdbside/live.py` | the link between the world and `serve` |
| `scenarios/` | the built-in scenarios |
| `setup.sh`, `Dockerfile`, `requirements.txt` | installation |

## Known limits

**What is not emulated, and what stands in for it.**

| Missing in QEMU | Stand-in |
| --- | --- |
| MCPWM and PCNT (stepper pulses) | `world.py` consumes FastAccelStepper's step queue by time and moves a carriage on a 181 mm rail |
| ADC | modelled current sensor (idle 3.9 %, +12 % while driven into a stop) and speed knob |
| RMT (RGB LED) | returns at once |
| Bluetooth controller | `fake_hci.py` answers HCI commands: the NimBLE host and the RAD BLE service start and advertise; no connections |
| Wi-Fi radio | `esp_wifi_start` returns success; the station never connects, so there is no MQTT session, TLS handshake or pairing traffic |
| The HAT | nothing answers on its UART |

So BLE commands, Wi-Fi drops, MQTT traffic and HAT faults cannot be scripted yet, and the RAM they
take is not in a run.

**Task states are biased.** The state sampler runs from a hook inside `StepperTask`, so on that core
the task it interrupted reads "ready". `pack.py` works out `StepperTask`'s own state from its CPU
samples. CPU share is the better signal for what runs: every breakpoint stop notes what the other core
is executing.

**How memory is charged** (`--tasks`). A task's stack and control block are charged to the new task,
memory stays charged to a deleted task until somebody frees it, and only internal 8-bit heaps count.
The heap walk agrees with the firmware's own `RAD_HEALTH` free figure to within about 60 bytes.

**Determinism.** `-icount shift=3,align=off,sleep=off` runs the firmware on an instruction-counted
clock (125 MIPS), so firmware time does not stretch when recording slows the emulator, and `-seed 1`
fixes the emulated random number generator. Runs of one image are then close but not identical: the
lowest free RAM varied by about 2 KB between runs, and a scripted 120 ms click is sometimes not
taken (which is why clicks can be retried).

**A restart ends the run.** The timeline cannot continue across a reboot, so a panic or restart stops
the run with verdict `fail`.

**Offsets come from the ELF.** Struct layouts (stepper queue, task control block) are read from each
build's debug info. A firmware change that renames `encoder`, `settings`, `menuState`, the OLED buffer
`shown`, or the functions in `stubs-ossm.json` and `gdbside/scenario.py` needs the same change here;
the run stops with the missing name in `gdb.log`.
