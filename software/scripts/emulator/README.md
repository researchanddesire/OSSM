# OSSM emulator runs

Boots an unchanged OSSM firmware build in Espressif's QEMU, puts a modelled machine around it (motor,
rail with hard stops, current sensor, speed knob, encoder, button, OLED) and records what the firmware
does. Nothing is added to the firmware: the hardware QEMU does not emulate is replaced from the
debugger (GDB breakpoints), so the image that runs is the image `pio run -e staging` built.

What it is for:

- **Recorded runs.** A scenario file (power on, home, pick a mode, turn the knob, ...) is played against
  any commit and leaves a run file (`*.radrun.json`): motion, screen frames, settings, inputs, log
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
the prefix you pass). With apt it also installs the libraries the two need when they are missing
(`libslirp0`, `libsdl2-2.0-0`, `libatomic1`). The tooling itself uses the Python standard library only.

Everything the tooling writes lives outside the repository, under `~/.cache/ossm-emulator`
(`OSSM_EMU_HOME` moves it): `tools/`, `src/<sha>/` (a Git worktree per built commit),
`builds/<sha>-<env>/` (ELF, flash images, `build.json`) and `runs/` (raw records and logs).

| Variable | Default | Meaning |
| --- | --- | --- |
| `OSSM_EMU_HOME` | `~/.cache/ossm-emulator` | builds, worktrees, raw runs, tools |
| `OSSM_EMU_TOOLS` | `$OSSM_EMU_HOME/tools` | where `setup.sh` installed QEMU and GDB |
| `QEMU_BIN`, `XTENSA_GDB`, `PIO` | found on `PATH` or under the tools folder | the three programs |

### In a container

The `Dockerfile` in this folder holds PlatformIO, QEMU, the Xtensa GDB and nothing of the firmware:
the checkout is mounted at `/repo`, and builds, worktrees and raw runs go to a volume.

```bash
docker build -t ossm-emulator -f software/scripts/emulator/Dockerfile software/scripts/emulator
emu() { docker run --rm -v "$PWD:/repo" -v ossm-emu-home:/home/emu/.cache/ossm-emulator "$@"; }
emu ossm-emulator doctor
emu ossm-emulator run --ref staging --scenario stroke-engine --out /repo/emulator-runs
emu -p 127.0.0.1:8765:8765 ossm-emulator serve --ref staging --host 0.0.0.0      # live mode
```

The container writes into the mounted checkout: a Git worktree entry for every commit it builds, and
the run files when `--out` points there. It runs as uid 1000. On Linux, when the checkout belongs to
another user, add `--user "$(id -u):$(id -g)"` after `docker run` (the home folder inside is
writable for every user). The first build in a new volume also downloads PlatformIO's packages.
`.github/workflows/emulator-container.yml` builds the image and records `boot-menu` in it this way
whenever the container's inputs change.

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
register an image built elsewhere. A run file says which start it recorded (`emulator.start`:
`"normal"` or `"first"`): compare runs of the same kind. A build is found again by its commit, so `run --ref` and
`serve --ref` build only what is not there.

The ELF and the flash images hold the build's settings, including the MQTT credentials in
`platformio.ini`. They stay in the build folder: never commit or upload them.

`build` also checks the build folder's copy of the ELF for one thing the debugger trips over. The
Xtensa toolchain at times gives an inlined call that holds no code a length of -1 in the debug info
(`DW_AT_high_pc` 0xffffffff). GDB then takes every address above its start, in any source file, for a
part of that call: a look-up of a name from there takes about a minute and call sites get the wrong
names (the Lockbox's runs crawled this way, 65 firmware seconds in 25 minutes). `build` sets such a
length to zero (`debuginfo.py`) and writes how many it found to `build.json` (`debug_info_repairs`),
with a `debug info:` line in its output; a folder from before is checked at its next run. The image
that is flashed holds no debug info, so nothing about the firmware changes.

## Run a scenario

```bash
python3 software/scripts/emulator/ossm_emu.py run --ref staging --scenario stroke-engine --out emulator-runs
python3 software/scripts/emulator/ossm_emu.py check emulator-runs
```

`run` writes `emulator-runs/stroke-engine.radrun.json` (`--gzip` for `.json.gz`) and
`emulator-runs/index.json`, prints the summary, and exits 0 for a pass, 1 for a fail, 2 for an
incomplete run. Raw records and logs (`world.jsonl`, `tasks.jsonl`, `serial.log`, `gdb.log`,
`result.json`) go to `--raw` or under the emulator home. A firmware that hangs ends the run after five
minutes without a hook, and `stall.txt` says where both processors stand; `serial.log` is the firmware's own log, so
treat it like any device log.

| Option | Records | Cost |
| --- | --- | --- |
| (default) | world + `stacks`: motion, screen, inputs, settings, free RAM at 4 Hz and the heap's low-water mark, every task's life, state, stack depth and high water, CPU share, failed allocations, a heap walk at 1 Hz (largest block) | see "Speed" |
| `--tasks` | adds `heap`: every allocation, reallocation and free with its owning task and call site (RAM by task) | about a third more time |
| `--no-stacks` | world only | no faster |

Built-in scenarios (`scenarios/*.scenario.json`):

| Id | What happens | Firmware time |
| --- | --- | --- |
| `boot-menu` | power on, home both ways, menu, one row down and up | about 17 s |
| `stroke-engine` | home, Stroke Engine, depth to 70 %, knob 40 %, pattern page and next pattern, knob 70 %, next setting up, knob 0, long press back to the menu | about 54 s |
| `crash-mid-stroke` | home, Stroke Engine at 40 %, a crash in the middle of a stroke; after the restart the rod has to rest until a press homes it | about 65 s |
| `power-cut-mid-stroke` | the same with a power cut instead of the crash | about 65 s |
| `simple-penetration` | home, Simple Penetration, stroke to 60 %, knob 35 % then 70 %, stroke to 30 %, knob 0 | about 49 s |
| `stored-drawing` | home, pick a stored drawing in Saved Patterns, Streaming, double press to play it, knob 30 %, long press back to the menu; no task may use more than 80 % of its stack | about 45 s |
| `weak-stops` | an OSSM whose stops raise the current by 4.07 % only: the long first home, then Simple Penetration. Not in the workflow's default list | about 53 s |
| `wifi-setup` | home, Wi-Fi Setup, a phone saves a network, the OSSM gets on it; its router goes off for six seconds, and the OSSM is on it again. Not in the workflow's default list | about 50 s |

### The summary

| Key | Meaning |
| --- | --- |
| `ram_free_min` | lowest free internal RAM of the run: the heap's own low-water mark. It falls lowest while the firmware starts |
| `ram_free_min_after_homing` | lowest 4 Hz sample from the menu after homing on: what a play mode costs |
| `ram_largest_min` | smallest "largest free block" of the 1 Hz heap walks (a short dip between two walks is not in it) |
| `ram_min_since_boot` | the firmware's own `ram_min` from its last `RAD_HEALTH` line |
| `failed_allocs`, `restarts`, `endstop_contacts`, `homing` | counted from the records |
| `stack_peaks` | per task: deepest stack use and stack size, in bytes |
| `verdict`, `notes` | below |

### Verdict

- `pass`: the scenario reached its end and nothing below was seen.
- `fail`: a finding. A firmware panic or a restart that the scenario did not ask for, failed homing, a
  failed allocation or task creation, a rod that moved while it had to rest, or an `expect` of the
  scenario that was not met.
- `incomplete`: the scenario did not reach its end (a click the firmware never took, a limit, the
  emulator stopped) and there is no finding. Run it again before reading anything into it.

`check` also verifies the schema, product, screen and size of each run file and counts occurrences of the
`platformio.ini` MQTT credentials (the values are compared, never shown), private keys, URLs with
credentials and embedded ELF data. `run` removes credential values from log lines before it writes.
`check --strict` also fails on a verdict other than pass.

### Compare two runs

```bash
python3 software/scripts/emulator/ossm_emu.py compare base/stroke-engine.radrun.json.gz \
    mine/stroke-engine.radrun.json.gz --name-a staging --name-b "my branch"
python3 software/scripts/emulator/ossm_emu.py summary mine --base base      # the CI table, with differences
```

Runs of one image with the same seed are close, not identical (see "Determinism"). Record a build
twice before reading a small difference between two builds as real.

## Run file format

A run file is `rad-run/1` with `product: "ossm"`: the format the Trainer (DTT), Remote (RADR) and
Lockbox (LKBX) emulators write too, so one viewer and one set of habits serve all four products.

| Key | Holds |
|---|---|
| `schema`, `product`, `variant` | `rad-run/1`, `ossm`, `v2` (16 MB) or `v1` (a 4 MB environment) |
| `source`, `scenario`, `emulator`, `mode`, `created` | the commit and build, the scenario file itself, tool versions and recorders, `recorded` or `live`, UTC time |
| `summary` | `duration_ms`, `ram_free_min`, `ram_free_min_after_homing`, `ram_largest_min`, `ram_min_since_boot`, `failed_allocs`, `restarts`, `panics`, `milestones` (labels reached, in order), `endstop_contacts`, `homing`, `stack_peaks`, `verdict`, `notes` |
| `screen` | `{w: 128, h: 64, format: "mono1", uniq: [base64 of a 1024-byte page], frames: [[t_ms, index]]}` |
| `inputs` | `[[t_ms, what, name, value]]`: `button` / `encoder` / `knob` changes |
| `log`, `health`, `ram`, `heap`, `heap_total`, `failures`, `tasks`, `grid`, `chapters`, `events`, `settings`, `start`, `end`, `meta` | shared with the other products, same shapes |
| `motion`, `enc`, `button`, `frames`, `uniq` | OSSM's own signals; `frames` and `uniq` are the same lists as `screen` holds, kept for older viewers |

Files are named `<scenario>.radrun.json` or `.radrun.json.gz`; the index beside them is
`rad-run-index/1`, with `product` and `variant` on every entry. Scenario files are `rad-scenario/1`.

Before the shared format, run files were `ossm-run/1` in `*.ossmrun.json(.gz)`, with
`ossm-run-index/1` and `ossm-scenario/1`. They hold the same data without `product`, `variant`,
`screen`, `inputs`, `summary.panics` and `summary.milestones`. `check`, `compare`, `summary`, `index`
and `fetch-base` still read them (`check` says so in a warning), and a scenario file with the older
schema name still plays; nothing writes them any more.

## Write a scenario

A scenario is a JSON file with steps that are played in order. Each step waits for a milestone, a
label the world reports when the firmware enters a function, then runs its actions at the given
milliseconds after the milestone.

```json
{
  "schema": "rad-scenario/1",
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
  `simple penetration`, `play controls`, `pattern controls`, `stroke engine`. Add your own with
  `"milestones": [{"symbol": "<C++ function>", "label": "<name>"}]`. A function the build does not
  have is skipped and named in the run's notes.
- Step keys: `after`, `nth` (wait for the nth time), `label`, `chapter` (a mark on the viewer's
  chapter bar), `timeout_ms` (give up when the next step has not started this long after this one).
- Actions: `encoder` (raw counts: 6 is one menu row, 2 is 1 % of a setting), `encoder_ramp`, `knob`
  (percent), `knob_ramp`, `press` (held milliseconds; 120 is a click, 1300 a long press), `button`
  (`"down"`, `"up"`), `end`. `"times": 2` (with `gap_ms`, 150 by default) makes a press a double
  press. `retry_until` repeats a click or double press the firmware did not take, up to four times.
- `"unplug": true` is a power cut: QEMU ends there and a new one starts from the flash it left.
  `"crash": true` sends the task that feeds the stepper into `abort()`: the firmware's own panic
  handler runs to its end, and then a new QEMU starts here too, in which `esp_reset_reason()` answers
  `ESP_RST_PANIC`. This plays what the firmware does after a crash. **It does not play the processor's
  own reset,** in which ESP-IDF's start-up hangs in QEMU's timer interrupt: that reset, the reason the
  chip gives for it and memory that keeps its content need a real OSSM. The run goes on after either
  of them on the same timeline; the time the restart itself takes is not on it. `"still": 12000` fails
  the run if the rod gets a step pulse in that many milliseconds. Record such a run without `--tasks`:
  blocks from before the restart would count as still in use.
- Give every page change its own step. The firmware does not take every scripted click (one of two
  hosted runs missed the double press): a step that waits for the page's milestone, with
  `retry_until` on the press before it, keeps two runs on the same path, and a page that never opens
  ends the run as `incomplete` instead of passing on another path.
- `"boot": {"primed": true, "stored_drawing": true}` starts from an OSSM with one drawing in its first
  slot (`storage.py`), because nothing in a run can store one. It costs a priming boot of its own.
- `"routers": {"Home": "correct horse"}` puts Wi-Fi networks in range, with their passwords. Then
  `"save": ["Home", "correct horse"]` is Save on a phone that is on the setup page (any name and
  password, a wrong one too), and `"router": ["Home", "off"]` or `"on"` switches a router. The milestones
  `network joined` and `network stored` come when the OSSM is on a network, and when one that lets it in
  is in the flash; a refused login, a network that is not there and a stored wrong password are events of
  the run. A login takes 4 seconds, a search without a result 2.5.
- `"machine": {"stop_percent": 4.07}` sets how much a stop raises the current sensor's reading (12.2
  if left out; homing's limit is 6).
- `expect` turns numbers into a verdict: `{"homing": "ok", "ram_largest_min_at_least": 30000,
  "stack_peak_pct_at_most": 90}` (any number of the summary with `_at_least` or `_at_most`).
- Simple Penetration starts at stroke 0: turn the encoder before expecting motion.
- The engine has unit tests against a fake world: `python -m unittest discover -s software/scripts/emulator -p 'test_*.py'`.
  A new built-in scenario is validated by them automatically; add it to the workflow's default list to
  run it on every pull request.

## Live mode

```bash
python3 software/scripts/emulator/ossm_emu.py serve --ref staging            # ws://127.0.0.1:8765/live
python3 software/scripts/emulator/ossm_emu.py client --demo --save /tmp/live.radrun.json
```

`serve` boots the image in the same world and speaks `rad-live/1`: JSON text messages over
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
- `--scenario` plays a scenario while live input stays possible; `--tasks` and `--no-stacks` choose
  the recorders as for `run`.
- A session runs slower than real time (see "Speed"): draw time from the stream's `t`, never from the
  wall clock. An input showed up in the stream 30 to 500 ms after it was sent (once 3 s, with the
  heap recorder on).
- A client that connects later, or a page that is loaded again, is sent everything from the start
  of the session, then the live stream: every message once and in order. One that connects while
  the first client's commit is still being built is told to wait.
- `serve` ends its session, QEMU and GDB on Ctrl-C and on SIGTERM (what a container stop sends).

`client` is the test client: it prints the stream, sends scripted input (`--demo`, or `--script` with
`[[seconds, message], ...]`), and reports the measured speed and how long an input took to show up.

The firmware replay viewer (rad-app `apps/firmware-replay`) is the interactive client. Its Live entry
connects to `ws://127.0.0.1:8765/live?ref=<the commit picked in its bar>` and draws the session in
its three views, with a slider for the knob, encoder steps, Press, Hold, Pause, Stop and Save run.
Checked against `serve` with the built page in headless Chromium: the commit it asked for was primed
and booted, its controls drove the firmware into Stroke Engine and back to the menu, and a second
client watched the same session.

### Hosting it

Not set up anywhere. `serve` needs no credentials and no outbound network: one process, one TCP port,
a writable home folder. To put a live emulator behind an address it needs:

- **A container per session** (the `Dockerfile`), started as
  `serve --host 0.0.0.0 --wait-client --token <secret>`: the server runs one firmware at a time, the
  first client drives, and the token keeps the port from being driven by anyone who finds it.
- **About one CPU and 1 GB of RAM while a session runs**: QEMU and GDB take turns (measured: 65 % and
  35 % of a core, 0.2 GB and 0.3 to 0.5 GB of memory). **Two CPUs and about 4 GB of disk to build a
  ref**: PlatformIO's packages are 2.3 GB, a commit's worktree with its build 1.2 GB (it can be
  removed after the build), the build folder that is kept 0.1 GB. A commit that was not built before
  takes 7 to 11 minutes before its session starts (the client is sent `status` messages meanwhile);
  a built one starts at once.
- **TLS in front** (`wss://`), because a viewer served over HTTPS cannot open `ws://` to another
  host, and a proxy that keeps a WebSocket open for as long as a session lasts (an hour by default,
  `--wall-s`).
- **The repository inside**, to build refs. Building a ref runs that ref's build scripts, so the
  container must hold no secrets and reach nothing private; or start it with `--build` and builds
  made elsewhere (the workflow's build job makes one for every pull request, but keeps it in the
  Actions cache: there is no route from there to a server yet).
- **Somebody to start and stop the containers.** A session ends at its wall limit, on `stop`, or when
  the container is stopped (SIGTERM ends QEMU and GDB).

A recorded run needs none of this: the workflow's artifact is a file. Hosting is only for driving
the firmware by hand.

## Speed

Measured with the Stroke Engine demo of `client --demo` (32 s of firmware time) on a shared 4-CPU
machine, and with the three scenarios on GitHub's `ubuntu-24.04` runners (three workflow runs).
Figures are firmware milliseconds per wall second; 1000 would be real time.

| Clock | Recorders | Starting | Homing | Menu | Playing | Whole demo |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| instruction-counted (default) | world + stacks (default) | 95 | 47 | 132 | 58 | 32.0 s in 548 s |
| instruction-counted | world only (`--no-stacks`) | 152 | 44 | 150 | 53 | 32.1 s in 572 s |
| instruction-counted | world + stacks + heap (`--tasks`) | 62 | 35 | 99 | 49 | 32.2 s in 728 s |
| wall clock (`--no-icount`) | world + stacks | 688 | 600 | 636 | 658 | 450 s in 690 s |
| wall clock (`--no-icount`) | world only | 732 | – | – | – | homing failed |

| On a hosted runner (default recorders) | Firmware time | Emulator time | Speed |
| --- | ---: | ---: | ---: |
| `boot-menu` | 17.2 s | 3.0 to 4.0 min | 75 to 98 |
| `simple-penetration` | 49.5 s | 9.8 to 12.8 min | 65 to 85 |
| `stroke-engine` | 53.9 s | 8.5 to 12.4 min | 73 to 107 |

- **A run is 10 to 20 times slower than real time, whatever is recorded.** The time goes into debugger
  stops, not into the firmware's instructions: the world stops the emulator about 1,350 times per
  firmware second (the stepper queue check 615, ADC reads 450, the stepper task's cycle 250), and
  QEMU's GDB stub discards all its translated code at every stop, so each stop costs 10 to 20 ms of
  translating the same code again. Sampling QEMU showed it translating in 11 of 15 samples and
  executing in 1. Counting 64 ns per instruction instead of 8 gave the same speed.
- **`--no-icount` is for experiments only.** The firmware's clock then runs at about two thirds of real
  time while its processor gets a small fraction of that: starting took 295 firmware seconds instead of
  1.1, the carriage stayed on the hard stop for 9 to 11 s instead of 0.14 s, and one of two sessions
  failed homing. Once the menu was reached, the demo's 16 s of play took 28 s.
- **Live use.** Good for stepping through menus and settings and watching RAM and stacks move: the
  screen answers an input within half a second. Not for feeling motion: a one-second stroke takes
  about 20 s to watch.
- **What would make it faster.** Fewer stops. A QEMU built without the flush in its GDB stub's stop
  handler, or with the ADC and the stepper pulse counter modelled inside QEMU, would remove most of
  the cost; both mean maintaining a QEMU build instead of using Espressif's release as it is.

A run that crawls instead, with stalls of about a minute or a short scenario that runs into its wall
time limit, is the debugger and not the firmware: look for a `debug info:` line in the build's output
("Build a commit").

## The workflow

`.github/workflows/emulator-runs.yml` (`Emulator runs`) runs

- for pull requests into `staging` or `main`, and pushes to them, that touch `software/firmware/**`,
  this folder or the workflow;
- by hand, for any branch, tag or commit (below).

It is not a required check, needs no secrets and starts no Test Rig run.

1. **Build the staging image**: tests of this tooling, PlatformIO build of `staging` at the commit (a
   pull request's own head commit), flash image, priming boot. The build passes to the next jobs
   through the Actions cache, never as an artifact.
2. **Run `<scenario>`** (one job per scenario, in parallel): `run --gzip`, `check`, upload of the run
   file.
3. **Emulator runs**: `index.json`, a second `check`, the summary table on the run's page (with
   differences from the base branch's newest run files when there are any), and the artifact
   `emulator-runs-<sha>`: `index.json` and `<scenario>.radrun.json.gz`, kept 90 days. It fails if a
   scenario did not pass.

Every job has two checkouts: the tooling at the workspace root and the firmware to run in
`firmware-source/`. For a pull request and a push both are the same commit. A manual run takes the
tooling (and the scenarios) from the branch it is started from and the firmware from its `ref`, so a
commit from before the tooling existed, or another branch, can be recorded too. The artifact and the
run files are named after the firmware's commit; `emulator.tools` in a run file is the tooling's.

### Run it by hand for any ref

```bash
gh workflow run emulator-runs.yml --repo researchanddesire/OSSM --ref staging \
    -f ref=<branch|tag|sha> -f scenarios="boot-menu stroke-engine" -f tasks=false
```

or Actions, `Emulator runs`, "Run workflow". `--ref` is the branch whose tooling is used; `ref` is
the firmware (empty: the same branch). `scenarios` defaults to all three; `tasks=true` records RAM
by owning task. GitHub offers a manual run only for a workflow file that is on the default branch
(`main`): until this workflow has been promoted there, record another commit locally with
`run --ref`.

### What a run costs

Measured on GitHub's `ubuntu-24.04` runners (4 CPUs), three workflow runs of the three built-in
scenarios with the default recorders:

| Job | Runner time | Of which the emulator |
| --- | ---: | ---: |
| Build the staging image (with the priming boot) | 7.3 to 11.1 min | not timed apart |
| Run `boot-menu` (17 s of firmware time) | 3.8 to 4.8 min | 3.0 to 4.0 min |
| Run `simple-penetration` (50 s) | 10.4 to 13.5 min | 9.8 to 12.8 min |
| Run `stroke-engine` (54 s) | 9.6 to 13.3 min | 8.5 to 12.4 min |
| Emulator runs (index, summary, artifact) | 0.4 to 0.6 min | – |
| One workflow run | 35 to 39 runner-minutes, 21 to 25 min from start to finish | |

The artifact is about 70 KB (run files of 12 to 34 KB gzipped, 0.1 to 0.7 MB as JSON). A scenario
job costs its emulator time plus about a minute; the emulator time is 10 to 15 times the scenario's
firmware time (see "Speed"). `tasks=true` adds about a third.

`.github/workflows/emulator-container.yml` builds the `Dockerfile`, starts its tools and records
`boot-menu` inside it when the container's own inputs change.

To read a run from CI: download `emulator-runs-<sha>` from the workflow run's page (or
`gh run download <run id> -n emulator-runs-<sha>`), then open it in the viewer or use `check`,
`summary` and `compare` on the folder. `fetch-base --branch staging --out base` downloads the newest
artifact of a branch with a token in `GITHUB_TOKEN`.

## Files

| File | Role |
| --- | --- |
| `ossm_emu.py` | the command line |
| `build.py` | worktree, PlatformIO build, flash image, priming |
| `debuginfo.py` | sets a block with a negative length in the build folder's ELF debug info to zero |
| `emulator.py` | finds the tools, starts QEMU halted and the GDB driver, collects the run folder |
| `pack.py` | raw records to the viewer's keys (motion, frames, tasks, ...) |
| `runfile.py` | `rad-run/1` envelope, summary and verdict, index, check, compare |
| `serve.py`, `wsproto.py` | live mode server and test client; WebSocket framing |
| `gdbside/driver.py` | runs inside GDB: connects to QEMU, installs everything, runs, writes `result.json` |
| `gdbside/world.py` | the machine around the firmware and the world records |
| `gdbside/scenario.py` | scenario engine and live input (no GDB needed: unit-tested) |
| `gdbside/taskrec.py` | the `stacks` and `heap` recorders |
| `gdbside/stubs.py`, `stubs-ossm.json` | functions that return at once because QEMU lacks the hardware |
| `gdbside/fake_hci.py` | answers NimBLE's HCI commands so the Bluetooth host starts and advertises |
| `gdbside/fake_router.py` | the routers of a scenario with `routers`, and the phone on the setup page |
| `gdbside/nvs.py` | reads the stored Wi-Fi network from the flash image (no GDB needed: unit-tested) |
| `gdbside/live.py` | the link between the world and `serve` |
| `scenarios/` | the built-in scenarios |
| `setup.sh`, `Dockerfile`, `requirements.txt` | installation |

## Known limits

**What is not emulated, and what stands in for it.**

| Missing in QEMU | Stand-in |
| --- | --- |
| MCPWM and PCNT (stepper pulses) | `world.py` consumes FastAccelStepper's step queue by time and moves a carriage on a 181 mm rail |
| ADC | modelled current sensor (idle 3.9 %, +12 % or the scenario's `stop_percent` while the servo's target is behind a stop), speed knob and a motor supply of 24 V |
| RMT (RGB LED) | returns at once |
| Bluetooth controller | `fake_hci.py` answers HCI commands: the NimBLE host and the RAD BLE service start and advertise; no connections |
| Wi-Fi radio | `esp_wifi_start` returns success, and the station never connects. In a scenario with `routers`, `fake_router.py` answers its logins and gives it an address, but carries no data. So there is no MQTT session, TLS handshake or pairing traffic |
| The HAT | nothing answers on its UART |

So BLE commands, MQTT traffic and HAT faults cannot be scripted yet, and the RAM they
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
