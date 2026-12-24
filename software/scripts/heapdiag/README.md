# OSSM heap diagnostics

Tools for finding out where the OSSM's internal RAM goes and why its largest
free block shrinks. They read the `staging-heapdiag` build
(`software/firmware/src/services/heapDiag.cpp`), which is staging plus block
maps, heap tracing and task stacks on the USB console. Every other build
compiles none of it, and it is never released.

## Build

```sh
cd software/firmware
pio run -e staging-heapdiag
```

It costs about 0.5 KB of internal data RAM and 4.2 KB of IRAM against
staging: the trace records live in RTC slow memory and the block maps in the
IRAM heap left after the code, which nothing else uses. (A plain
`MALLOC_CAP_EXEC` request falls back to the data RAM it is measuring once the
IRAM heap is full; `heapDiag.cpp` refuses such a buffer.)

## Console commands

| Command | Prints |
|---|---|
| `heapmap` | every internal heap region (`RAD_HREG`) and a block map of all of them now (`RAD_HSNAP now` / `RAD_HMAP`) |
| `heapmin` | the block maps taken at the lowest largest block (and, if IRAM had room for a third buffer, the lowest free total) since boot or `heapreset` |
| `heapreset` | starts the lowest-point maps again |
| `heaptasks` | every task: priority, core, stack address, bytes of stack never used, TCB (`RAD_HTASK`); and per task name `RAD_HSTACK live|ended <name> <stack block bytes> <bytes never used> <times ended>`, which keeps the deepest use of tasks that have ended since boot |
| `heaptrace start` | traces allocations still held (leak mode) in two halves of 64 records: when one is half full the trace switches to the other and prints it. A dump that shows 64 records overflowed and lost its oldest records (busy Wi-Fi or TLS starts can do that) |
| `heaptrace once` / `all` | one window in leak mode, or every allocation and free (no rolling) |
| `heaptrace stop` / `dump` | ends the trace / prints its records with six call frames each (`RAD_HTRACE`); a dump of a running trace switches halves first |
| `heaptrace boot <start_ms> [stop_ms]` / `noboot` | the trace window for the next boot only; by default every boot traces from `setup()` to 90 s |
| `heaptl on` / `off` | the once-a-second line `RAD_HEAPT ms free largest min_ever alloc_blocks free_blocks failures` (on by default) |
| `heapdiag` | status of all of the above |

A failed allocation prints `RAD_HFAIL` and a backtrace at once, from any task.

ESP-IDF 4.4 traces only malloc, realloc, free and heap_caps_malloc/realloc/free.
This build also wraps `heap_caps_calloc`, `heap_caps_malloc_prefer` and
`heap_caps_calloc_prefer` (mbedTLS, NimBLE, lwIP and the Wi-Fi driver allocate
through them) and routes them through the traced `heap_caps_malloc`; their
records start with a `__wrap_` frame, so they keep five frames of the caller.
Still untraced: `heap_caps_aligned_alloc`, `heap_caps_realloc_prefer` and
anything allocated before `setup()`.

Tracing puts a short critical section on every malloc and free. A block map
holds one heap's lock (interrupts off on that core) while it walks that heap:
`RAD_HSNAP` reports the longest hold in microseconds, from about 70 µs at boot
to about 1 ms with 600 blocks once MQTT is up. The lowest-point maps are taken
whenever a new low appears, motion included.

## Reading a log

```sh
python software/scripts/heapdiag/heapdiag.py LOG... --elf .pio/build/staging-heapdiag/firmware.elf --out report/
```

It writes `report/report.md`, one SVG map per snapshot (16 bytes per pixel,
coloured by owner: task stacks and TCBs from `heaptasks`, everything else from
the traced call sites) and `report/timeline.svg`. For each snapshot it lists
the used blocks that split free space, ranked by the hole their release would
leave. It needs only Python 3 and the Xtensa `addr2line` from PlatformIO.

## Addresses from a release's crash

A crash prints addresses, and the 4 MB image leaves out the file and line of a
failed check. No release keeps its `firmware.elf`, but a second build of the
same commit puts every function at the same address (compared for 1.0.81, both
images, on 2026-12-23). Build the release's version commit again, with the
PlatformIO version `publish_firmware.yml` installs, and look the address up
there. V1 is `production-4mb`, V2 is `production`:

```sh
cd software/firmware
RELEASE_BUILD_SHA=$(git rev-parse HEAD) pio run -e production-4mb
~/.platformio/packages/toolchain-xtensa-esp32/bin/xtensa-esp32-elf-addr2line \
  -pfiaC -e .pio/build/production-4mb/firmware.elf 0x400d1234
```

## On the Test Rig

`rig_session.py` runs the standard scenarios (boot, Wi-Fi and MQTT up, homed,
two minutes of Stroke Engine over Bluetooth, Bluetooth reconnects, Wi-Fi
rejoin) as a manual, preemptible bench session under the RS-485 guard, keeps
only the diagnostic lines and heartbeat numbers, then writes the restore image
and parks the OSSM. Its docstring has the command line. Run it from the
desktop session, as `ossm_ble_pair.py`, because Windows Bluetooth needs it.

`stack_session.py` is the same session with a longer stress plan, for sizing
task stacks: two boots (the first start of a new image, then a normal start),
Stroke Engine with every pattern at three speeds, Simple Penetration, the
streaming, update and pairing pages, Bluetooth rounds, a Wi-Fi rejoin and a
second play. It asks for `heaptasks` at every step.
`STACK_SESSION_HAT=off` in the environment runs the variant with one boot
without the OSSM HAT and stores `hat auto` again at once.
`python stack_session.py --table LOG...` prints each task's stack and deepest
use over the logs given.
