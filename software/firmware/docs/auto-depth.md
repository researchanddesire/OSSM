# Find Depth (auto-depth by touch)

Menu › **Find Depth** (under Teach by Hand) sets Depth by touching the body
instead of guessing it. It needs an OSSM HAT that is the only master on the
bus with the drive in STEP/DIR control (the same as the constant-pressure
hold); anywhere else the page says "Not available" and goes back to the menu.

Logic: `lib/OSSMLogic/src/auto_depth_logic.h` (native tests
`test/test_auto_depth`). Mode: `src/ossm/find_depth/`. Bench script:
`software/scripts/auto_depth/bench_auto_depth.py`.

Release images leave this mode out until its test list below has passed with a
person at the machine (`ossm-hat.md`, "Features that wait for a test with a
person").

## What a touch does

1. **Approach.** The carriage moves out at 15 mm/s with the servo's output
   cap (0x18) where Warm Up Mode puts it at that speed (the running floor at
   15 mm/s, 9.5 %, plus Warm Up's 30 % setting's share of the way to the
   drive's own cap: about 11 % for an own cap of 30 %, 13 % for 60 %), raised
   to the pressure hold's approach cap, 20 %: on the bench a 12 % cap at
   15 mm/s clamped the output and fell 6 mm behind in free travel. The cap
   goes through the Force Limit's pressure-cap writer
   (`forceLimit::setPressureCapPercent`), and nothing moves until the drive
   confirms it. The Stiffness setting's gains are written first (they wait
   for the carriage to rest), so a touch measures with the gains play uses.
2. **Contact.** The constant-pressure hold's detector
   (`pressure_hold::ContactDetector`): the Force Limit's hold detection, the
   carriage behind its command by more than free travel trails (1.5 mm plus
   30 ms of travel, times the Stiffness lag scale) while the drive's speed
   reading shows it stopped (under 40 % of the approach speed), or the force reading
   (`docs/force-reading.md`, winding current from 0x0F / duty at 15 % duty
   and up) at 40 % or more, for 3 readings in a row. The first 300 ms are
   ignored, and a contact within 8 mm of home is refused (`tooShallow`).
3. **Confirm.** The STEP target stops. 150 ms later a full register read
   (`requestOssmHatDriveConfigRead`, as homing does) gives the settled
   following error (0x0C/0x0D): the contact point is the target less that
   error. The measured position (0x16/0x17) is read too; if the two differ
   by more than 2 mm the measured one is taken and `disagree=1` is logged
   (the sign of the error along the extension is not confirmed on a machine
   yet: bench test 3 checks it).
4. **Retract** at once, 20 mm back from the contact point at 30 mm/s, with
   the cap still low. The carriage presses for well under a second, far from
   the drive's 3 s stall halving.
5. **Found.** Depth is the contact point less the **margin** (encoder,
   0 to 40 mm, default 10). It is kept in RAM until a double press forgets it,
   the board restarts, or the machine is homed to a rail more than 2 mm
   different. Every Stroke Engine (Warm Up Mode included) and Streaming
   session then starts at that Depth:
   - Stroke Engine: its deepest point is 6 mm (its keepout) + Depth × rail,
     so Depth = (depth − 6) / rail, at most (rail − 12) / rail.
   - Streaming: Depth = depth / rail. A stroke just taught by hand still
     takes its own window.
   Both round down, so play never goes deeper than found. Simple Penetration
   has no Depth.

No path leaves the cap high: leaving drops it to the least (as the pressure
hold does), `ossmEmergencyStop` drops it whenever a pressure cap is set, and
the next play mode's `forceLimit::restart()` hands it back to the Force
Limit. Nothing here writes a tuning register.

## Controls

| Wired remote | Does |
| --- | --- |
| Press | Touch (from ready, found, no contact or stopped) |
| Encoder | Margin, 1 mm a step |
| Double press | Forget the found depth |
| Long press | Retract if out, then menu; a second long press stops at once |

The page shows the phase, the margin, the found Depth in mm with the Stroke
Engine and Streaming Depth it gives, and the live force reading and lag.

Bluetooth: RAD BLE `motion.findDepth` (state: phase, last abort, contact,
margin, depth, `strokeEngineDepth`, `streamingDepth`, touches). The menu
entry is `Menu::FindDepth` (17).

## USB serial

All builds:

- `finddepth` prints `RAD_FINDDEPTH {...}`.
- `finddepth stream <hz>` prints
  `FINDDEPTH,<ms>,<phase>,<commanded>,<measured>,<lag>,<force>,<held>,<cap>`
  while the mode runs (0 stops).

Events (always): `FINDDEPTH,session|approach|contact|confirm|found|retracted|abort|repeat,...`.

Development builds:

- `finddepth enter` presses the menu entry (from `menu.idle`).
- `finddepth go` is a press; `finddepth clear` a double press; `finddepth
  leave` a menu request.
- `finddepth margin <mm>`.
- `finddepth repeat <n>` touches n times (up to 20), half a second apart, and
  prints `FINDDEPTH,repeat,n=,mean=,range=,sd=,left=` after each.
- `finddepth set <name> <value>`: `cap` (approach cap %, 6-25; 0 = the default),
  `mmS`, `contactLag`, `contactForce`, `contactReadings`, `ignoreMs`,
  `minContact`, `settleMs`, `retract`, `disagree`.

## Constants not measured yet

Approach 15 mm/s; contact thresholds (the pressure hold's: lag 1.5 mm + 30 ms,
force 40 %, 3 readings, 300 ms ignored); `minContactMm` 8; settle 150 ms;
retract 20 mm; default margin 10 mm; disagreement 2 mm. The bench checklist
measures them.

## Bench checklist

Development build (`pio run -e development`), machine homed and in the menu,
USB serial at 115200. Every test is scripted:

```
python3 software/scripts/auto_depth/bench_auto_depth.py --port <port> --tests 1,2 --log fd.log --json fd.json
python3 software/scripts/auto_depth/bench_auto_depth.py --port <port> --tests 1,3,4,5 --pad-mm <pad> --log fd.log --json fd.json
```

1. **Entry.** Setup: menu. Steps: `finddepth enter`, wait 3 s. Log
   `RAD_FINDDEPTH`. Pass: phase `ready` (or `found`), no `FINDDEPTH,approach`
   line before a press, rail matches homing.
2. **No false trigger in free travel.** Setup: nothing in the travel.
   Steps: at `stiffness 100`, `50` and `0`: `finddepth stream 20`, `finddepth
   go`. Log the `FINDDEPTH,...` stream (largest lag and force on the way out).
   Pass: every touch ends `abort,reason=noContact` at the far keepout and
   retracts; no `contact` line. Record the largest free-travel lag and force:
   they set how much margin the thresholds have.
3. **Repeatability against a padded stop.** Setup: the pad at a known
   distance (`--pad-mm`). Steps: at `stiffness 100`, `50`, `0`: `finddepth
   repeat 5`. Log `found`, `confirm` and `contact` lines. Pass: all 5 found
   at each setting, range ≤ 2 mm at each, mean within 5 mm of the pad, means
   across the three settings within 3 mm. Also report `contact` causes,
   `disagree` count and `byError − measured` (should be under 1 mm; a steady
   offset of about twice the lag means the following error's sign is
   reversed).
4. **Margin.** Steps: one touch, then `finddepth margin 0`, `10`, `25`.
   Pass: `depthMm` = contact − margin; `strokeEngineDepth` and
   `streamingDepth` give a deepest point at or less than 1 % of the rail
   short of it. Then leave, open Stroke Engine (wired remote or
   `go:strokeEngine`): its Depth reads `strokeEngineDepth` (BLE
   `motion.depth` or the play screen).
5. **Leave during an approach.** Steps: `finddepth go`, 1 s, `finddepth
   leave`. Pass: `retracted` line, mode ends in the menu, nothing pushes
   (`force` shows no cap from the mode).
6. **Drive guard stop during an approach** (`--guard`). Steps: `finddepth
   go`, 1 s, `guard sim alarm 0x15`. Pass: `abort,reason=guard`, `retracted`
   before the error page. Reset the board after.

By hand (not scripted): a long press during an approach retracts, a second
one stops at once; the encoder changes the margin on the page; a double press
clears the found Depth and Stroke Engine starts at its default (10) again.
