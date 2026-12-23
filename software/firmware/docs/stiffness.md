# Stiffness

Stiffness (0 to 100) sets how much the rod gives when it meets a body. It is
separate from the Force Limit: the Force Limit caps the peak push (register
0x18), Stiffness changes how hard the servo fights an offset from its target
at any force. 100 is the drive's own loop gains (stock, firm). Lower settings
soften three 57AIM30 registers, written to the drive's RAM only:

| Register | What it is | Softer means |
| --- | --- | --- |
| 0x07 | position loop KP | less pull per mm of offset: the rod yields like a spring |
| 0x05 | speed loop P | the motor fights a push less hard |
| 0x06 | speed loop integral time, ms | a steady offset builds force more slowly (2000 ms is the softest) |

Release images leave Stiffness out until its test list below has passed with a
person at the machine (`ossm-hat.md`, "Features that wait for a test with a
person").

Code: rules and table in `lib/OSSMLogic/src/stiffness_logic.h` (native tests
`test/test_stiffness`), the service in `src/services/stiffness.h`, the page in
`src/ossm/pages/stiffness.cpp`. Writes go through the drive tuning layer
(`src/services/driveTuning.h`, `docs/drive-tuning-lab.md`).

## Where it works

Only where this board is the RS-485 bus's one master and the drive runs on
STEP/DIR, as the Force Limit's motor-side cap. On a shared bus, a drive in
serial control or the ALT board the setting is kept but nothing is written.

## How it is applied

- The setting is mapped to a table of (0x07, 0x05, 0x06) rows, as shares of
  the drive's own values, interpolated between rows (the integral time
  geometrically). Rows at 0/25/50/75/100: position share 0.08/0.25/0.50/0.75/1,
  speed share 0.15/0.35/0.60/0.82/1, integral at least 2000/1000/400/150 ms/own.
  On the bench drive (own 0x07=3000, 0x05=3000, 0x06=10) Stiffness 0 is
  0x07=240, 0x05=450, 0x06=2000: near the bottom of the manual's ranges
  (0x07 from 60, 0x05 from the layer's floor of 100).
  **None of this is measured yet**; the rows come from the manual's ranges and
  are to be replaced from the Drive Tuning Lab's sweeps and the checklist below.
- Floors: never under 8 % of the own position gain or 15 % of the own speed
  gain; never firmer than the drive's own values; 0x05/0x07 keep the parity of
  their units digit; everything clamped to the tuning layer's ranges.
- On the Stiffness page (feel test): after homing, the page turns the motor
  on and holds the carriage where it stands, opens the same session and
  writes each change 250 ms after the knob stops, so it can be felt by
  pushing the rod. Leaving the page puts the drive's own values back.
- During play. When a play mode starts with a setting under 100, a
  tuning session records the drive's own 0x05/0x06/0x07 (never 0x18 or 0x03),
  then the change is written once the commanded carriage has stood still for
  250 ms: at the start of play (speed 0), or when the pattern is stopped with
  the speed at 0. A change during a running pattern goes in at the
  turn-rounds instead: one step (at most 1.25x of one register, in write
  order) each time the stepper ends a move or reverses
  (`stiffness::TurnDetector`, `turnStep`). The Drive Tuning Lab's former Live tune
  showed writes at a stopped turn-round jump 0.18 mm at most at 40 to
  200 mm/s, and writes mid-stroke 3 to 4 mm at 120 to 200 mm/s
  (2026-12-12), so writes anywhere stay off (`liveWritesKnownSafe`). A
  pattern does not stop at its turn-rounds, so each turn-round write's jump
  is measured on the Force Limit's lag (`STIFFNESS,turnwrite,...`); one over
  2 mm turns turn-round writes off until play ends
  (`STIFFNESS,turnwrites,off`), and changes wait for rest again. Going from
  100 to 0 takes about 30 turn-rounds.
- Write order keeps the inner loop at least as stiff as the outer one: softer
  writes 0x07, then 0x05, then 0x06; firmer the reverse.
- The drive's own values go back on every way out of play: menu, long press,
  emergency stop, error page, before homing, after a processor restart (all
  the tuning layer's own paths); the service then ends its session.
- The Force Limit's hold detection allows for the softer drive: a free
  carriage trails its command by about 17 ms of travel at the own gains and
  by (own 0x07 / applied 0x07) times that when softer, so the press and
  retract tests' allowance for speed grows by the same factor
  (`drive_cap::Controller::setLagScale`). Without that, a soft drive at
  200 mm/s reads as held.
- The 1 mm following envelope belongs to serial (Modbus) motion only, where
  Stiffness does nothing.

## Controls and readouts

- Wired remote: menu entry **Stiffness** (under Warm Up Mode, with an OSSM
  HAT). It homes first if needed. Turn to set, press (or double or long
  press) to go back; a long press here does not drop the home. The page
  holds the carriage and applies each value live; the top right reads
  `feel` (holding, at 100), `...` (waiting for the knob to rest), `live`
  (the drive has it) or `fail`, and the register lines show what the drive
  holds now against its own. The setting is
  stored when the menu opens; a Bluetooth or serial change is stored at once
  outside play, and during play once it has been applied.
- Bluetooth: legacy text command `set:stiffness:<0-100>` (does not take motion
  ownership, like `set:force`); RAD BLE setting `motion.stiffness` (value,
  available, active, pending, waitingForRest, failed, the applied and own
  gains, lagScale). The state JSON carries `stiffness` beside `force` when a
  HAT answers.
- USB serial: `stiffness` prints one `RAD_STIFFNESS {...}` line (all builds
  with the serial backend). Development builds also take `stiffness <0-100>`,
  which sets it as the page would and prints the line. The service prints
  `STIFFNESS,session,...`, `STIFFNESS,applied,...`, `STIFFNESS,failed,...`,
  `STIFFNESS,restored,...`, `STIFFNESS,preview,...` (page opened, carriage
  held) and `STIFFNESS,stack,free=...`. Every place that drops the home prints
  `HOME,dropped,ms=...,why=...` (a Stop, long press, home or fault names the
  state it left). `driveconfig`
  shows registers 0x05, 0x06, 0x07 as the drive holds them.

## Bench checklist

Run on a development build (`pio run -e development`) with an OSSM HAT as the
bus's only master, STEP/DIR drive, the serial monitor logging, and a Bluetooth
central for the play commands (the legacy command characteristic
`522b443a-4f53-534d-1000-420badbabe69`, as `software/scripts/hil/ossm_play.py`
uses it; set `setting.speedKnobAsLimit` false first, so a Bluetooth start does
not wait for the knob). Each test can run unattended from a script: send the
serial and BLE commands, collect the lines named, and apply the pass rule.
Before and after the whole run, send `driveconfig` and keep both replies.

1. **Defaults change nothing.**
   Setup: boot, home, `stiffness 100`.
   Steps: `go:strokeEngine`, `set:speed:30` for 20 s, `set:speed:0`, `go:menu`.
   Log: all `STIFFNESS,` lines, `driveconfig` before and after.
   Pass: no `STIFFNESS,session` line; 0x05/0x06/0x07 identical in both
   `driveconfig` replies.

2. **Apply at rest, restore on stop.**
   Setup: `stiffness 0`.
   Steps: `go:strokeEngine` with speed 0, wait 2 s, `stiffness`, then
   `driveconfig`; `go:menu`, wait 3 s, `stiffness`, `driveconfig`.
   Log: `STIFFNESS,session`, `STIFFNESS,applied`, `STIFFNESS,restored`, both
   `RAD_STIFFNESS` lines, both `driveconfig` replies.
   Pass: `applied` within 1.5 s of play start, its p07/p05/p06 equal to the
   `RAD_STIFFNESS` `target`, and `driveconfig` shows them during play; after
   the menu, `restored` and `driveconfig` back to the own values.
   Repeat with a long press and with `go:menu` sent mid-pattern (speed 40):
   same pass rule.

3. **Feel and lag across speeds.** At 0, 25, 50, 75 and 100:
   Steps: `stiffness N`; `go:strokeEngine`; wait for `STIFFNESS,applied`
   (none at 100); `set:speed:` 10, 30, 60, 90 for 15 s each; RAD BLE
   `motion.forceLimit` read once a second (`lagMm`, `pressing`, `holds`).
   Log: those readings, `RAD_STIFFNESS`, drive alarm (`hat`).
   Pass: no drive alarm (0x0E), no hold or `pressing` with nothing touching
   the rod, peak `lagMm` within 1.5x of `0.017 x lagScale x speed` mm.
   By hand (optional): push the rod at rest at each setting and note the
   give.

4. **Live writes (decides `liveWritesKnownSafe`).**
   Steps: change 0x07, 0x05 and 0x06 on the Drive Tuning Lab's live screen
   while the carriage strokes, at 40, 120 and 200 mm/s. (Run on 2026-12-12
   with the lab's former Live tune entry and its `livetune` serial command,
   which the one-screen lab replaced: turn-round writes passed, mid-stroke
   writes failed.)
   Log: `DRIVELAB` lines, alarms, any audible clunk, carriage position.
   Pass for "safe": no alarm, no jump of more than 1 mm in the carriage
   position at a write, every write read back. Until this passes, changes
   wait for rest.

5. **Change during play goes in at the turn-rounds.**
   Steps: `stiffness 100`, `go:strokeEngine`, `set:speed:40`, then
   `stiffness 0`; wait 30 s; `stiffness 100`; wait 30 s. Repeat at speed 70
   and 100, and in Simple Penetration.
   Log: `STIFFNESS,turnwrite` (each write's jump), `STIFFNESS,applied ...
   at=turns`, any `STIFFNESS,turnwrites,off`, drive alarms.
   Pass: `applied ... at=turns` both ways at each speed, every `turnwrite`
   jump under 1.0 mm, no `turnwrites,off`, no alarm, and the stroke shows no
   visible kick at the ends. A `turnwrites,off` line means changes in that
   play waited for rest (`waitingForRest:true`), as before.

6. **Stability at both ends.**
   Steps: at 0 and at 100, Simple Penetration at speed 100 and Stroke Engine
   Deeper at 100, 30 s each, rod free.
   Pass: no alarm, no oscillation heard or seen at the turn-rounds, the
   stroke reaches within 5 mm of its depth at 0 (soft lag shortens it), and
   no `RAD_FEEDBACK` stall.

7. **Force Limit together.**
   Steps: Warm Up Mode with `stiffness 30`, padded stop in reach, speed 20
   and 60, 20 contacts each.
   Pass: holds counted only at contact, `motion.forceLimit` held currents
   within the Warm Up figures in `docs/ossm-hat.md`, and 0x18 never written
   by Stiffness (`STIFFNESS` lines never name 0x18).

8. **Restart and homing.**
   Steps: `stiffness 0`, start play, wait for `applied`, press reset.
   Pass: the boot log says the drive's own values go back, homing succeeds,
   `driveconfig` shows the own 0x05/0x06/0x07, and `RAD_STIFFNESS` still reads
   0 (stored setting).

9. **Not this bus.** With the HAT in receive-only or a shared bus (`hat`
   shows `passive`), `stiffness 0` and play.
   Pass: no `STIFFNESS,session`; `RAD_STIFFNESS` `available:false`.

10. **RAM.** Repeat test 3 at 0 with a RADR linked.
    Log: `RAD_HEALTH` (`ram_free`, `ram_min`) and `STIFFNESS,stack,free`.
    Pass: `ram_min` inside the budget in `software/scripts/hil/ossm_play.py`;
    stack free above 512 bytes.

11. **Page feel at the soft end.**
    Steps: open Stiffness (homes first if needed), turn to 100, 50, 25, 0,
    pausing 2 s at each, pushing the rod by hand at each; then back to 100 and
    press out.
    Log: `STIFFNESS,preview`, `STIFFNESS,applied` for each, `driveconfig` on
    the page at 0, then after leaving.
    Pass: an `applied` line within 1 s of each pause; at 0 the rod gives
    clearly more than at 100 and settles back without oscillating, and no drive
    alarm (watch for position-deviation alarms at 0 when pushed hard); after
    leaving `restored` and own values in `driveconfig`; no `HOME,dropped` line.

Send the logs back; the table rows, the 250 ms rest time, the floors and
`liveWritesKnownSafe` are updated from them.
