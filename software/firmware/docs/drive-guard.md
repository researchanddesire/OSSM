# Thermal and supply guard, alarm messages (OSSM HAT)

The 57AIM30 reports its temperature (register 0x12), supply voltage (0x11)
and alarm code (0x0E) in every telemetry read the HAT already makes. The
drive guard turns them into protection and plain messages. Rules:
`lib/OSSMLogic/src/drive_guard_logic.h` (native tests in
`test/test_drive_guard`); firmware: `src/services/driveGuard.cpp`.

It never writes the drive. It reads, on a 20 ms esp_timer callback (no task,
no bus time), and acts through what the firmware already controls:

- **The moves.** While a play mode runs (Simple Penetration, Stroke Engine,
  Streaming), every move the firmware sends is held under a speed ceiling
  (`services/motorMotion.cpp`). The speed the user set is not touched:
  `settings.speed`, the knob and the BLE speed stay what they were, and the
  play screen shows them. A ceiling that lifts rises by at most 100 mm/s per
  second, so the carriage never jumps to a speed the user did not see coming.
  When the servo of an OSSM ALT goes silent during play, the ceiling stays as
  it is until play ends: the motor is as hot as it was. How fast a move speeds
  up and brakes stays as it is too ("Softer braking is off", below).
- **Drawn, saved and taught patterns** send their pulses themselves. They play
  slower, as if somebody had turned Speed down: the same shape over the same
  stroke, with its fastest place at the ceiling
  (`lib/OSSMLogic/src/drawn_pace_ceiling.h`). A drawing that is slower than
  the ceiling by itself plays as before. A lower ceiling counts at once, a
  higher one from 3 % more on, so that the small changes of a supply don't
  make the player plan its pulses again all the time. Speed on the screen and
  in `pattern.speed` stays; `plannedPeakMmS`, `periodMs` and `phaseRateHz`
  there show the pace that is played.
- **The output cap.** While the motor is hot the Force Limit's setting in
  force is lowered (`forceLimit::setGuardPercent`): the cap comes down by the
  Force Limit's own rules (in the motor: RAM only, units digit 0, never raised
  while the carriage is held; elsewhere: retract early). `settings.force` and
  the Force page keep what the user set; RAD BLE `motor.health` reports the
  guard's ceiling as `capPercent`.
- **Stops.** Too hot, or a halting alarm: the play screen ends play (a cool-down
  page, or the Error page with the alarm's code). The tension tests end the same
  way. While the motor is too
  hot a remote's mode request (BLE `go:` or `target.*`) is refused and prints
  `RAD_DRIVE_GUARD_REFUSED`, so the cool-down page stays up.

It works on every bus mode and on the ALT board, because it only reads.

## Thermal guard (0x12)

| Smoothed temperature | What happens |
| --- | --- |
| below 60 C | nothing |
| 60 C (`warn`) | play header "Motor warm 62C" |
| 65 C (`derate`) to 75 C (`full`) | top speed from 100 % down to 50 % (`minspeed`) of the machine's 1000 mm/s, and the Force Limit setting in force from 100 (off) down to 50 % (`mincap`), in proportion; header "Motor hot 68C", and "Hot 68C: slowed" while something really plays slower |
| 80 C (`stop`) | play ends on the cool-down page ("Motor too hot"); a remote's mode request is refused; a play start from the wired remote (after a press leaves the page) stops again at once |
| back to 60 C (`resume`) | the cool-down page goes back to the menu by itself (a press leaves it earlier) |

The register reads whole degrees; the guard smooths it over 2 s (a time
constant: a jump from 35 to 82 C crosses 80 after about 6.3 s, to 90 C after
about 3.4 s), and a level is left only 2 C below where it starts. The motor is rated to 85 C
(YZ-AIM manual v2.55). On the Test Rig a servo left pressing went from 35 to
66 C in nine minutes (`ossm-hat.md`). **None of these thresholds is measured
on a machine yet**: see the bench checklist.

## Supply guard (0x11)

- **Top speed.** The settled supply (`drive_cap::SupplyAverage`: the level
  between turn-rounds, not their peaks) times 46 mm/s per volt (`reach`) is
  the fastest a move may go: 883 mm/s on 19.2 V. Simple Penetration at 100 %
  reached 838 mm/s on 19.2 V (Test Rig Thailand, 2026-12-10); asking for more
  only made the carriage trail its command by tens of millimetres. From about
  21.8 V the cap is the machine's own 1000 mm/s and does nothing. A reading
  outside 12-60 V never caps. Never below 300 mm/s. While the cap slows
  something down, the header says "Supply 19V: slowed".
- **Turn-round peaks.** The motor brakes into the supply at every turn-round
  (19 V pumped to 25 V measured). The guard records these peaks: the latest one,
  falling 1 V/s, and the highest since the start. Motor Health, `motor.health`
  and `guard` show them. They change nothing.
- **With the Force Limit on,** a fast stroke that the guard slows can turn round
  up to 5 mm before its end. The carriage trails it and still gets to within
  1 mm of the end (simulated).
- **Low supply.** A settled supply under 18.5 V (`low`) shows "Low supply
  18V" (the serial guard stops at 18 V).

### Softer braking is off

A braking motor feeds its supply, and too high a voltage stops it with the
over-voltage alarm (0x15). The guard can brake more softly while the turn-round
peaks are high. That costs speed, and nobody has measured that it helps. So it
is off (`minaccel` 1): no voltage changes how a move speeds up or brakes.

A development build switches it on with `guard set minaccel 0.4`, until the next
restart. From 33 V (`soften`) to 36 V (`softfull`) every acceleration, which is
also the deceleration, then goes from 100 % down to 40 %. It comes back at 10 %
a second once the peaks are lower, and the header says "34V: soft braking".

- **Why 33 V.** That is about the most that a 24 V supply should reach with a
  bare rod. On the Test Rig one of 23.3 V rose to 24.1 V at Speed 40, 25.1 V at
  52, 26.8 V at 66 and 29.7 V at 80 (measured, Simple Penetration, strokes of 40
  to 45 mm). At Speed 100 that makes 31 to 35 V (calculated, not measured). A
  heavy load or a higher supply gets above it.
- **Only from the next move on.** The pulse driver has one value for speeding
  up and for braking, and it planned where to brake when the move got its
  target. A softer value on the way would carry the carriage past that point:
  80 mm in 300 ms at 40 %, by up to 55 mm. So a move that is under way keeps at
  least the braking it has (`drive_guard::accelerationForMove`), and the softer
  one is for the next move from rest. `test/test_guarded_moves` runs the real
  pulse driver and the real Stroke Engine for this.
- **Never for** a drawing, or for the Force Limit's brake against a body.

To be measured before anybody switches it on for owners:

1. How high a 24 V supply rises at Speed 80, 90 and 100, in Simple Penetration
   and in Stroke Engine, with a bare rod and with a load.
2. At which voltage alarm 0x15 comes. The manual doesn't say. It gives 24-36 V
   as the supply range (`motor_supply.h`), so it is above 36 V. We have never
   seen it.
3. That a softer brake lowers the peaks where it sets in. So far it looks as if
   it doesn't: on a supply of 19.2 V (Test Rig Thailand, 2026-12-10) a carriage
   at 705 mm/s pumped it to 21.0 V with a brake of 7 m/s2, to 22.5 V with 10,
   and to 23.6 V with 16 as well as with 49. At Speed 100 Simple Penetration
   still brakes with 40 m/s2 at the softest setting. A lower speed did help: at
   600 mm/s the supply rose to about 22 V.
4. How much longer the strokes take.

## Alarms (0x0E)

| Alarm | What it means | What the Error page says | Code |
| --- | --- | --- | --- |
| 0x10 battery | The encoder's battery is empty. The motor keeps running; homing finds the position. | nothing (Motor Health and BLE only) | |
| 0x12 overflow | Not certain, see below. | "The motor stopped with an alarm. Turn its power off and on, then restart." | A12 |
| 0x14 stall | A stall alarm. The firmware writes 0x18 with units digit 0, so this should never appear. | the same | A14 |
| 0x15 over-voltage | The supply went too high while braking. A bigger supply or a brake resistor helps. | "The motor's power went too high. Turn it off and on, then play slower or use a bigger supply." | A15 |
| anything else | See the servo's manual. | the same as 0x12 | A and the number |

The motor's manual names 0x12 only "overflow alarm" and doesn't explain it, and
we know of no machine that has shown it. Motor Health and BLE say that the motor
fell too far behind its target. It may as well mean too much current: the
manual's list is translated badly (over-voltage is "overpressure" there). The
Error page names no cause, so its step is right either way.

The Error page follows the rule for customer texts: one sentence, one step and a
code (`motor_safety_text::forAlarm`). Motor Health, BLE `motor.health` and the
serial log keep the alarm's own message.

A halting alarm during play ends play once on the Error page (which leads to a
restart, and that homes again). An alarm already there when play starts ends it
at once. Homing looks at the alarm itself, in every reading, and ends at its
second one in a row. Elsewhere it is shown on Motor Health and in BLE.

## Where to see it

- **Wired remote.** Menu > Motor Health (under Help, with an OSSM HAT):
  temperature and peak, the derate and stop temperatures, settled supply and
  its highest turn-round peak, the top speed a move may use and the braking
  share, and the alarm. While the guard has a message, the header of the play
  screen shows it in turn with its own text, three seconds each, so that
  "Pattern: 2x stop" can still be read. The Force page keeps its header.
  "Slowed" is there only while a move or a drawing is really slower than the
  Speed that is set, and for three seconds after it: not for a hot motor at a
  low Speed, and not for a stroke so short that it never gets that fast. The
  cool-down page says when play can go on ("Wait until it is below 60 C. Now
  82 C.").
- **Bluetooth.** RAD BLE sensor `motor.health`: all of the above, with the
  alarm's `alarmId`. An alarm that stops the motor comes with its title,
  message and recovery in place of the guard's own figures, because one answer
  holds 509 bytes (`lib/OSSMLogic/src/hat_answers_json.h`). The state
  characteristic (and MQTT state) adds `tempC`, `guard` (when not "ok":
  `alarm`, `hot`, `derating`, `lowSupply`, `warm`, `topSpeed`, and `softDecel`
  with softer braking switched on) and `alarm` (when not 0), only with a HAT. That text has to fit into one
  message too: next to an update's version or a pairing code it leaves out
  `tempC` and `alarm` when it gets too long (`src/ossm/state_json.hpp`).
  `motor.health` always has them.
- **USB serial.** `guard` prints one `RAD_DRIVE_GUARD {...}` line (readings,
  limits, the reach fit, thresholds, and as `header` the message for the play
  screen). `guard stream <hz>` prints
  `DRIVE_GUARD,ms,playing,tempC,thermal,volts,peakVolts,alarm,ceilingMmS,supplyTopMmS,accelShare,capPercent,notice,simulated`
  at most that often (0 stops). `guard reset` forgets peaks and the fit.
  Events: `RAD_DRIVE_ALARM code=0x15 id=overvoltage`,
  `RAD_DRIVE_GUARD_STOP tempC=80.2`,
  `RAD_DRIVE_GUARD_END_PLAY cause=alarm|hot`.

Development builds only (RAM only, back to the defaults on restart):

- `guard sim temp <C>`, `guard sim volts <V>`, `guard sim alarm <code>`
  (`0x15` or `21`): the guard reads this instead of the drive (the rest of the
  firmware still sees the real readings). `guard sim off` ends all three.
- `guard set <name> <value>`: `warn`, `derate`, `full`, `stop`, `resume`,
  `minspeed` (0-1), `mincap` (0-100), `reach` (mm/s per V), `soften`,
  `softfull`, `minaccel` (0-1, 1 = softer braking off), `low`.

The reach fit (`fit` in `RAD_DRIVE_GUARD`) keeps the highest speed over
volts seen while the drive's output (0x13) is at 95 % or more and the
carriage above 200 mm/s: that is the carriage going as fast as the supply
lets it. It is a report; set `guard set reach <value>` to try it.

## Bench checklist

Run on a development build (`pio run -e development`, the only build this
needs; `-t buildprog` to build without uploading) with an OSSM HAT, STEP/DIR
drive, the USB serial log kept, and a Bluetooth central for play commands
as in `stiffness.md` (legacy command characteristic, `setting.speedKnobAsLimit`
false first). Each test runs from a script: send the commands, collect the
lines named, apply the pass rule. Read the machine's state from the BLE
state characteristic (`state`). Before and after the run send `guard`,
`driveconfig` and `force` and keep the replies. Recover from the error page
with a USB reset (EN through RTS). The guard needs no other feature, but
this branch carries Stiffness and the force reading: leave `stiffness 100`.

1. **Readings present, nothing limited.**
   Setup: boot, home, menu.
   Steps: `guard`; `guard stream 10` for 5 s; `go:strokeEngine`,
   `set:speed:50` for 10 s, `set:speed:0`, `go:menu`; `guard stream 0`.
   Log: `RAD_DRIVE_GUARD`, `DRIVE_GUARD,` lines, BLE `motor.health`.
   Pass: `available:true`, `tempC` within 2 C of `driveconfig`'s 0x12 and
   rising slowly at most, `volts` within 0.3 V of `hat`'s; on a 19 V
   machine `supplyTopMmS` 870-900 and `ceilingMmS` the same, `accelShare`
   1, `capPercent` 100, `notice` "ok" or "topSpeed"; `playing` 1 only
   during play.

2. **Derating by temperature (simulated).**
   Steps: `go:strokeEngine`, `set:speed:100`; then `guard sim temp 62`,
   `68`, `75`, each for 8 s; `guard` and BLE `motion.forceLimit` after each.
   Log: `DRIVE_GUARD,`, `FORCE,` (`force stream 20`), `motion.forceLimit`.
   Pass: 62: `thermal:"warm"`, speed and cap untouched. 68: `speedShare`
   0.83-0.87, `capPercent` 83-87 (in `motor.health` too),
   `forceGuardPercent` the same, `motion.forceLimit.value` still what was set
   (100), and with the cap in the motor (`inMotor:true`) `capPercent` lower
   than before. 75: `speedShare` 0.50, cap 50. `header` "Motor warm 62C",
   "Hot 68C: slowed", "Hot 75C: slowed", and "Motor hot 75C" four seconds
   after `set:speed:20`. The carriage's top speed
   (from `rpm` in `FORCE,`: mm/s = rpm x 40 / 60) never above `ceilingMmS`
   + 8 % (the servo overshoots its commanded speed by a few percent while
   it catches up the following error at the end of a ramp); BLE `speed` stays 100 throughout.
   Then `guard sim temp 40`: `ceilingMmS` climbs back no faster than
   100 mm/s per second (check the `DRIVE_GUARD,` timestamps), cap 100.

3. **Cool-down (simulated).**
   Steps: in Stroke Engine at speed 50, `guard sim temp 90`; wait 6 s;
   `go:strokeEngine` again; wait 3 s; `guard sim temp 55`; wait 8 s.
   Log: `RAD_DRIVE_GUARD_STOP`, `RAD_DRIVE_GUARD_END_PLAY cause=hot`, BLE
   `state`.
   Pass: within 5 s of 90 the state is `coolDown.idle` and the carriage
   stops (rpm 0); the restart attempt prints `RAD_DRIVE_GUARD_REFUSED` and
   the state stays `coolDown.idle` (no Stroke Engine start); after 55 the state goes to `menu.idle` by itself; the machine is
   still homed (a new `go:strokeEngine` runs without homing).

4. **Alarm messages (simulated).**
   For each code `0x12`, `0x14`, `0x15`, `0x2A`: reset, home,
   `go:strokeEngine`, `set:speed:30`, `guard sim alarm <code>`.
   Log: `RAD_DRIVE_ALARM`, `RAD_DRIVE_GUARD_END_PLAY cause=alarm`, BLE
   `state` and `motor.health`; screen capture of the error page (`screen`).
   Pass: within 1 s the state is `error.idle` (0.4-0.5 s measured with
   BLE state polling), the page shows the table's
   text and code, `motor.health.alarmId` matches; the reset
   brings the machine back to homing. Then `guard sim alarm 0x10` in play:
   no stop, `alarmId:"battery"`, `notice` unchanged.

5. **Supply top speed (simulated, then measured).**
   Steps: Simple Penetration, stroke 100 %, `set:speed:100` for 20 s with
   `guard sim volts 15` (cap 690 mm/s), then `guard sim off` for 20 s.
   Log: `FORCE,` (`force stream 50`), `DRIVE_GUARD,`.
   Pass: with 15 V the carriage's peak speed 640-745 mm/s (the 690 cap
   + 8 % servo overshoot, as in test 2; 728 measured on a 23 V supply);
   without, as
   before this change. Then read `fit` in `guard`: record
   `reachMmSPerVolt` (expected 42-46 on a 19 V supply). If it differs from
   46 by more than 5 %, `guard set reach <value>` and repeat: the cap should
   sit 0-5 % above the fitted reach.
   Then a drawing, slowly, so that a short rail is enough: Streaming, stroke
   50 %, depth 70 %, one smooth wave over the whole height, `set:speed:30`
   (196 mm/s at most on a stroke of 57 mm). 20 s as it is, 20 s with
   `guard set minspeed 0.1` and `guard sim temp 78` (cap 100 mm/s), 20 s after
   `guard sim off`. At the end `guard set minspeed 0.5`.
   Log: `pattern.speed`, `FORCE,` (`force stream 50`).
   Pass: with the cap `plannedPeakMmS` at most 100 and `speedPct` still 30,
   the carriage's peak speed below the cap + 8 %, the same ends as without it,
   no jump when the cap comes and goes, and the first pace again at the end.
   `header` "Hot 78C: slowed" with the cap, and empty again at the end.

6. **Turn-round pumps, without and with softer braking.**
   Steps: `guard reset`; Simple Penetration stroke 100 %, speed 100, 20 s;
   Stroke Engine Simple Stroke 32 mm at speed 100, 20 s. `guard` after each.
   Then `guard set minaccel 0.4`, `guard set soften <peak - 2>` and
   `guard set softfull <peak + 2>` (peak = the `maxPeakVolts` just measured),
   and repeat both.
   Log: `DRIVE_GUARD,`, `FORCE,` (its `accel` column), `guard`.
   Pass: first runs: `maxPeakVolts` recorded (expected 24-26 V on 19 V, about
   33 V on 24 V), `accelShare` 1. Second runs: `accelShare` falls to 0.4-0.7
   within a stroke of the first peak, and the turn-round deceleration (`accel`
   column) scales with it. No move ends past its target. No
   `RAD_DRIVE_ALARM`. Record `maxPeakVolts` and the time of a stroke for both:
   softer braking is worth its time only where the peaks get lower. Restart to
   put the thresholds back.

7. **Real heating.**
   Setup: Warm Up Mode, depth set past a padded stop, Force Limit 100,
   `guard set derate 48`, `guard set full 55`, `guard set stop 58`,
   `guard set resume 50` (or 10 C above the starting `tempC`).
   Steps: run speed 20 into the pad until the cool-down page, at most
   15 min; `guard stream 1` throughout; then wait for the menu.
   Log: `DRIVE_GUARD,` once a second, `motion.forceLimit` every 10 s.
   Pass: `tempC` rises steadily; derating starts at 48 C (`capPercent`
   below 100, the held current in `motion.forceLimit.motorAmps` lower than
   before), cool-down at 58 C, back to the menu below 50 C. Record the
   heating rate (C/min) and the cooling rate: they size the real thresholds.
   Stop the test and report if `tempC` passes 70 C.

8. **Low supply** (only with an adjustable bench supply).
   Steps: Simple Penetration speed 100; lower the supply from 19 V to
   18.3 V in 0.2 V steps, 10 s each.
   Pass: `ceilingMmS` follows the settled supply (46 x V); `header` "Supply
   19V: slowed" all the way, and at speed 20 empty, then "Low supply 18V"
   (`notice:"lowSupply"`) under 18.5 V; the serial guard's own 18 V stop is
   unchanged.

9. **Timer and RAM.** Repeat test 2 with a RADR linked.
   Log: `RAD_HEALTH` (`ram_free`, `ram_min`), any esp_timer stack warning.
   Pass: free RAM within 1 KB of the same run on PR 123's build; no
   warnings.

Thresholds to fill in from the bench: `warn`, `derate`, `full`, `stop`,
`resume` (test 7), `reach` (test 5), `soften`, `softfull` (test 6, and the
level 0x15 actually trips at if it is ever seen).
