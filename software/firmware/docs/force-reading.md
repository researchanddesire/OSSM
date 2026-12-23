# Force reading

How hard the rod is pushing, for the force gauge, the play screen's trace and
the Force Limit's retract-early method. Until this change all three read the
drive's supply current (register 0x0F) above what free travel draws. The
supply current follows electrical power, not push: it is near zero while the
rod pushes slowly, rises with speed cubed on a free carriage, and trails the
motor by about 40 ms (`docs/ossm-hat.md`, "Force Limit and Warm Up Mode").

In a release image, and on the OSSM ALT, the retract-early method still goes by
the supply current: nobody has tested this reading there (`ossm-hat.md`, "Features
that wait for a test with a person"). The gauge and the trace use it everywhere.

The reading is now a blend of two signals that follow the push itself
(`lib/OSSMLogic/src/force_estimate_logic.h`, native tests
`test/test_force_estimate`; wired in `src/services/forceLimit.cpp`):

| Signal | Registers | Good at |
| --- | --- | --- |
| Winding current = 0x0F / (duty / 100), the power balance, at or above 15 % duty | 0x0F, 0x13 (every telemetry read) | any speed, measured not modelled; blank in the drive's dead band |
| Winding current = (duty x supply - Ke x speed) / R, below 15 % duty | 0x13, 0x11, 0x10 | low duty; noisy at high speed, where it is the difference of two large voltages |
| Following error x applied gains | 0x0C/0x0D (target minus carriage, encoder counts), 0x07 and 0x05 as Stiffness set them | low speed: shows contact before the current rises |

- 0x0F is the drive's supply current, not the winding current (stall test,
  R+D bench OSSM, 23.2 V, 2026-12-11: holding the rear stop at caps 20, 30
  and 40 it read 0.49, 1.32 and 2.47 A, x5.0 for twice the cap, while
  0x0F / duty read 2.5, 4.5 and 6.3 A, linear in the cap; supply power 56 W
  against 6.3^2 x 1.41 ohm = 56 W of copper loss at cap 40). So the power
  balance, supply over the duty share, is the winding current wherever the
  duty is clear of the dead band (`balanceTrustDutyPercent`, 15 %; at cap 10,
  duty 9.8 %, it read 0.41 A). `fromBalance` in `RAD_FORCE` and the stream
  says which one a reading used.
- The drive reports a duty with nothing to push: -4.13 % at rest with 0.004 A
  of supply current on the R+D bench OSSM (2026-12-11), which read as 12 N
  of push at rest. That offset is learned while the carriage stands still
  and the supply current is under 0.02 A, and taken off every reading
  (`force_estimate::DutyOffset`; `dutyOffset` in `RAD_FORCE`).
- The winding current's push is `|I| x newtonsPerAmp`, less what free travel
  takes: friction, a drag per m/s, and carriage-plus-rotor mass times the
  carriage's acceleration (from successive 0x10 readings).
- The following error's push is `feNewtonsPerMm x (|error| - free lag) x
  positionShare x speedShare`. The free lag is `speed x 17 ms / positionShare`
  (a softer position gain trails further; `stiffness_logic.h`). Its weight is
  1 below 20 mm/s and 0 above 80 mm/s, and 0 while the carriage is catching
  up: gaining speed towards its target at more than 5000 mm/s2, and for 60 ms
  after (`force_estimate::CatchUp`, the same threshold as the Force Limit's
  `catchingUpMmS2`). On the R+D bench OSSM (2026-12-11) the error read 200
  to 380 N at turn-rounds with nothing on the rod: the carriage passes
  through low speed there while still trailing a command that has turned. A
  carriage held by a body cannot gain speed towards its target. The reading takes the larger of the
  current's push and the weighted following error's push, so a steady hold,
  whose error the speed loop's integral works away, is not halved.
- Everything downstream keeps its scale: the push is converted to the supply
  current a carriage held still at that push draws (`I^2 x R / 19.2 V`), the
  scale the Force Limit's ceilings, `drive_cap::heldAmps`, the gauge and the
  trace were measured on. On a held carriage the old and new readings agree.
- No duty, supply or speed: the supply-current reading is used as before.

## Bus time

The following error is not in the 10-register telemetry read (0x0E to 0x17).
While the force reading wants it (source `blend`, carriage under 100 mm/s,
which is 1.25 x the speed where its weight reaches 0) each telemetry read
starts at 0x0C instead: 12 registers, four bytes more, about 2.1 ms at 19200
baud and 0.35 ms at 115200, roughly a tenth of the reading rate on a 19200
bus. Above that speed the reads are the usual ten registers. The
once-a-second full read (0x00 to 0x19) also carries it. On a bus another
master owns, the following error is used only when that master's reads
cover it. The ALT board's reader does not read it; there the reading is the
winding current alone.

The estimate is worked out once per telemetry reading on the Force Limit's
5 ms timer (the shared esp_timer task), not on every pass.

## Not measured yet

Every constant is a named starting point (`force_estimate::Constants`):

| Constant | Default | Where it comes from | Serial name |
| --- | --- | --- | --- |
| Ke, back-EMF | 0.015 V/rpm | free strokes on the R+D bench OSSM fitted 0.012 to 0.0175 with R 2.0 (2026-12-11); the datasheet's Kt gives 0.0228 | `ke` |
| R, effective winding resistance | 1.5 ohm | stall test: 1.79 / 1.50 / 1.41 ohm at caps 20 / 30 / 40 | `r` |
| Duty at which the power balance is used | 15 % | stall test dead band | `trust` |
| Motor speed above which the power balance is used at any duty | 60 rpm | bench rerun: the R/Ke fallback gave the whole free-travel p95 (110 N) | `moving` |
| 0x0F floor / quiet supply (balance used, floor taken off) | 0.004 / 0.010 A | bench rerun on 4a60e5f: slow rows with 0x0F at its floor read 26-44 N on the model | |
| Push per winding amp | 34 N/A | Kt over the 6.37 mm pulley radius | `npa` |
| Push per mm of following error at own gains | 20 N/mm | guess | `fe` |
| Friction | 0 N | bench fit -2.6 N (rod free, duty >= 15 %) | `friction` |
| Drag | 20 N per m/s | bench fit 20.1 | `drag` |
| Carriage + rotor mass at the belt | 0.5 kg | bench fit 0.47 (poorly pinned: small accelerations) | `mass` |
| Following error full weight below / none above | 20 / 80 mm/s | guess | `fefull` / `fenone` |
| Following error max age | 60 ms (was 150; a 9 mm error read at speed was counted 116 ms later) | an error read at or above `fenone` never counts | `feage` |
| Extra free lag while gaining speed towards the target | 0.00025 mm per mm/s2 | bench rerun: 0.54-0.83 mm at 1000-3400 mm/s2 leaving turn-rounds | `acclag` |
| Catch-up excuse: acceleration towards the target / hold | 5000 mm/s2 / 60 ms | the Force Limit's `catchingUpMmS2` | `catchup` / `catchuphold` |
| Free lag at own gains | 17 ms | `stiffness_logic.h` (measured 2026-12) | `lag` |

Also unverified: that 0x13's sign matches 0x10's (the winding current reads
small on a free carriage at steady speed if so), and that 0x0C/0x0D read
target minus carriage in STEP/DIR control during motion (the Drive Tuning
Lab's "Follow error 0x0C" test, `drive-tuning-lab.md`).

R and Ke can be fitted from telemetry alone: a carriage held still against a
stop gives `R = duty^2 x volts / supply amps`, and one at steady speed gives
`Ke = (duty x volts - R x supply amps / duty) / rpm`. `RAD_FORCE` prints both
fits (`fitR`, `fitKe`) for every reading that qualifies.

## Serial commands

All builds with a HAT:

- `force`: one line, `RAD_FORCE {...}`: the source, the raw registers (duty,
  volts, rpm, supply amps, acceleration), the following error (`known`,
  `counts`, `ageMs`, `wanted`), the Stiffness gain shares, the estimate
  (`windingA`, `currentN`, `freeN`, `feMm`, `feN`, `feWeight`, `pushN`,
  `heldA`), the supply-current reading (`supplyLoadA`), the one in use
  (`loadA`) and its 0-100 `percent`, `fitR`, `fitKe`, the power-balance
  signal (`balanceA`, `balanceN`, see below), and the constants.
- `force stream <hz>`: a CSV line per new telemetry reading, at most `hz` a
  second (50 at most); `force stream 0` stops. Columns:
  `FORCE,ms,seq,source,duty,volts,rpm,supplyA,accelMmS2,feKnown,feCounts,feAgeMs,posShare,spdShare,windingA,currentN,freeN,feMm,feN,feWeight,pushN,heldA,supplyLoadA,percent,dutyOffset,catchingUp,balanceA,fromBalance`
  (`duty` is as the drive reported it; the estimate uses `duty - dutyOffset`)

Development builds only (RAM only, back to the defaults on restart):

- `force blend` / `force supply`: which reading the gauge, trace and
  retract-early ceiling use. `supply` is the old reading, for comparison.
- `force <name> <value>`: set one constant (names in the table above).
- `force defaults`: all constants back.

Bluetooth: RAD BLE `motion.forceLimit` adds `pushNewtons` and `forceSource`.
The wired remote shows the reading where it did: the play screen's force
trace and the Force Limit's ceiling line.

## Power-balance signal

The drive publishes no winding-current register (manual registers 0x00 to
0x19; 0x0F is the supply, "System", current). A third signal works the
winding current out of measured values alone: power in equals power out of
the H-bridge, so winding amps = supply amps / duty (`balanceA`, `balanceN` =
`balanceA` x `npa`). It needs no R or Ke, but it divides by duty, so it is
blank below 5 % duty (`balanceMinDutyPercent`) and noisy near it, and it
counts bridge and driver losses as winding current. Since the stall test it is
the winding current the estimate uses at or above 15 % duty, and at any duty
while the motor turns at 60 rpm or more (dividing by at least 5 %); the R/Ke
model is left for a slow or still carriage at low duty with real supply
current (above 0.010 A): with 0x0F at its 0.004 A floor the winding current
is near zero, whatever the model says.

## Register scan (development builds only)

To look for an undocumented register that reports winding current (or
anything else useful), development builds have a read-only scan above the
documented range. It sends plain FC03 reads only, never a write, and only on
a bus this board owns (detected HAT, not receive-only or shared); the HAT
task takes a scan read only in a free poll slot, behind stops, position
reads and the controls snapshot, at most one every 50 ms.

- `regscan [start [end]]`: read `start`..`end` (hex or decimal; default
  0x1A to 0xFF; with only `start`, 16 registers from it; start at least
  0x1A) in blocks of 16; a block the drive
  refuses or ignores is retried one register at a time. Lines:
  `RAD_REG_START,start,end`, then `RAD_REG,0xADDR,unsigned,signed,0xHEX` per
  answered register, `RAD_REG_BLOCK,addr,outcome,exception=n` for a refused
  block, `RAD_REG_NONE,addr,outcome,exception=n` for a register with no
  answer, and `RAD_REG_DONE,answered=n`. `RAD_REG_ERROR ...` if refused.
- `regwatch <start> [count]`: read `count` registers (1 to 16, default 1)
  every 100 ms and print
  `RAD_REGW,ms,start,supplyA,duty,rpm,word1,...` (header line
  `RAD_REGW_COLUMNS`, misses as `RAD_REGW_MISS,outcome`); `regwatch off`
  stops.

Bench use: at rest in the menu, `regscan` and keep the log. Then for each
block that answered, `regwatch <block> 16` while pushing the rod by hand at
standstill, then while running Simple Stroke at speed 20 with a hand on the
rod. A winding-current register moves with the push while `rpm` is 0 and
while `supplyA` barely moves; send the `RAD_REGW` logs back.

## Stall test (development builds only)

Is 0x0F the supply current or the winding current? At a stall the winding
current rises in step with the output cap (0x18) and the supply current with
its square (the 2026-12-07 rig fit, `(0.0468 x (cap - 6.3))^2`, is a square).
`stalltest` presses the rear end stop at standstill at chosen caps and logs
what the drive reports.

- `stalltest [cap,cap,...] [holdMs]`: default `20,40,60` and 2000 ms. Caps
  are whole percents from 5 to 50 (at 60 the bench carriage went 3.4 mm
  past the stop, likely belt stretch or a skipped tooth; never above the
  drive's own); hold 200 to 2500 ms from contact (the drive
  halves its output after 3 s of stall). From the menu, homed, with an OSSM
  HAT as the bus's only master and the drive on STEP/DIR.
- For each cap: travel to 3 mm out at 10 mm/s, write 0x18 through the drive
  settings layer (RAM only, read back), press 5 mm past the stop at 20 mm/s,
  hold from contact (command more than 1 mm ahead of the carriage), come
  straight back to 3 mm, rest 1.5 s. Stops if the carriage goes more than
  1.5 mm past the stop, the machine leaves the menu, or on `stalltest stop`.
  The drive's own 0x18 goes back at the end (and on any Stop or homing).
- Lines: `RAD_STALL_START`, `RAD_STALL_COLUMNS`, then
  `RAD_STALL,cap,tMs,supplyA,duty,volts,rpm,feCounts,depthMm,lagMm` per
  reading during the hold, `RAD_STALL_SUMMARY,cap=..,n=..,supplyA=..,duty=..,volts=..,lagMm=..,aOverDuty=..`
  (means from 500 ms after contact), `RAD_STALL_ERROR ...`,
  `RAD_STALL_DONE,own18Back=1`.

Reading it: plot the summary `supplyA` against the cap. A straight line
through about the stall offset means 0x0F is winding current; a curve that
doubles twice as fast (4x for 2x the cap) means supply current. `aOverDuty`
(0x0F over the duty share) is then the winding current if 0x0F is supply.

## Bench checklist

Run on a development build (`pio run -e development`, the only build this
needs) with an OSSM HAT as the bus's only master, STEP/DIR drive, Stiffness
from PR 122 present, the USB serial log kept, and a Bluetooth central for
play commands as in `stiffness.md`'s checklist (legacy command
characteristic, `setting.speedKnobAsLimit` false first). Each test runs from
a script: send the commands, collect the lines named, apply the pass rule.
Before and after the run send `driveconfig` and `force` and keep the
replies. Tests 4 and 5 need a reference force gauge (load cell under or in
front of the rod, logged with a timestamp) and a padded stop.

1. **Signals present.**
   Setup: boot, home, menu.
   Steps: `force`; `force stream 20` for 5 s; `force stream 0`.
   Log: `RAD_FORCE`, `FORCE,` lines.
   Pass: `offsetLearned:true` within 2 s of boot, `available:true`,
   `estimate.valid:true`, `fe.known:true`,
   `fe.wanted:true` at rest, `fe.ageMs` under 60 in most lines, `pushN`
   under 3 N at rest with nothing on the rod, sequence numbers rising with no
   gap larger than 5.

2. **Fit R (held still).**
   Setup: Warm Up Mode off, padded or hard stop in reach.
   Steps: drive the rod slowly into the stop (Simple Penetration at speed 5
   with depth past the stop, or by hand with the rod held) and hold 2 s,
   five times; `force stream 50` throughout.
   Log: `FORCE,` lines; `RAD_FORCE` during each hold (its `fitR`).
   Pass: `fitR` from the five holds within 15 % of each other. Set
   `force r <median>`; record it for the constants.
   Note: after 3 s of stall the drive halves its output (0x18 units digit 0);
   keep holds under 3 s or drop the samples after the halving.

3. **Fit Ke and the sign of 0x13 (free travel).**
   Steps: Stroke Engine Simple Stroke, 130 mm, nothing on the rod, speeds 20,
   40, 60, 80, 100, 15 s each; `force stream 50`.
   Log: `FORCE,` lines.
   Pass: during the cruise part of each stroke `duty` has the sign of `rpm`
   (if not, report it: the sign convention is wrong); `fitKe` (from
   `RAD_FORCE` sent mid-cruise, or computed from the columns) consistent
   within 15 % across speeds. Set `force ke <median>`. Then with the fitted
   R and Ke: the 95th percentile of `pushN` over each run under 10 N, else
   tune `friction`, `drag` and `mass` (cruise sets friction and drag,
   turn-rounds set mass) and repeat.

4. **Against a reference gauge, by speed.**
   Setup: load cell in front of the rod, fitted constants.
   Steps: for speeds 5, 20, 50, 100, 200, 400 mm/s (Stroke Engine with depth
   just past the gauge; Force Limit 100 % or Warm Up Mode at 50 %), 20
   contacts each; `force stream 50`; gauge logged.
   Log: `FORCE,` lines and the gauge, aligned by contact onset.
   Pass: peak `pushN` within 25 % of the gauge's peak below 100 mm/s and
   within 35 % above; onset of `pushN` (first line above 5 N) no later than
   the gauge's + 30 ms. Compare with `force supply` on the same runs: the
   blend's error should be smaller at every speed under 200 mm/s. Fit `fe`
   from the low-speed runs (`feN` against the gauge at contact onset).

5. **Against a reference gauge, by Stiffness.**
   Steps: test 4 at 20 and 100 mm/s with `stiffness 0`, `50`, `100` (wait
   for `STIFFNESS,applied` before each run).
   Log: as test 4, plus `RAD_STIFFNESS` and `force` (its `gains`).
   Pass: `gains` in `RAD_FORCE` equal the applied shares (0x07 and 0x05
   applied over own); peak `pushN` within 25 % of the gauge at every
   setting; free-travel `pushN` stays under 10 N at Stiffness 0 (the free
   lag grows with a soft gain and must not read as push).
   Also, in every free-stroke run (tests 3 and 5): `feN x feWeight` under
   10 N at the turn-rounds (lines with `catchingUp` 1 count as 0).

6. **Bus time.**
   Steps: `hat` and `feedback` at rest (widened reads) and in Stroke Engine
   at speed 60 (plain reads above 100 mm/s, widened at the turn-rounds), 20 s
   each; also Simple Penetration at speed 100 for 25 s.
   Repeat all three with `force supply` (plain reads throughout) for the
   baseline.
   Log: `RAD_HAT` `sampleRateHz`, `RAD_FEEDBACK` stalls, `FORCE,` `feKnown`
   and `feAgeMs`.
   Pass: `sampleRateHz` with `blend` at least 85 % of the `supply` baseline
   at rest and no lower than the baseline while cruising; no new
   `RAD_FEEDBACK` stalls; no pattern stopping on its own; `fe.wanted:false`
   while cruising above 100 mm/s.

7. **Force Limit and the trace with the blend.**
   Steps: Warm Up Mode, padded stop, speeds 20 and 60, 20 contacts each,
   once with `force blend` and once with `force supply`. Read RAD BLE
   `motion.forceLimit` once a second.
   Pass: with the cap in the motor (`inMotor:true`), holds and held currents
   as in the Warm Up figures in `docs/ossm-hat.md` for both sources (the cap
   does the limiting; only the gauge, trace and `pushNewtons` change); the
   play screen's trace reaches the ceiling line at contact and stays near 0
   in free travel at both speeds.

8. **Retract early with the blend (no motor-side cap).**
   Setup: HAT receive-only or a shared bus, or any board where `inMotor` stays
   false; padded stop.
   Steps: Stroke Engine at speed 30 and 80 with Force Limit 30 %, 20 strokes
   into the pad and 20 free, with `force blend`.
   Pass: every stroke into the pad ends early (`yields` rises by one per
   stroke) and no free stroke does; at speed 80, no more free-stroke yields
   than with `force supply`.

9. **RAM and timer stack.** Repeat test 3 at speed 100 with a RADR linked.
   Log: `RAD_HEALTH` (`ram_free`, `ram_min`), any esp_timer stack warning.
   Pass: `ram_min` inside the budget in `software/scripts/hil/ossm_play.py`;
   no crash or watchdog reset.

10. **Power balance and register scan.**
   Steps: during tests 2 to 4 keep the `balanceA` column; at rest run
   `regscan`, then `regwatch` as in "Register scan" above.
   Log: `FORCE,` lines, `RAD_REG*` lines.
   Pass: nothing to pass; report how `balanceA` and `windingA` compare with
   the gauge, and any register that follows the push at standstill.

Send the logs back; the constants, the following-error speed band and the
pass thresholds are updated from them.
