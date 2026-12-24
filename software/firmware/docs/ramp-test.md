# Ramp Test: Stroke Engine profiles at different drive ramp values

A tuning test for machines with an OSSM HAT. It runs the Stroke Engine's own
patterns over STEP/DIR while it changes the 57AIM30's internal acceleration
register (0x03), and records where the pulses put the carriage against where
the encoder says it went. Nothing in this test ships: it is compiled only into
the `tuning-tests-16mb` and `tuning-tests-4mb` images (`-D OSSM_TUNING_TESTS`).

## What register 0x03 does

From the YZ-AIM manual v2.55 (KinkyMakers/OSSM-Hardware,
`Hardware/Servo Tools/Gold Motor/`), section IV.1 and the register table:

| 0x03 value | Behaviour |
| --- | --- |
| below 60000 | The drive puts its own acceleration curve on the external pulses, at that many (r/min)/s. The manual warns this "will produce a lag pulse phenomenon". |
| 60000 to 60098 | No internal curve. The last two digits are the position feed-forward, 0 % to 98 %. More feed-forward means less following lag. |
| 20000 | Factory value. |

On the OSSM (20-tooth GT2 pulley, 40 mm per revolution) a value `v` below
60000 is a carriage acceleration of `v / 60 x 40` mm/s². The factory 20000 is
13,333 mm/s². The Stroke Engine plans moves up to 50,000 mm/s², so if the
manual is right, the factory value already smooths fast patterns, and the
carriage lags the pulses there. Nobody has measured this on an OSSM yet. That
is what this test is for.

## How the test keeps the machine safe

- **RAM only.** A run is a drive-tuning session (`src/services/driveTuning.h`)
  about 0x03 alone. That layer writes with FC06 only when this board is the
  only RS-485 master and the drive is in STEP/DIR control, between two
  telemetry reads, and reads the value back. It never writes 0x14, so nothing
  is saved to the drive's EEPROM.
- **The drive's own value goes back.** It goes back at the end of a run, when a
  run is stopped (long press, a remote's menu request, a fault) and before
  every homing run. The value is kept in NVS (`drvTune/orig`) before the first
  write. If the processor restarts during a run while the servo stays powered,
  the next boot writes the value back, whichever image runs then. If the
  screen ever says `FAILED`, power-cycle the machine. A power cycle always
  brings the drive back to its saved value.
- **Steps that could reach an end stop are skipped.** The test strokes the
  middle half of the rail (stroke 50 % of the usable travel, deep end at 75 %),
  which leaves a quarter of the rail plus the keepout at each end. A step is
  skipped, and logged `skipped_predicted_overshoot`, when `v² / 2a` (the
  pattern's peak speed against the drive's ramp) is more than 80 % of that
  room.
- **Excursion guard.** If the encoder puts the carriage more than 60 % of that
  room outside the commanded band, the motor is disarmed (ENA off) and the run
  ends with `ABORT_excursion`.
- **Speed knob.** As in every mode, the knob must be at zero to start. During
  the run the knob scales each step's speed (100 % runs the plan as written).
  It is read at the start of each step. Turning it to zero stops the carriage
  at once, and the step is repeated when you turn it back up.
- Long press stops the motor and returns to the menu, as in Stroke Engine.

## Programs

Each step stops the pattern, writes 0x03 if it changed, starts the pattern,
lets it settle for 2 s and then records for 6 s. A step takes about 9.5 s.

| Program | Steps | What it runs | Time |
| --- | --- | --- | --- |
| Quick check | 12 | Simple Stroke at 30, 60 and 90 % speed with 0x03 = the drive's own value, 10000, 30000, 60000 | about 2 min |
| Ramp sweep | 42 | All 7 patterns at 50 % with 0x03 = 5000, 10000, 20000, 30000, 45000, 60000 | about 7 min |
| Feed-forward | 20 | Simple Stroke and Robo Stroke at 40 and 80 % with 0x03 = 60000, 60025, 60050, 60075, 60098 | about 3 min |
| Full matrix | 105 | All 7 patterns at 25, 50 and 75 % with 0x03 = 5000, 10000, 20000, 40000, 60000 | about 17 min |

Sensation is neutral (0) in every step.

## Procedure

You need an OSSM with an OSSM HAT, the wired remote, and a computer on USB.
No Bluetooth remote should be connected, and no PC Modbus tool (GMP) or Test
Rig guard should be on the RS-485 bus. The board must be the bus master.

1. Note the drive's 0x03 value first if you can (GMP tool), so you can check
   that it comes back.
2. Build and flash the tuning image from `software/firmware/`:
   - V2 board: `pio run -e tuning-tests-16mb -t upload`
   - V1 board: `pio run -e tuning-tests-4mb -t upload`
3. Open a serial log to a file. For example, `pio device monitor -b 115200 | tee ramp-quick.log`,
   or any terminal that logs to a file.
4. Clear the rail. Nothing on the carriage, nothing in its path, and the
   machine clamped down.
5. Let the machine home. In the menu, scroll to **Ramp Test** (under Warm Up
   Mode) and press. If the machine has not homed yet, it homes first and goes
   back to the menu. Select Ramp Test again.
6. Turn the encoder to pick a program and press. Start with **Quick check**.
7. With the knob at zero the run starts and waits on "paused". Turn the knob
   to 100 % to run the plan as written, or lower to scale every step down.
8. Watch the screen. It shows the step, the 0x03 value (with its mm/s² ramp or
   feed-forward), the pattern and speed, and live max lag and end errors.
   Press once to skip a step. Long press to stop.
9. When it says "Ramp Test done", check the last line says `0x03 back to
   <your value>`. Press to go back to the menu. Save the log.
10. Plot it (any computer with Python 3 and matplotlib):
    `python3 software/scripts/ramp_test/plot_ramp_test.py ramp-quick.log`
    This writes `ramp-quick-summary.csv`, `ramp-quick-overview.png` and one
    `ramp-quick-step-NN.png` per step (commanded and measured against time, with the lag).
11. Run **Ramp sweep** next, then **Feed-forward**. Run **Full matrix** when
    the first three look sane.
12. Optional: if the drive's own value was changed earlier with the GMP tool,
    re-check it there. Power-cycle the machine before normal use if anything
    looked wrong.

## What to look for

- **Lag against 0x03 at each speed.** If 0x03 changes the lag, the manual is
  right that it shapes STEP/DIR pulses, not only Modbus moves.
- **End errors.** `deep_end_err_mm` and `shallow_end_err_mm` are positive when
  the carriage went past the commanded end (overshoot) and negative when it
  fell short (a lagging carriage that reverses early). Short, fast strokes at
  low ramp values should fall short.
- **60000 versus 600xx.** This shows whether feed-forward reduces the lag with
  no ramp.
- **Peak current** (`peak_amps`). A gentler ramp should lower the turn-round
  current spikes.
- Note any noise, belt slap or harshness for each step by hand. The log can't
  hear.

## Log format

All lines are CSV on the USB serial console, beside the usual log.

```
RAMP_TEST,begin,program=...,steps=N,original=20000,travel_mm=...,band_mm=a..b,margin_mm=...,baud=...
RAMP_TEST,columns,step,reg03,ramp_mm_s2,ff_pct,pattern,speed_pct,samples,max_lag_mm,rms_lag_mm,deep_end_err_mm,shallow_end_err_mm,cmd_min_mm,cmd_max_mm,meas_min_mm,meas_max_mm,peak_amps,result
RAMP_TEST,<step>,...,ok | skipped_predicted_overshoot_<mm>mm | skipped_by_button | ABORT_excursion_meas_<mm>mm
RAMP_TRACE,<step>,<t_ms>,<cmd_mm>,<meas_mm>,<lag_mm>,<amps>
RAMP_TEST,end,completed=N,steps=N,aborted=no|<reason>,restored=1|0,reg03=<original>
RAMP_TEST,refused,possible=0|1,known=<value>
```

Positions are in the Stroke Engine frame in mm (deeper is larger). Lag is
commanded minus measured. Each encoder reading is compared with the pulse
count at the moment the reading was taken, which is its arrival time less the
reply's transfer time at the bus baud rate. `RAMP_TRACE` lines come at the
telemetry rate (about 30 to 45 a second).

`refused` means the HAT could not write 0x03. Either the board is not the only
bus master (a PC tool or rig guard is on the bus), or the drive is not in
STEP/DIR control (register 0x00 = 1), or its registers could not be read, or
another tuning session is still open.

## Code

- `lib/OSSMLogic/src/ramp_sweep_logic.h`: register meaning, programs,
  overshoot bound, recorder (native tests: `test/test_ramp_sweep`)
- `src/ossm/ramp_test/ramp_test.cpp`: the run, screen, log, restore
- `src/services/driveTuning.h`: the 0x03 write, the read-back and the way back
  to the drive's own value, shared with Stiffness and the Drive Tuning Lab
- `src/ossm/state/machine.h`: `rampTest` states
