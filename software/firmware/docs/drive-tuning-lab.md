# Drive tuning layer and the Drive Tuning Lab

The 57AIM30 servo behind an OSSM HAT has loop gains, an acceleration ramp and
an output cap that the firmware can change over RS-485. This page covers the
layer that writes them safely (`src/services/driveTuning.h`) and the live
tuning screen that edits them while the machine strokes (the **Drive Tuning
Lab**, `src/ossm/drive_lab`).
The rules for each register are in `lib/OSSMLogic/src/drive_tuning_logic.h`,
with native tests in `test/test_drive_tuning`.

## What the layer does

- **Registers.** Only `0x03` (acceleration ramp), `0x05` (speed loop P), `0x06`
  (speed loop integral time), `0x07` (position loop KP) and `0x18` (output cap).
  Nothing else can be sent: not `0x14` (save to EEPROM), not `0x00`, `0x04`,
  `0x08`, `0x09` to `0x0B` or `0x19`.
- **RAM only.** `0x14` is never written, so a motor power cycle always brings
  back the drive's saved values.
- **Low digits.** `0x05` and `0x07` keep the parity of the drive's own value
  (it selects the STEP edge and the alarm output's polarity). `0x18` is always
  written with its units digit 0 (no stall alarm; the drive halves its output
  after 3 s of stall instead).
- **Where.** Only where this board is the bus's one master and the drive runs
  on STEP/DIR, the same place the Force Limit writes `0x18`. The HAT reader
  sends one register write between two telemetry reads, checks the echo, and
  asks for a full read to confirm the drive kept the value. A write the drive
  answers but does not keep is reported as **rejected**.
- **Putting the drive back.** The drive's own values are read at the start of a
  session and stored in NVS before anything is written. They are written back
  when the session ends, on every stop (long press, emergency stop), on the
  error page, on entering the menu, before every homing run, and after a
  processor restart (the servo stays powered through a restart and keeps its
  RAM). Homing fails with "Motor settings could not be reset" if they cannot be
  confirmed. While a session holds `0x18`, the Force Limit's cap writer waits.

## Live tuning screen

The lab is one screen: the carriage strokes and the loop settings are edited
live while it moves.

1. Flash a development build (`pio run -e development`). Check the drive's
   saved values over USB serial with `driveconfig` and note them.
2. Menu → Help → **Drive Tuning Lab** (shown only when an OSSM HAT answers).
   An unhomed machine homes first; then press it again.
3. Turn the speed knob to zero if the screen asks for it (safety preflight).
4. Turn the speed knob up: the carriage strokes between 10 mm and about 60 %
   of the stroke at the knob's speed. Ramps take about a quarter of the stroke.
5. The screen shows all four settings at once, the selected one inverted:

   | Row | Register | Encoder step | Range (the manual's) |
   | --- | --- | --- | --- |
   | `spd` | `0x05` speed loop proportional | 2 (parity kept) | 0 to 10000 |
   | `pos` | `0x07` position loop KP | 2 (parity kept) | 60 to 30000 |
   | `int` | `0x06` speed loop integral time (ms) | 1 | 2 to 2000 |
   | `cur` | `0x18` output (PWM) cap | 10 = 1 % (units digit 0) | 0 to 600 |

   `int` at 2000 turns the speed loop's integral action off (the manual,
   section on disk loads: "Speed KI is set to 2000 to cancel the integral
   action"); the row then reads `off`. Smaller values mean a stronger
   integral.

   A quick spin of the encoder moves the gains in big steps. Gain rows show
   the register value and the percent of the drive's own value; `cur` shows
   the register value, its percent and the drive's own percent. A `*` means
   the value was asked for and the drive has not read back with it yet.
   The title shows the speed and the last stroke's peak lag and current.
   The fifth row is live, moving or standing: `L` is the lag in mm (the
   command where it was when the drive sampled its encoder, minus the
   encoder; positive when the carriage is nearer home than its command), `F`
   is the drive's own following error from `0x0C`/`0x0D` in mm (read five
   times a second), and the current in A. Pushing on a standing carriage
   shows in both.
6. **Press**: select the next setting (spd → pos → int → cur → spd).
   **Turn**: change the selected setting; it is written at once (RAM only,
   shaped as above). **Double press**: put the selected setting back to the
   drive's own value. **Long press**: stop and leave; every setting goes back.
7. If the carriage trails the command by more than 25 mm, draws more than 4 A,
   or the drive reports an alarm, the stroke stops, every setting goes back to
   the drive's own value and the fifth row says why. Turn the knob to zero,
   then up again, to carry on.
8. After leaving, `driveconfig` must show the values from step 1.

### Serial log

Every line starts with `DRIVELAB,` so it can be filtered from the console:

- `DRIVELAB,session,stroke=…,near=…,far=…,own05=…,own07=…,own06=…,own18=…`
- `DRIVELAB,set,<name>,0x<reg>,<value>,own=<own>`: each edit
- `DRIVELAB,stroke,<n>,<out|in>,<speed mm/s>,<0x05>,<0x07>,<0x06>,<0x18>,<peak lag mm>,<peak A>,<peak mm/s>`: each leg
- `DRIVELAB,stopped,lag=…,amps=…,alarm=…,…`: a fault stop
