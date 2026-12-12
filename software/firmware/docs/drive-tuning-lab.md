# Drive tuning layer and the Drive Tuning Lab

The 57AIM30 servo behind an OSSM HAT has loop gains, an acceleration ramp and
an output cap that the firmware can change over RS-485. This page covers the
layer that writes them safely (`src/services/driveTuning.h`) and the bench
tests that measure what they do (the **Drive Tuning Lab**, `src/ossm/drive_lab`).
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

## Running the lab

The lab is in the menu on **development builds only** (`OSSM_DRIVE_LAB`,
`pio run -e development`), under Help, when an OSSM HAT answers. It needs a
homed machine; choosing it on an unhomed one homes first, then press it again.

Controls, all on the wired remote:

| Do this | To |
| --- | --- |
| Turn the encoder | choose a row, scroll a result, or change a value |
| Press | start, go on, or apply |
| Double press | go back one page |
| Long press | stop everything and leave (the drive gets its own values back) |

Each result is shown on the screen and printed on the USB serial console as a
`DRIVELAB,...` line (115200 baud). Keep a serial monitor open and save the log:
it has more columns than the screen.

### Before you start

1. Flash a development build with the OSSM on USB: from `software/firmware`,
   `pio run -e development` (it uploads and opens the monitor).
2. Let it home. Nothing may touch the rod or carriage during the tests unless a
   step says so (the push test).
3. Optional: send `driveconfig` on the serial console and keep the reply. It is
   the drive's register block; compare it with the same command after the tests
   to check every register came back.
4. Choose **Drive Tuning Lab** in the menu. The first line in the log is
   `DRIVELAB,session,stroke=...,own03=...,own05=...,own06=...,own07=...,own18=...`:
   the drive's own values. Note them.

If the lab says **Not available**, the HAT is not the bus's only master (the
Test Rig's PC guard owns that bus), the drive is in serial control, or the
carriage position is not measured (leave, home again, and retry).

### Test 1: Register check

Answers the open question of which registers accept a RAM write while the
drive is in STEP/DIR control (register `0x00` = 0). The carriage stands still.

1. Choose **Register check**, press to start.
2. Each register is moved a little (gains +10 %, the ramp by 1000, the cap 5 %
   lower) and put back.
3. Read the table: `05 2001>2201 ok/ok` means the drive took the new value and
   took its own back. `REJ` means it answered but kept its old value; `--`
   means no answer.

Log: `DRIVELAB,register,<reg>,<own>,<test value>,<result>,<result back>`.

### Tests 2 to 4: Gain sweeps (0x07, 0x05, 0x06)

How the position and speed loops behave as each setting changes. At each
setting the carriage steps out by up to 30 mm at 250 mm/s (5000 mm/s²) and back
again, and the step is measured.

1. Choose **Position gain 0x07** (then **Speed gain 0x05**, then
   **Speed integ 0x06**), press to start.
2. The sweep visits half to double the drive's own gain (0x05, 0x07) or half to
   four times its integral time (0x06, longer is softer), always including the
   drive's own value.
3. Watch and listen at each setting. Note any buzzing, ringing or a carriage
   that looks soft or late. Long press stops at once.
4. Read the table: `val` the setting, `lag` how far the carriage trailed the
   command on the way (mm, mean of out and back), `os` how far it went past the
   end (mm), `set` how long it took to come within 0.1 mm and stay (ms; 9999 =
   never in the 0.7 s window). `stopped` means a step passed the abort limits
   (15 mm behind or 3 A); the drive got its own value back for the next one.

Log: `DRIVELAB,sweep,<reg>,<value>,<out|back>,<speed>,<ok|abort|timeout>,<lag mm>,<overshoot mm>,<settle ms>,<settled 0/1>,<crossings>,<final error mm>,<peak A>,<peak mm/s>,<move ms>,<samples>`.
`crossings` counts how often the carriage swung across the end after the
command stopped: more than one is ringing.

The lag includes the age of each encoder reading (a few ms at speed), the same
for every setting, so compare rows with each other rather than with zero.

### Test 5: Push test (feel)

How stiff the carriage feels at standstill with soft, stock and stiff gains.
This is the measurement for a "soft" stroke feature.

1. Choose **Push test (feel)**, press to start. The carriage moves to the
   middle of the test range and holds.
2. **Soft** (both P gains halved, integral time doubled): push the rod in and
   out by hand a few times, as you would expect a user to, then let go. The
   screen shows how far it is off its place now and at most, and the current.
   Press when done.
3. Repeat for **Stock** and **Stiff** (P gains x1.5, integral time x0.7). Try to
   push about as hard each time.
4. Read the table: `off` the furthest it gave (mm), `A` the current at that
   moment, `A/mm` the ratio (higher is stiffer).

Log: `DRIVELAB,push,<preset>,<0x05>,<0x06>,<0x07>,<peak mm>,<A at peak>,<peak A>,<rest mm>`.
`rest` is where it came to rest after you let go (should be near 0; a large
value means the integral term did not pull it back).

### Test 6: Cap vs speed (0x18)

How the output cap limits speed on a free carriage. Nothing may touch the rod.

1. Choose **Cap vs speed 0x18**, press to start.
2. At caps of 15, 20, 25, 30 and 40 % and the drive's own, the carriage makes a
   stroke of 60 % of the travel at 100, 300 and 600 mm/s, returning slowly
   between strokes.
3. Read the table: the peak speed the carriage reached (mm/s) at each
   commanded speed; `lag` means it fell more than 25 mm behind and the stroke
   was stopped (expected at the low caps and high speeds).

Log: `DRIVELAB,cap,0x18,<cap>,out,<speed>,...` (same columns as the sweep).

### Test 7: Following error (0x0C/0x0D)

Checks what registers `0x0C`/`0x0D` report while moving against the lag this
board measures, at 50, 150 and 300 mm/s. Every read is the full one during the
test.

1. Choose **Follow error 0x0C**, press to start.
2. Read the table: `own` this board's peak lag (mm), `drv` the drive's peak
   following error (mm, at 819.2 counts per mm), `slope` the least-squares
   ratio of the drive's figure to ours. Near +1 or -1 means they measure the same
   thing (the sign says which way the drive counts); near 0 means they do not.

Log: one `DRIVELAB_FE,<ms>,<speed>,<own mm>,<drive mm>,<counts>` line per full
read (paste them into a spreadsheet to plot), and a summary
`DRIVELAB,follow,<speed>,<own peak>,<drive peak>,<slope>,<pairs>`.

### Test 8: Manual tune

Any one register at any value in its range, to feel and measure.

1. Choose **Manual tune**, then a register.
2. Turn the encoder: 1 % steps from 25 % to 400 % of the drive's own value
   (`0x03`: 100 rpm/s steps). The screen shows the drive's own value, what it
   holds now, the value to set, and the carriage's offset and current live.
3. Press to apply and run one step out and back; the result line shows
   `lag`, overshoot and settling as in the sweeps. Push the rod by hand to feel
   the setting.
4. Double press to choose another register: settings add up while you stay in
   Manual tune. Double press on the register list to leave; the drive gets its
   own values back.

Log: `DRIVELAB,manual,...` (same columns as the sweep).

### Test 9: Live tune (moving)

The three loop gains changed while the carriage strokes, to feel them in
motion. Its first run is also the live-write safety check (test 4 in
`stiffness.md`): until it passes, Stiffness writes only at rest.

1. Choose **Live tune (moving)** (or send `livetune start` from the menu or
   the lab's list). The carriage strokes between the test position and up to
   60 mm further out at 80 mm/s, 1000 mm/s².
2. The lines: `07`, `05`, `06` (held now, `>` the value asked for, `/` the
   drive's own), the stroke speed, and the following error and the worst jump
   so far. Press to move to the next line, turn to change it: 0x07 and 0x05
   in percent of the drive's own value (1 to 400 %), 0x06 in ms (2 to 2000),
   speed 10 to 250 mm/s. Double press to go back to the lab's list; the drive
   gets its own values back there.
3. A change is written at the next turn-round, where the carriage stands
   still between strokes: one step per turn-round, at most 1.25 times up or
   down (`livetune ratio`), clamped to the layer's ranges with 0x05/0x07's
   parity kept. A big change takes a few strokes. The next stroke waits
   until the write has been judged (about 250 ms); with nothing to write the
   strokes run straight on.
4. Around every write the following error is watched for 200 ms: its biggest
   change between readings after the write, less the same before it, is the
   write's jump. Over 2 mm (`livetune trip`) stops the stroke and puts the
   drive's own values back; so do a lag over 20 mm, a current over 3.5 A or a
   drive alarm. Press to stroke again (at the drive's own values).

Why at the turn-rounds: the first run (2026-12-12, 23.2 V, 60 mm strokes)
wrote mid-stroke; writes jumped up to 1.1 mm at 40 mm/s and 2.2 mm at
120 mm/s (7 of 14 over 1 mm), which tripped the stop. A gain change while
moving changes the following error at speed by itself.

Serial (development builds): `livetune` (status), `livetune 07 <value>`,
`livetune 05 <value>`, `livetune 06 <ms>` (values in the register's own units),
`livetune speed <mm/s>`, `livetune own`, `livetune stop`, `livetune start`.
Bench settings, kept until a restart and taken at once: `livetune ratio
<1.05-1.5>` (most change per write), `livetune trip <0.5-20>` (mm),
`livetune dwell <0-2000>` (ms of pause at every turn-round), `livetune where
turn|stroke` (`stroke`: write anywhere, as the first version did).

Log: `DRIVELAB,live,start|settings|write|failed|abort|stopped,...` (`write`
has `turn=1` for a write at a turn-round) and once a second
`DRIVELAB,livestat,...` (held and wanted values, speed, following error,
current, writes, worst jump, writes over 1 mm).

Safety check (automatable): `livetune start`; at speed 40, 120 and 200 send
`livetune 07 <35 % of own>` then `livetune own`, then the same for 05 and for
06 (`livetune 06 2000`), 10 s apart, for 60 s at each speed. Pass: no
`abort` or `stopped` line, no drive alarm, every `write` line's `jump` under
1.0 mm (`overPass=0` in the last `livestat`). A pass as it is (`where turn`)
shows that writes at the turn-rounds are safe; `liveWritesKnownSafe` in
`lib/OSSMLogic/src/stiffness_logic.h` (writes anywhere) needs a pass with
`livetune where stroke`, which failed at 120 mm/s on 2026-12-12.

### After the tests

1. Choose **Put drive back**: it should say "The drive has its own values back".
2. Long press (or **Exit**) to leave. The machine homes again before the next
   mode.
3. Send `driveconfig` again and compare registers `0x03`, `0x05`, `0x06`,
   `0x07` and `0x18` with the reply from before the tests. They must match.
4. To check the restart path: start a sweep, press the ESP32's reset button in
   the middle of it, and let it boot. The log shows "A tuning session was cut
   short by a restart: the drive's own values go back", homing runs, and
   `driveconfig` matches again.

## What to send back

The saved serial log (every `DRIVELAB` line), the `driveconfig` replies from
before and after, the supply voltage, and notes on what each sweep sounded and
looked like. Those set the gain ranges for the soft-stroke and stiffness
features, and tell us which registers work in STEP/DIR at all.
