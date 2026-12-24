# OSSM V2.3 RS-485 HAT

Every OSSM moves its motor with STEP/DIR pulses, with an OSSM HAT and without
one. The HAT adds an RS-485 link to the 57AIM30 servo. Over it the firmware
reads the servo's position, supply current, supply voltage and alarm, and
writes a few of its settings. It never moves the motor over RS-485.

What the readings are for:

- **Homing** finds the end stops by the servo's own current instead of the
  board's current sensor.
- **The interlock** allows pulses only while the servo answers and follows them
  ([When the motor may move](#when-the-motor-may-move)).
- **The measured position** replaces the step count wherever the firmware
  reports where the carriage is.
- **The Force Limit** limits how hard the machine pushes
  ([Force Limit and Warm Up Mode](#force-limit-and-warm-up-mode)).

Earlier releases could also move the servo by position commands over RS-485,
with a motor guard, a stop timer and commissioning probes of its own. That only
worked with a servo already in RS-485 control, and after a qualification at
every start that no app or remote offers. All of it is gone. What is left of it
in the settings store is described under
[A board that remembers its HAT](#a-board-that-remembers-its-hat).

This guide is about the classic ESP32 boards. The ESP32-S3 OSSM ALT has a
reader of its own (`src/services/ossmHatAlt.cpp`). It looks for the servo at
boot, at 115200 and 19200 baud, reads it every 5 ms and never writes to it. Its
readings feed the `motor::` functions only: homing, the measured position and
the Force Limit's current reading. The ALT has no ENA line and no interlock on
the readings. A servo in RS-485 control is reported in the serial log at boot.

The pinout, AIM register scaling and leading-zero reply workaround come from
[Alex Warner's HAT work](https://github.com/KinkyMakers/OSSM-Hardware/tree/faa79768fccbdbec5b236f6c96457b45fcaca74c/Hardware/Servo%20Tools/Gold%20Motor/RS485-Hat-Test).
`lib/AimFrame` preserves his framing source and its provenance/license. The
standalone motion test and historical hardware trees are not imported.

## Wiring and detection

| V2.3 J9 signal | ESP32 GPIO | HAT function |
| --- | --- | --- |
| IO2 | 2 | DE/~RE, LOW receives |
| IO15 | 15 | Unused; remains available as expansion 2 |
| IO22 | 22 | UART TX |
| IO33 | 33 | UART RX |

On the standard board GPIO2 and GPIO15 are ESP32 strapping pins, read at
reset: a circuit on the expansion header must not hold them at a level while
the board resets.

The HAT also needs 3V3 and ground. Its motor connector requires the isolated
RS-485 interface's 5V supply, A, B and ground, plus the motor's separate supply;
see Alex's wiring reference. A powered ESP32 alone does not prove motor power.

There is no dedicated HAT presence pin. `ossmHatDetected()` becomes true only
after a CRC-valid request/reply supplies the complete alarm/current/voltage/
position register block from motor address 1. It remains true after an outage;
`readOssmHatTelemetry()` separately rejects samples older than 250 ms. An absent,
unpowered, incorrectly wired or differently addressed motor cannot be detected.

`getOssmHatPresence()` reports this as installed `yes`, `no` (discovery
finished without an answer), `checking` or `off` (`hat off`), with the bus mode
of a detected HAT. The USB console prints it as one readable `OSSM HAT:` line
when it is first known and again if a HAT answers later; the `hat` record and
the BLE `motor.hat` reading carry it as `installed` and `busMode` (see
`docs/serial-identity.md` in the repository root).

Discovery listens at 115200, 19200, 9600 and 38400 baud before attempting any
read-only FC03 probe. Successful operation locks the baud. Reconnection searches
again without changing motor baud or identity. The main state machine waits up
to ten seconds for initial discovery before selecting its sensor backend.

At start-up the search is quick when the bus is silent
(`lib/OSSMLogic/src/hat_discovery_logic.h`): 100 ms of listening at each baud
rate, then the probes with 20 ms between them. A HAT at 19200 baud is found
0.6 s after the search starts (4.9 s before 2026-12-11), and a board that has
never had a HAT is done after one round of probes, in about 0.9 s (7.2 s
before). One byte heard while listening puts the whole search back on the
earlier timing (0.7 s of listening per baud rate and a second of silence before
each probe), so a bus with another master is approached as carefully as before.
The search goes on in the background at the earlier timing, so a servo that is
switched on later is still found.

GPIO2/22/33 stay reserved during discovery and reconnection, even when no HAT
answers. Both BLE GPIO interfaces reject writes to these pins, and ADC surface
reads skip them because `analogRead()` can change UART pin modes. The alternate
`AJ_DEVELOPMENT_HARDWARE` display uses GPIO22; HAT initialization is disabled for
that conflicting pinout.

## Turning the HAT off

The serial command `hat off` (see `docs/serial-identity.md` in the repository
root) makes the next boot run as a board without a HAT, as an
`OSSM_HAT_DISABLED` build does: no reader task or discovery, DE held LOW so
nothing is sent on the bus, and homing on the board's analog current sensor.
GPIO2/22/33 stay reserved. `hat auto` turns detection back on, also from the
next boot. The ALT board skips its HAT probe the same way.

## When the motor may move

The rule is in `lib/OSSMLogic/src/step_dir_interlock.h`: with a HAT, the
firmware sends pulses and holds ENA LOW only while the servo answers and reports
STEP/DIR control. Register `0x00` holds the control mode: 0 is STEP/DIR, 1 is
RS-485. A servo in RS-485 control does not run the pulses it gets. It counts
them, and runs them all when control is handed back. A pulse sent to it is a
move at a moment nobody chose.

| State | What it means | Pulses |
| --- | --- | --- |
| `NoHat` | No servo readings. The board's own sensors do the work. | allowed |
| `Ready` | Telemetry at most 250 ms old, and register `0x00` = 0, read at most 2 s ago in the same run of telemetry. | allowed |
| `MonitorSilent` | A HAT was detected, and its telemetry or its control reads stopped. | refused |
| `DriveNotStepDir` | The servo answers and is not in STEP/DIR control. | refused |
| `HatMissing` | This board remembers its HAT and none has answered. | refused |

Telemetry alone is not enough: the block at `0x0E` leaves the control mode out,
and a stream of positions cannot make current and voltage appear fresh.

**Every way to the motor goes through one service** (`src/services/motorSafety.h`):

- `lib/OSSMLogic/src/motor_authority_logic.h` decides who may use the motor: one
  homing run by its ticket, or one mode by its control revision. A stop or a
  fault takes that away from both at once.
- The look at the servo and the change of ENA happen under one lock, which every
  stop takes too. No enable can slip in between.
- A stop first raises ENA with one register write, then flushes the pulses that
  are already queued.

**A task watches while the motor is enabled.** It looks every 5 ms, at the
highest priority on core 0. When the condition is gone it raises ENA, flushes
the pulses and latches a fault, which stays until a restart or a reviewed reset.

- **On this board's own bus** it does so while a homing run or a mode uses the
  motor. In the menu the servo only holds its place, and one that stops
  answering there was switched off or unplugged. Nothing is moving then, and the
  next mode homes first
  ([A servo that lost its reference](#a-servo-that-lost-its-reference)).
- **On a bus with another master** it does so whenever ENA is LOW, in the menu
  too. Taking the servo out of STEP/DIR control is how that master stops the
  motor.

What the task does not watch while a mode runs: the servo's alarm, its current
and supply voltage, and the distance between the step count and the encoder. The
Force Limit reads the current for the user's own setting, and the servo has
limits of its own. Homing looks at the alarm in every reading, and at the supply
before each pass ([Homing with the readings](#homing-with-the-readings)).

What ends a move is that no more pulses come. ENA (GPIO26) is the servo's enable
line, not a motor-power switch, and it cannot be relied on alone: a servo may go
on holding its last target with ENA HIGH
([A servo left pressing on a stop](#a-servo-left-pressing-on-a-stop)). Nor can
register `0x01`, the servo's output enable: in STEP/DIR control the servo answers
a write to it with the register unchanged. Nothing in this firmware removes motor
power.

### This board as the bus's one master

A HAT that hears nobody else polls the servo itself. The reader task reads ten
registers from `0x0E` (telemetry) at a nominal 20 ms interval, and once a second
all 26 registers from `0x00`, which carry the control mode. A gap in the
telemetry, or a full read that got no answer, brings the next full read forward.

A servo in RS-485 control is refused here. That is not its normal state: a bench
tool, another controller or a saved servo setting put it there. The firmware
writes nothing to such a servo, neither the control mode nor the output, because
handing control back would run the pulses it has stored. Switching the motor's
power off and on returns the servo to STEP/DIR control, unless RS-485 control
was saved in the servo itself. The next full read shows it and pulses are allowed
again. The home is gone by then, so the next mode homes first.

### Shared PC safety bus

Modbus RTU does not arbitrate between masters. A HAT that observes another
master, such as the Test Rig's independent PC guard, stays receive-only until
reboot. It correlates that master's FC03 requests and replies and sends nothing.
Motion is STEP/DIR as everywhere else, with the other master as the independent
monitor:

- Homing uses the current and position decoded from the other master's reads.
- The other master must read register 0 with count 26 at least once a second
  alongside its telemetry polls. Without that the interlock has no control mode
  to go by and refuses.
- If the reads stop, or the drive leaves STEP/DIR control, while ENA is LOW, the
  board stops the motor and latches G2 or G16 (see the table below).
- Settings such as the Force Limit's output cap are not written. The Force Limit
  then works by the current reading.

`motor.driveSafety` reports `stopMethod: external-guard` and the USB `hat` record
reports `externalGuard: true` in this arrangement. The PR hardware workflow
flashes the ordinary staging image, which the Test Rig guard's polling keeps
receive-only. `RAD_HIL_HAT_LISTEN_ONLY=1` builds a diagnostic image that is
receive-only from its first instruction.

An ordinary build listens first, requires a quiet bus before probing, and latches
receive-only mode after observing another master. Listen-first discovery is not
an arbitration guarantee: use the explicit listen-only build when sharing any
bus with another master.

### What the user sees

The Error page shows one short sentence, one step to take and a code
(`lib/OSSMLogic/src/motor_safety_text.h`). The serial log keeps the engineering
reason, as `RAD_GUARD fault=<n> reason=<text>` for a fault. A code keeps its
meaning for good; the missing numbers belonged to motion over RS-485.

| Code | What happened | What clears it |
| --- | --- | --- |
| G2 | The servo's readings stopped while the motor was in use (on a shared bus: while it was enabled). | Motor power off and on, then a restart |
| G4 | The monitor could not start at boot. The motor stays off. | A restart |
| G16 | The servo left STEP/DIR control while the motor was in use (on a shared bus: while it was enabled). | Motor power off and on, then a restart |
| B1 | A homing run or a mode was refused: the readings are stale (`MonitorSilent`). | Motor power off and on, then a restart |
| B2 | Refused: the servo is in RS-485 control (`DriveNotStepDir`). | Motor power off and on, then a restart |
| B5 | Refused: this board remembers a HAT and none answers (`HatMissing`). | Motor power on, then a restart; `hat off` if the HAT was removed for good |
| H0 | A step of homing failed, and nothing was wrong any more when the reason was looked up. | A restart |
| H1 | The servo read less than 18 V with the carriage at rest. | A 24 V supply, then a restart |
| H2, H3 | The servo did not take back its own gains (H2) or its own output cap (H3) before the home. | Motor power off and on, then a restart |
| H4 | A HAT answered for the first time while the home was being set up without one. | A restart |
| H5 | No reading came to tie the finished home to. | A restart |
| H6 | The servo pressed on something before the home and could not be taken off it. | Motor power off, free the rail, then a restart |
| H7 | The board read a motor supply under 10 V. | The power supply, then a restart |
| H8 | A pass saw no end stop on its whole way: the motor does not turn, a stop hardly raises its current, or it pressed on the front stop from the start ([below](#without-a-hat)). | Motor power off, the wiring checked, then a restart |
| A and two digits | The servo stopped with this alarm of its own ([drive-guard.md](drive-guard.md#alarms-0x0e)). | Motor power off and on, then a restart |

G codes come from a fault that stopped the motor, B codes from a refusal before
anything moved, H codes from homing and A codes from the servo.

If G16 or B2 comes back every time you switch the motor's power off and on,
another tool has saved RS-485 control in the servo itself. This firmware never
does that. Set the servo back to STEP/DIR control with that tool, and save it.

**No fault is stored in flash.** A restart starts over, and the board homes
again only if the servo answers and follows STEP/DIR at that moment. Earlier
releases kept a fault across restarts, but only for a servo in RS-485 control.
Their stored entries are ignored.

On the test bench a fault can also be cleared without a restart, by the reviewed
reset over RAD BLE: `target.guardReset` with `reviewed: true`. Only development
and staging builds offer it (`remote_surface::kBenchImage`); a release image and
the OSSM ALT answer it like an unknown path. It stops the motor again and then
wants proof from the HAT that it stands still: 100 ms without movement, less
than 0.5 A, a supply between 18 and 36 V, no fatal alarm, ENA HIGH and the servo
in STEP/DIR control. A monitor that never started (G4) cannot be reset this way.
The reset never enables the motor; the next mode homes first.

After G2 the serial log also has a `RAD_GUARD_RX` line with the UART reader's
progress. Its uptime fields `tripAt`, `pollAt`, `byteAt` and `publishAt` give
the time of the fault, the reader's last loop entry, its latest software byte
read and its most recent snapshot publication, in milliseconds.
`bytesSinceSample` and `crcSinceSample` count decoded bytes and CRC rejections
since the most recent accepted telemetry frame. The counters are sampled during
draining and at publication. Physical byte arrival and UART hardware overruns
require separate measurements.

### Homing with the readings

The rules are in `lib/OSSMLogic/src/homing_contact_logic.h`; the homing itself is
`src/ossm/homing/homing.cpp`.

**Two sensors look for the stop.** The servo's own current (limit 1.2 A) arrives
every 20 to 50 ms. The board's current sensor (limit 6 % above its level at
rest) is read every millisecond, and counts when three readings in a row are
over. Whichever shows a push first ends the seek. The command then stops where it
stands, without the ramp of a normal stop, which used to run 0.85 to 1.55 mm
further into the stop (bench, 2026-12-13).

**One or two touches.** The first touch comes at 25 mm/s, harder than a loose
belt holds. The pass then backs off 3 mm and touches the stop again at 5 mm/s.
A belt that skipped a tooth on the first touch has moved the stop by 2 mm
([belt-tension-test.md](belt-tension-test.md#belt-slip-during-homing)). When
nothing is there on the second touch, the first one was no stop, and the pass
seeks on. On a bench it touches once, because a guard with an eye on the servo
may allow one short contact per stop:

| `HOMING_CONTACT ... why=` | When | Touches |
| --- | --- | --- |
| `normal` | a HAT that is the bus's one master, or no HAT | 2 |
| `shared-bus` | another master is on the servo's bus, as on the Test Rig | 1 |
| `hat-off` | switched off with `hat off` over USB; not when only one restart ran without the HAT | 1 |
| `weak` | no HAT, and the first touch was a push below the limit ([below](#a-stop-that-barely-shows)) | 2 |

**A missing reading does not end a home.** For up to 300 ms the board's sensor
looks alone. In a move the motor interlock is usually first: it stops the pulses
once the telemetry is 250 ms old (G2). An alarm of the servo ends the home once
it stands in two readings in a row (code A and the alarm's number,
[drive-guard.md](drive-guard.md#alarms-0x0e)). The encoder battery's warning
(0x10) does not.

**The first pass counts from where it starts.** It sets the step count to zero
once the carriage stands free, and after it has found the far stop it goes back
to that place, fast and by that count alone. An older count need not fit the
carriage: the motor lost its supply while the board ran on, or somebody moved
the rod. The way back then ended in a stop at 250 mm/s.

**A pass that finds no stop goes back before the error shows.** It ends after
500 mm or 40 s. The carriage may then be pressing on a stop whose load stayed
under both limits, with the servo's target far behind that stop. The servo
would go on pressing on the Error page and after a restart
([below](#a-servo-left-pressing-on-a-stop)), until somebody cuts its power. So
the pass first takes the target back to where it began, at 100 mm/s. A stop, an
alarm, lost readings and the motor guard end this way as they end a seek.

**Without a HAT the level at rest can hide a press.** See
[below](#without-a-hat).

`test_homing_rail` runs the real homing code on a simulated OSSM: all of these,
and normal homes with and without a HAT. The simulated servo keeps its whole
way in mind, as its manual says; on a machine a target was seen up to 21 mm
behind a stop.

**The supply is judged at rest only**, once in each pass before its seek: the
servo has to read 18 V or more within a second, or the home ends with H1. While
the carriage moves or presses nothing looks at it. Meeting a stop pulls a 19 V
supply down to 15 to 16 V for a moment (bench, 2026-12-15), which homing used to
report as lost feedback.

### The board's own supply reading

From rev 2 on the board reads the motor supply itself, through a 1:40 divider on
IO39 (`src/services/boardSupply.*`), at boot and every 5 s. Rev 1 has the
servo's alarm line on that pin; its readings are outside 3 to 60 V and count as
none (`motor_supply::boardReading`). The menu shows the reading at the top left.

Under 10 V the DC supply is most likely unplugged, or a USB-C adapter did not
agree a PD voltage:

- The serial log prints `BOARD_SUPPLY low volts=...`.
- While homing, a "Low Power" page takes the place of the homing page. Homing
  goes on. A click hides the page until the supply has been good again.
- Every Error page and every stop of a belt test says that the motor has no
  power (H7), in place of its own reason. That one goes to the log as
  `BOARD_SUPPLY ... was="..."`. A supply that cuts out under load silences the
  HAT and drops the motor current, which otherwise reads as lost feedback or as
  a slipping belt (bench, 2026-12-15).

### Going on without the HAT

After G2 or B1, a servo that stopped answering, the Error page offers to go on
without the readings, and says that the Force Limit goes with them. The click
restarts the board once as `hat off` (`requestOssmHatOffForNextBoot()`, a flag
in RTC memory). It homes on the board's current sensor and opens the menu. The
next restart, or switching the power off and on, uses the HAT again.

The page does not offer it after any other fault, while the board reads its
supply low, with `hat off`, or when another master guards the bus. A restart
that a remote asks for is a plain one, on this page too.

### A board that remembers its HAT

Releases that could move the servo over RS-485 stored `requireHat` in the NVS
namespace `motorGuard` once they had found a HAT whose servo was in RS-485
control at 115200 baud. Nothing writes or clears that flag any more, but it is
still honoured: such a board does not move until its HAT answers. Without the
HAT it cannot see whether the servo is still in RS-485 control, where the pulses
would be stored. A HAT whose servo followed STEP/DIR never set the flag.

At start-up such a board keeps probing for 7.2 s before it calls the bus silent,
because a servo powered up together with the board may not answer the first
probes.

If the HAT was removed for good, send `hat off` over the USB console and restart.
The board then runs as one without a HAT. The flag is kept for when `hat auto`
turns detection back on.

## Reading and writing the servo

One task owns UART2 (`src/services/ossmHat.cpp`). Everything on the bus goes
through it.

**Reading.** A reply that does not arrive is asked for again after the time the
request and its whole reply take at the bus's baud rate plus 15 ms
(`pollReplyWaitMs`: 32 ms for the ten-register read and 48 ms for the 26-register
read at 19200 baud), not after the 100 ms that other exchanges wait. One lost
reply then leaves readings 55 to 75 ms apart, inside the 100 ms homing accepts.
With the old 100 ms wait a single lost reply during a homing move failed the
homing with "OSSM HAT feedback lost". On a 19 V machine replies are lost now and
then, often in the first seconds after boot, and where they land depends on the
build: released 1.0.76 lost one before homing began in 2 of 16 boots; a build
whose boot timing differed lost one during the homing move in 6 of 17. With the
shorter wait that same build homed in 15 of 15 boots (2026-12-08). Since
2026-12-23 homing also waits for a missing reading
([Homing with the readings](#homing-with-the-readings)).

The reader takes bytes from the UART driver one hardware FIFO (128 bytes) per
call, and at most 512 bytes (its receive ring) per pass before it publishes
(`lib/OSSMLogic/src/uart_drain.h`). Do not go back to one byte per call. When
the ring is full, the ESP-IDF driver can wait one RTOS tick in every read call.
One byte per call then drains about one byte per millisecond, against about 3.4
from the Test Rig guard's polling, so the pass never ends. On the rig that held
the guard's snapshot stale for 0.9 to 5.3 s shortly after MQTT started, and the
guard refused motion on 4 of 20 cold boots.

**Writing.** Any task may ask for a setting; the reader sends it between two
telemetry reads (`writeRegister`). It does so only while this board is the bus's
one master and the servo is in STEP/DIR control, and only for the registers in
`ossm_hat::settingRegister()`:

| Register | Setting |
| --- | --- |
| `0x03` | Acceleration curve |
| `0x05` to `0x08` | Loop gains |
| `0x18` | Output cap (the Force Limit) |

None of them moves the motor. The control mode (`0x00`), the output enable
(`0x01`), the gear (`0x0A`, `0x0B`), a target position (`0x0C`), the save register
(`0x14`) and everything else are refused, so nothing outlives the motor's power.
`0x01` is left out on purpose: switching the output back on after the shaft was
turned by hand is a move that no interlock has seen. A feature that needs it has
to bring a rule of its own.

The servo confirms a write (FC06) by repeating it. The answer is matched on
address, function and register, not on the value: a servo that declines a value
answers with its own, and that must not look like another master's request. Any
other request on the bus makes the board receive-only. A new setting gets a
request of its own under `stateMux`, like `requestOssmHatOutputCap()`, and is
served in the reader's loop.

On a classic ESP32, the read-only USB command `driveconfig` returns
`RAD_DRIVE_CONFIG <observation uptime in ms> <57-byte reply in hex>` or
`RAD_DRIVE_CONFIG unavailable`. The reply comes from the most recent fresh,
correlated FC03 read of registers 0 through 25 and includes the address,
function, byte count and original CRC. This command adds no traffic to RS485.
Use the register table in the YZ-AIM manual to interpret the words. Loop gains,
the acceleration ramp and the output cap can be changed in the drive's RAM
through the drive tuning layer and measured with the Drive Tuning Lab on
development builds (`drive-tuning-lab.md`). The Stiffness setting softens 0x05, 0x06 and 0x07
during play through the same layer (`stiffness.md`). Register
`0x03` selects the drive's internal acceleration curve below 60000. The
electronic gear ratio is in `0x0A/0x0B` and the input function in `0x19`.

## Runtime helpers and units

- `getMotorPositionMm()` uses fresh measured feedback after homing establishes
  encoder polarity and a stopped home reference. Otherwise it returns the
  existing command-counter estimate; `motorPositionUsesRs485()` exposes the
  choice.
- `readMotorCurrentAmps(float&)` and `readMotorVoltageVolts(float&)` return false
  when fresh physical measurements are unavailable. They never invent a voltage
  from an ADC current input or relabel ADC values as amps.
- AIM position is 32768 encoder counts per revolution, independent of the
  configured 800 STEP/DIR pulses per revolution. Conversion uses the configured
  pulley travel, learns direction from a homing traverse, and preserves Native
  and StrokeEngine coordinate frames without changing the motor's absolute
  encoder. An outage invalidates the reference even if it occurred between
  telemetry consumers' reads; another home is needed to restore measured
  position, and the machine asks for one before the next mode (see "A servo
  that lost its reference" below).
- `getMotorPositionMm()` is in millimetres in the shared counter's current frame
  (`services/stepper.h`). Native reads 0 at the homed rest position and counts
  extension negative; StrokeEngine reads extension minus the 6 mm keepout. The
  frame is set at mode entry and by homing and is kept in the menu, so the
  value's sign and origin follow the last mode used.
- The RAD BLE Motion sample, the payload of a `motion.position` sensor stream,
  reports `positionMm` in that frame with two values that do not depend on it.
  `extensionMm` is the distance from the homed rest position: 0 at home and
  positive toward the far end of travel in every mode
  (`position_telemetry_logic::extensionMm`). `travelMm` is the travel measured
  by homing, `calibration.measuredStrokeSteps` at 20 steps per mm; it is 0 until
  a home has measured it. `100 * extensionMm / travelMm` is the position as a
  percentage of travel. `extensionMm` has the same source as `positionMm`,
  named by `positionSource`.

With a HAT, homing looks at the servo's current and at the board's own sensor side
by side ([Homing with the readings](#homing-with-the-readings)). Their limits,
`Config::Hat::homingCurrentAmps` (1.2 A) and `Config::Driver::sensorlessCurrentLimit`
(six ADC percentage points above the level at rest), are not interchangeable. A
board without a HAT has the second one only.

At the backed-off zero, homing waits for at least three fresh encoder readings
spanning 60 ms with less than half a native step of shaft movement before
recording the physical origin. Stroke and Depth use this origin. A failed
final zero reference requires a new home.

Feedback that stays lost stops pulses and disables output, including during
retreat and final reposition. So does a fatal alarm (the AIM battery warning
`0x10` is permitted).

### A servo left pressing on a stop

The servo keeps its STEP target when the processor restarts, and it goes on
holding that target with the enable pin off. A pattern that ended with the
carriage against a stop therefore leaves the servo pressing: on Test Rig
Thailand on 2026-12-10 the reading at rest rose from 1.3 A to 2.5 A and the
motor went from 35 to 66 C in nine minutes. Up to 1.0.78 a homing run could not
start from there. A pass takes the first reading over
`Config::Hat::homingCurrentAmps` for the end stop, so both passes "found" a stop
at once, no traverse taught the encoder's direction, and the run failed with
"OSSM HAT position reference failed. Re-home before use." A reset repeated it;
only a motor power cycle cleared it.

A pass with an OSSM HAT now frees the carriage first
(`unloadRestingPress` in `src/ossm/homing/homing.cpp`, decisions in
`homing_logic::RestUnload`):

- With the outputs enabled and the motor at rest, a reading above 0.3 A means
  the servo is pushing on something or carrying a load (a free carriage reads
  0.004 A). A carriage that reads free starts its pass at once; nothing below
  happens.
- For a loaded one it reads the drive's following error (registers 0x0C and
  0x0D, low word first, in encoder counts: the target's place minus the
  carriage's). At rest that is 0.01 mm; with the processor reset at the moment
  a pass touched the rear stop it was 0.81 mm. The HAT reader makes its next
  read the full one when asked (`requestOssmHatDriveConfigRead`), so this does
  not wait for the once-a-second read. A receive-only HAT waits for the bus
  master's full read.
- Above 0.2 mm the servo's target is somewhere the carriage cannot get to. One
  move takes the target back by the error and 1 mm more, so that a stop the
  carriage had squeezed lets go of it. Native pulses count the encoder up on
  the machines measured; if the error grows by what was meant to cancel it,
  the machine counts the other way round and the next correction goes the
  right way. At most three corrections, and the target never further than
  45 mm from where it stood.
- With the target back, while the reading is still above 0.3 A it steps
  0.5 mm further away, reading again 150 ms after each step, 5 mm at most.
- If the error cannot be brought down, or the reading stays at or over the
  homing threshold, the run fails with "Motor is pressing on something and
  could not be freed. Turn the motor power off and on." A load that reads over
  0.3 A with the target where the carriage is (a heavy load, a vertical
  machine) is not a press: the pass starts from where the carriage stood.
- The pass's start reading for the encoder's direction is taken after this, and
  the contact thresholds are unchanged.

Don't go by the current to find the way out. The first version (OSSM#98)
stepped away from the side the drive's output said it pushed and turned round
when the reading rose, and failed its first run on a machine (Test Rig
Thailand, 2026-12-11). A 57AIM30 that has pressed for a few seconds halves its
own output: register 0x18 fell from 560 to 280 over about three seconds with
nothing written, and a 3.99 A press read 0.86 A. The homing pass writes the
cap back before it looks (`forceLimit::releaseDriveCap`), and the drive also
puts it back by itself when the carriage moves, so the reading rose between
the first look and the first step. That was taken for "wrong way": the steps
went 20 mm into the stop (at full output the reading is the same however deep
the target lies), came back, and the pass was let through on the halved
0.84 A, which is under the homing threshold. Both passes then met a stop at
once and the run ended on the error page.

#### Without a HAT

Nothing shows such a press on a board without a HAT. The current of the press is
part of the level that the board measures at rest, a stop has to stand out from
that level, and none does. Three rules help (`homing_contact::LevelAtRest`,
`leaveLastStop` in `homing.cpp`):

- When the carriage gets free in a seek, the reading falls. As soon as its
  average (64 readings) is more than 2 % under the level, it becomes the new
  level. A carriage that runs free read up to 1.5 % over the level at rest in
  16 homes (Test Rig, 2026-12-23), so 2 % under it is a press that has ended.
- The way back of that pass ends where the carriage got free, not where the pass
  began.
- A home that was stopped on its way to a stop may have left the motor pressing
  there. The next home first goes back the way the carriage came, 10 mm at most
  (further after a [weak push](#a-stop-that-barely-shows)), and measures the
  level again. It ends that move at once if a stop is in the way, because
  somebody has moved the rod since.

So a motor that presses on the rear stop homes again: the first pass goes away
from it. **One that presses on the front stop doesn't.** The first pass goes
further into that stop, nothing falls and nothing stands out, and the home ends
with H8. Only the motor's power can end this press, so the page asks for that
first. These rules have run on the simulated rail only.

#### A stop that barely shows

On some machines the motor draws so little that a stop raises the board's
reading by less than the 6 % that end a seek. One that a customer has reads
4.07 % (rad-app#3716). With a limit of 3 % it homes, but on other machines a
stiff rail reads that much too, so the limit stays. Instead a pass without a HAT
looks a second time, and only when the first look has found nothing
(`homing_contact::WeakPush`, `lookAtWeakPush` in `homing.cpp`):

1. The seek notes where a push of 3 % or more began that went on for 10 mm and
   reached 3.5 %. A stiff spot is shorter. It still goes the whole way, so a
   machine whose stops reach 6 % homes as before.
2. If it has met no stop, the carriage goes back to 10 mm in front of that place,
   at 100 mm/s, and the level at rest is measured again. If that reads 1.4 % or
   more above the first level, the carriage still presses: the push had begun
   behind the stop, and the pass ends with H8. A servo that has halved its output
   would still show 1.75 %.
3. A touch at 5 mm/s, with a limit of 3 %, then has to find the stop between
   there and 6 mm past the place.

The first home after a start therefore takes up to 30 s longer, and the motor
presses on the stop for most of that time. Until the next restart the board
remembers that its stops are weak: every later seek ends once such a push has
gone on for 10 mm, and goes straight on to steps 2 and 3.

A stiff stretch of 10 mm or more can be taken for a stop on such a machine. That
makes the stroke shorter, never longer.

**A stop that shows about 6 %** gets over the limit by chance, or only once the
motor has pressed for a while. The command is far behind it by then, and the
second touch confirmed the wrong place, because the carriage was still pressing.
On the simulated rail the stroke came out as much as 230 mm longer than the rail.

So a pass without a HAT reads the level at rest once more, 3 mm in front of every
stop that it found (`stillPushes`), and prints it: `HOMING_REST pass= aboveRest=
freeBelow=`. The carriage is free there on nearly every machine, and the pass goes
on as before. If it still shows 1.4 % or more, `touchAgainForSure` goes back to
10 mm in front of the place where the push began, so that the carriage stands
free, and comes again at 12.5 mm/s, half the speed of the first touch. Now 6 % and
then 7.5 % both have to show within 2 mm of the place that was found:

- A stop behind a stiff stretch, where the servo goes on holding the carriage,
  does that.
- A reading that grows while the motor presses follows the time and not the
  place, so at half the speed it gets to 6 % somewhere else. One that got there by
  chance does so somewhere else, or not at all. The pass goes on with steps 2 and
  3, and the stroke ends where the push began.
- A stop of 6 to 7.5 % behind a stiff stretch is not confirmed either. The stroke
  then ends in front of the stiff stretch: shorter, never longer.
- On a rail that is stiff over its whole length such a stop ends the home on the
  Error page, because the carriage stands free nowhere.

The second touch may have to go the whole way behind the push again, at half the
speed, and it presses all that time if the stop is where the push began. So it
has 20 s (`sureTouchLimitMs`). Where that is not enough, the place is not
confirmed. Steps 2 and 3 after it get the 40 s of a pass once more.

A home that somebody stops in this time leaves the servo's target as much as
300 mm behind the stop. The next one goes back to 10 mm in front of the push
first, and if that one is stopped on its way, the one after it does. All of this
has run on the simulated rail only, not on a machine with such stops.

### A servo that lost its reference

The servo's encoder counter starts again when the servo's own power is cycled,
and the servo forgets its STEP target with it. If the processor stays up
meanwhile (on USB, for instance), its step count and the measured home both
describe a carriage that may have been moved since. Up to 1.0.78 only
`positionSource` showed it (`rs485` became `stepper`): the machine still
reported `homed: true`, and the next pattern ran in a frame that was off by
however far the rod had moved. On Test Rig Thailand on 2026-12-10 retractions
(which have no force limit, by design) met the machine's own rear stop at
100 mm/s with 4.2 A nine times.

The firmware cannot ask the servo whether it restarted. What it has is the
telemetry continuity: a number that changes whenever no valid reading arrived
for more than 250 ms (`ossmHatFreshnessMs`), which is about ten polls in a row
when this board is the master. One lost reply is asked for again within 40 ms
and changes nothing. The rule (`home_reference_logic.h`,
`src/services/motorFeedback.cpp`):

- The measured home stands while the servo's readings are fresh and of the
  continuity the home was taken in. The first reading that is stale or of
  another continuity ends it, and the loss is remembered until the next homing
  run begins (`motorHomeReferenceLost()`). Readings that resume do not bring it
  back.
- A homed machine whose measured home is lost gives up its home
  (`homing::dropHomeIfReferenceLost`): in the menu within a quarter of a
  second, so `homed` over Bluetooth and in the `OSSM_HEALTH` heartbeat turns
  false, and in any case where a mode is about to start (the `isNotHomed`
  guard). The mode request then homes first and ends in the menu, like any
  request on a machine that is not homed. Nothing moves until a mode is asked
  for.
- While a mode uses the motor, a gap that long stops it with code G2 ("When the
  motor may move" above). It may be a servo that restarted or a reader task
  that was held up, and the firmware cannot tell them apart. Earlier releases
  ended the pattern on the same gap without saying so: the play screen stayed
  and nothing moved.
- A machine without an OSSM HAT, or one started with `hat off`, never has a
  measured home and is not affected. Nor is the ALT board, which follows the
  command counter.

A gap of that length without a servo restart costs one homing run before the
next mode. It also puts back the measured position that the Force Limit in the
motor needs (`inMotor`), which until now stayed away until the user homed again.

**The amp threshold, stop dynamics and physical homing behavior require validation
on the actual fixture before merge.** Native tests establish parsing and math,
not safe physical contact. A detected HAT that loses its feedback closes the
interlock; the firmware never carries on from a position estimate instead.

Each homing request owns a generation ticket captured before task creation or
blocking preparation. Stop/disarm cancels that ticket and asserts disabled output
before flushing queued homing commands. Delayed work must still own its ticket
when enabling, submitting a move, publishing a reference or completing a pass.
The second pass inherits the same ticket. A completed home returns to the menu;
selecting an operating mode requires a new user action. This cancellation
contract covers homing. Normal-mode task creation captures the control revision;
stale startup/fault events cannot adopt a newer Home request's revision.

## Temperature, supply and alarms (drive guard)

The servo's temperature (0x12), supply (0x11) and alarm (0x0E) come with every
telemetry read. The drive guard (`drive-guard.md`) reads them and, during
play, slows the moves and lowers the Force Limit's setting in force when the
motor runs hot, caps each move's top speed at what the settled supply can
reach, softens braking when turn-round pumps near the over-voltage alarm,
ends play on a cool-down page when the motor is too hot, and ends it on the
error page with a plain message and recovery step when the servo stops on
an alarm. It writes nothing to the drive and works on every bus mode. The
wired remote's Menu > Motor Health (under Help) shows it all; RAD BLE has
`motor.health`; USB serial has `guard`. Its thresholds are not measured yet.

## Features that wait for a test with a person

Some features act on a body, and neither a test rig nor a free rod shows whether
they are safe there. Release images leave them out until a person has worked
through their test list at a machine. Staging and development images have them.

| Feature | What a release image does without it | Test list |
| --- | --- | --- |
| Stiffness | the servo keeps its own gains, also when another image has stored a setting | `stiffness.md` |
| Pressure Hold | no menu entry | `pressure-hold.md` |
| Teach by Hand | no menu entry | `teach-by-hand.md` |
| Find Depth | no menu entry | `auto-depth.md` |
| Warm Up Mode's lead limit | nothing is slowed down, and the lead is measured only for `lead stream` | `warm-up-lead-limit.md` |
| The motor-side force reading decides | where the motor can't hold the Force Limit itself, the supply current still decides; the gauge shows the motor-side reading | `force-reading.md` |

A feature that is left out looks as if it didn't exist: it is not in the menu, not
in the RAD BLE list of resources and not in the state report, and its Bluetooth
command gets the answer of an unknown word (`fail:<command>`). Nothing moves.
The read-only USB commands stay.

`lib/OSSMLogic/src/hat_features.h` has one switch per feature. To give a feature
to customers, turn its line in `release()` to `true`, and its row in
`test/test_hat_features`. An image whose track is neither `staging` nor
`development` counts as a release. The OSSM ALT's only image does too: it is the
one its owners run.

## Constant-pressure hold and grind

Menu › Pressure Hold (`pressure-hold.md`): the carriage approaches at a low
output cap, stops at contact (the hold detection's lag, or the force
reading), and presses a few millimetres past it at the cap the speed knob
sets, steady, pulsing or as a slow wave. The pressure is register 0x18,
written through the Force Limit's cap writer (RAM only, units digit 0, never
above the servo's own); the drive's 3 s stall halving is kept off by writing
the same cap again before then. Every way out retracts or drops the cap to
the least first. Only where this board owns the bus in STEP/DIR. USB serial
has `pressure`; RAD BLE has `motion.pressureHold`; Bluetooth
`go:pressureHold` enters it. Its constants are not measured yet.

## Teach by hand

Menu › Teach by Hand (`teach-by-hand.md`): record a stroke by moving the rod,
save it as a drawn pattern and play it from Streaming. The cap goes to its
least (confirmed) and then, through the drive tuning layer (RAM only, put
back on every exit and after a restart), its gains go to the Stiffness
table's softest; Free also disables the motor on ENA, re-enables it at the
least cap and homes before the next play.
While recording the STEP target follows the measured carriage, so nothing
snaps back when the output returns. Only where this board owns the bus in
STEP/DIR. USB serial has `teach`; RAD BLE has `motion.teach`; Bluetooth
`go:teach` enters it. Its constants are not measured yet.

## Find Depth (auto-depth by touch)

Menu › Find Depth (`auto-depth.md`): a press moves the carriage out at
15 mm/s with Warm Up Mode's cap at that speed (through the Force Limit's
pressure-cap writer, confirmed before it moves), stops on the constant-pressure
hold's contact detector, reads the settled following error with a full read
(`requestOssmHatDriveConfigRead`) for the contact point, and retracts at once.
Depth (contact less a margin) is kept for the next Stroke Engine and Streaming
sessions on the same rail. Only where this board owns the bus in STEP/DIR.
USB serial has `finddepth`; RAD BLE has `motion.findDepth`. Its constants are
not measured yet.

## Inspecting the running ESP32

The existing USB input reader accepts the read-only `hat` command on every track.
Its `RAD_HAT` JSON record reports detection, freshness, passive mode, baud, sample
age, position source and fresh measurements. It does not reset or move the motor.

### Shaft feedback timing

When the servo's latest reading is more than 100 ms old, the firmware opens a
stall record. The 100 ms is a reporting threshold only. The interlock's own
limits do not change. All times use the controller's `millis()` clock.

The record lists how long ago each stage of the feedback path last happened:

1. the HAT reader task ran (`loop`)
2. it took bytes from the UART driver (`uart`)
3. it decoded the other master's request or sent its own (`request`)
4. it accepted a CRC-valid reply (`frame`)
5. it published the sample to the other tasks (`publish`)

It also records the longest reader-loop gap during the stall and the reader's
last reported position in its loop. From the monitor task on the other core it
samples what the reader's core is running: the reader, the idle task, or another
task, which is named. It also records the most bytes the reader drained in one
pass. The most upstream stage that stopped is reported as the `finding`:

- `reader-preempted`, `reader-blocked` or `reader-busy`: the reader stopped,
  while its core ran another task, sat idle, or kept running the reader.
- `no-uart-bytes`: the reader ran but the UART driver delivered nothing.
- `no-requests` or `no-replies`: bytes arrived, but no request decoded, or no
  reply was accepted.
- `not-published`: replies were accepted, but the published sample did not change.
- `guard-only`: every reader stage was fresh, and only the monitor saw an old sample.

The firmware writes one `RAD_FEEDBACK {json}` line on USB serial for each stall
when it ends, at most one a second. When the monitor latches a fault (a refusal),
it writes the stall that was open at that moment, then again when that stall
ends. Only the first refusal of a boot is kept. The read-only `feedback` command
prints the latest stall and the refusal. Each line also gives the longest gap since
boot for every stage, with the time it ended (`longest`). The `last` object gives
the last time homing finished, MQTT started and connected, a sign-in with the dashboard started,
and a BLE central connected. The pull-request harness drops these lines from its
redacted log, so read them from a raw serial capture.

### Over Bluetooth

RAD BLE has these read-only items about the motor:

| Item | What it reports |
| --- | --- |
| `motor.hat` | `installed`, `busMode`, `mode`, freshness, baud rate, sample rate, `positionSource`, and the last fresh readings |
| `motor.guard` | `ready` (pulses are allowed now), `latched`, `fault` (the number in the G code), `outputDisabled` (ENA HIGH), `activeMaster` (this board polls the servo) |
| `motor.guardControl` | `reason` in words, and registers 0 and 1 as last read (`modbusEnable`, `serialOutputSetting`) |
| `motor.driveSafety` | `stopMethod`: `external-guard` on a bus with another master, otherwise `gpio-ena` |
| `motor.drive` | `backend` (always `step-dir`), `moving`, `commandTarget` in steps |
| `motor.currentAmps`, `motor.voltageVolts` | The servo's supply current and voltage; `unavailable` without a fresh reading |

None of them moves, arms or resets anything. The reviewed reset is
`target.guardReset`, in bench builds only ([What the user sees](#what-the-user-sees)).

The Analog surface also includes explicitly named amp/volt fields, and Motion
reports `positionSource`. Existing `analog.motorCurrent` and
`analog.motorCurrentFiltered` retain their ADC units. Detailed HAT diagnostics
omit stale measurements. The MQTT state schema is unchanged and uses the position
helper for its existing numeric position field.

## Verification

Run native suites `test_step_dir_interlock`, `test_motor_authority`,
`test_motor_safety_text`, `test_ossm_hat`, `test_hat_discovery`,
`test_motor_feedback`, `test_homing_logic`, `test_homing_session`,
`test_homing_rail`, `test_home_reference`, `test_drive_cap`, `test_force_limit`,
`test_feedback_timing` and `test_state_json`. They cover the interlock in every
state, who may use the motor, independent fixed protocol vectors, leading zeroes,
CRC errors, incomplete and mismatched replies, other masters, noise recovery,
freshness/continuity, encoder rollover, polarity, frame conversion and contact.
Build both staging and production hardware variants through the normal PR
workflow. Required Test Rig evidence must identify the exact enrolled
board, show the PC guard remaining healthy, and compare the ESP32's `hat`/BLE readings
with independently observed position/current/voltage/alarm while recording the motor and
remote. Record absence/disconnect behavior separately; do not claim a passing
motion demonstration if any safety preflight is unavailable.

A failed or incomplete home is not a normal-operation demonstration. Keep a fault
latched and halt further motion when contact or stop behavior needs review.

## Force Limit and Warm Up Mode

A machine whose HAT answers can limit how hard it pushes. The setting is a
percentage, `settings.force`:

- **0 %** allows what a stroke needs with nothing on the carriage, at the
  speed the pattern is running, and no more. A free stroke completes at every
  speed; anything in its way is pushed with the least the motor can run on.
- **100 %** is off: the motor's full output.
- **In between** the allowance grows exponentially with the setting
  (`force_limit::shareOfPercent`): the setting is the share of the range
  between those two ends given below. The low end, where a warm-up is set,
  moves in small steps; the strong end is still reachable.

| Setting | 0 | 10 | 20 | 30 | 40 | 50 | 60 | 70 | 80 | 90 | 100 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Share of the range | 0 % | 1.8 % | 4.3 % | 7.6 % | 12 % | 18 % | 26 % | 38 % | 52 % | 73 % | 100 % |

A board without a HAT, or with `hat off`, ignores the setting and does not
offer Warm Up Mode. Warm Up Mode is Stroke Engine started with the setting at
30 % and the encoder on it.

Until 2026-12-10 the setting was squared and mapped onto a fixed range that
did not know the speed. A fast stroke needs output and draws power with
nothing in its way, so a low setting could not complete a stroke at speed
(the tables under "What a free stroke needs" show where), and the squared
curve started from a floor that was already firm, so the step from 0 to 10
was felt as a jump.

What the HAT's current reading is matters. Measured on the Test Rig (57AIM30,
23 V, 2026-12-02) it is the drive's supply current, so it follows electrical
power, not force:

| Condition | Reading |
| --- | --- |
| At rest | 0.004 A |
| Bare carriage accelerating at 12 m/s2 near zero speed | 0.004 to 0.02 A |
| Bare carriage at 550 mm/s | 0.13 A |
| Bare carriage at 850 mm/s | 0.5 A |
| Stalled against a hard stop | 2.8 A within 0.2 s |

A push shows up as mechanical power (push x speed) plus winding heat, which
grows with the square of the push. The push itself has not been measured with
a force gauge; the percentage is not newtons.

Since the force-reading change (`force-reading.md`) the gauge, the play
screen's trace and the retract-early ceiling no longer use the supply current
directly. They use an estimate of the push itself, blended from the winding
current (duty 0x13 x supply 0x11 less back-EMF from speed 0x10, over the
winding resistance) and, at low speed, the drive's following error
(0x0C/0x0D) scaled by the loop gains Stiffness applied. The estimate is put
back on this supply-current scale as the current a carriage held still at
that push would draw, so the ceilings and the tables below keep their
meaning. Its constants are not measured yet; development builds can switch
back to the supply current with `force supply` for comparison.

### What a free stroke needs

The no-load baseline, Test Rig Thailand (57AIM30, 19.2 V supply, nothing on
the carriage, 2026-12-10): Stroke Engine's Simple Stroke over 98 mm at every
speed setting from 1 to 100 %, Force Limit off, the highest supply power of
each stroke averaged over the 7 to 17 strokes run at that speed.

| Speed setting | Rod speed reached | Peak supply power per stroke | Peak supply current |
| --- | --- | --- | --- |
| 10 % | 103 mm/s | 0.1 W | 0.00 A |
| 20 % | 201 mm/s | 0.5 W | 0.02 A |
| 30 % | 300 mm/s | 1.3 W | 0.07 A |
| 40 % | 398 mm/s | 2.5 W | 0.13 A |
| 50 % | 498 mm/s | 4.0 W | 0.22 A |
| 60 % | 594 mm/s | 5.7 W | 0.31 A |
| 70 % | 691 mm/s | 7.6 W | 0.42 A |
| 80 % | 768 mm/s | 10.1 W | 0.64 A |
| 90 % | 812 mm/s | 12.4 W | 0.69 A |
| 100 % | 814 mm/s | 13.4 W | 0.81 A |

About 16 W x (m/s)^2. The motor runs out of supply voltage at 814 mm/s, which
an 85 % setting reaches, and the supply is pumped from 19 V to 24 to 26 V at
each turn-round from 80 % up. Shorter strokes at the same speed setting
accelerate harder and draw more at a given rod speed.

`force_limit::freeTravelWatts` holds the highest power seen at each rod speed
over strokes of 24, 65, 98 and 130 mm, with a fifth added. Every reading is judged
after that much is taken off (`force_limit::aboveFreeTravel`, at the highest
rod speed of the last 200 ms because the reading trails the motor): the force
gauge, the play screen's load trace and the ceiling of "By the current
reading" below all work on what is left, which is the load. A free stroke at
any speed reads zero.

`services/forceLimit` takes a reading every 5 ms (a timer callback; no task of
its own) and enforces the ceiling in one of two ways. At rest, with no mode
playing, no limit set and the servo's own cap in place, it takes one every 50 ms.

### In the motor: the servo's output cap

Used when this board is the only master on the bus and the drive is in
STEP/DIR control (`OssmHatBusMode::StepDir`). The reader task, which already
owns the UART, writes the drive's maximum-output register (0x18, FC06) in the
gaps between its telemetry reads. The value lives in the drive's RAM: the
firmware never writes register 0x14 (save), so a motor power cycle brings the
drive's own value back. The logic is in `lib/OSSMLogic/src/drive_cap_logic.h`
and has no hardware in it (`test/test_drive_cap`).

Register 0x18 is in tenths of a percent of the drive's output, and its units
digit is the stall-alarm time in seconds. The firmware writes whole percents
with a units digit of 0, never below 5 % and never above the drive's own
value. Measured on Test Rig Thailand (57AIM30, 19.2 V, 2026-12-07, with a PC
as the master): a carriage held against a wall draws about
`(0.0468 x (cap % - 6.3))^2` A of supply current. `drive_cap::Model` holds
those numbers. The cap scales with the supply's own voltage
(`drive_cap::SupplyAverage`: the level between turn-rounds, which falls to a
lower reading within a quarter of a second and rises to a higher one over
eight, and moves the cap only in steps of 4 %). A fast pattern pumps a 19 V
supply to 24 to 26 V at each turn-round; a two-second average of that sat at
20.3 to 21.4 V under an 80 to 90 % pattern and took one to two percent off
the cap exactly where a fast stroke has least to spare.

Two caps:

- **Pressing.** `floor + (the drive's own value - floor) x share`, where the
  share is the setting's (the table at the top of this section) and the floor
  is what a free stroke of the pattern needs (`drive_cap::runningPercent`,
  below). Warm Up Mode's 30 % is the floor plus three percent: 18 % for most
  patterns. It is in force while the carriage
  extends or stands, and on the way back of a fast pattern, so a stroke meets
  an obstacle with the limit already set. Whole percents only: the register's
  units digit is the stall-alarm time.
- **Retracting.** The drive's own value, once the command is on its way back
  and has passed the carriage by 0.25 mm, so the drive is pulling back and no
  longer closing up on what held it. A pattern faster than 150 mm/s keeps the
  pressing cap on the way back too, because the cap cannot be switched twice
  per stroke at that pace, unless the carriage is held in: the command is
  well behind it and it stands still on two readings in a row. At the floor a
  free retraction is not slowed (the tables below), so what a fast pattern
  gives up is only the extra pull against something that resists the way
  back without stopping it.

#### The floor: the least cap that runs a free stroke

The cap acts in two ways, and which one depends on the speed (Test Rig
Thailand, 19.2 V, nothing on the carriage, 2026-12-10, a bench build that
writes any cap on request):

- **Up to about 75 mm/s the cap clamps the drive's output outright.** The
  output reading (register 0x13) stops 0.2 % under the cap and the carriage
  cannot go faster than that output drives it: 30 mm/s at 6 %, 37 mm/s at
  8 %, 52 mm/s at 10 %, 70 mm/s at 12 %. A pattern that
  asks for more crawls at that speed with its strokes cut short, and the
  carriage is taken for held a few times a minute.
- **Above that speed the drive adds its own allowance for the motor's
  speed,** and the cap bounds only what is left for pushing. The output
  reading then goes far past the cap (62 % at 490 mm/s, 98 % at 800 mm/s
  under a 17 % cap). A cap high enough to get the carriage through the first
  75 mm/s runs any speed.
- **In between is a band where the carriage falls behind and then races.**
  One to three percent above the clamp the carriage gets through, late, and
  catches up at whatever the supply allows: 335 mm/s under a 200 mm/s pattern
  at a 13 % cap, 783 mm/s under a 578 mm/s pattern at 14 %, at two to four
  times the power of a clean stroke. The band's top rises with how hard the
  pattern accelerates.

The lowest cap that ran every stroke with the speed and the power of the
same stroke uncapped (Simple Stroke, whose ramps accelerate at
2 x speed^2 / stroke; "-" was not run, ">22" raced at every cap tried):

| Speed setting | 24 mm strokes | 32 mm | 65 mm | 130 mm |
| --- | --- | --- | --- | --- |
| 1 % (10 mm/s) | 7 % | - | - | - |
| 2 % | 8 % | - | - | - |
| 3 % | 10 % | - | - | - |
| 4 and 5 % | 11 % | - | - | - |
| 6 % | 12 % | - | - | - |
| 8 to 20 % | 14 % | 14 % | 14 % | - |
| 30 % | - | 15 % | 14 % | 14 % |
| 40 % | - | 16 % | 14 % | - |
| 50 % | - | 18 % | 15 % | 14 % |
| 60 % | - | 20 % | 16 % | 14 % |
| 70 % | - | - | 16 % | 15 % |
| 80 % | - | 22 to 25 % | 16 % | 15 % |
| 90 % | - | - | 14 % | 14 % |
| 100 % | - | >22 % | 15 % | 15 % |

`drive_cap::runningPercent` turns that into the floor, with one percent
added for a machine that runs a little stiffer than that one. It has three
parts:

- **Slow patterns:** 8 % at rest rising to 15 % at 70 mm/s, by the pattern's
  top speed. This is the clamp.
- **Ramps:** above 15 %, 13.5 % + 0.38 % per m/s2 of the move's acceleration
  (16 % at 6.5 m/s2, 19 % at 14.5 m/s2).
- **But no more than a ramp of that length needs:** 17 % for a ramp of 36 ms
  or longer, 19 % for 32 ms, 21 % for 27 ms, 26 % for 20 ms, 27 % for 16 ms
  (at 20 ms, 22 % ran clean in one run; in the next, 23 and 24 % overshot the
  speed by an eighth and 25 % by a fortieth).
  A ramp is top speed divided by acceleration. Where the motor runs out of
  supply voltage before the ramp is over, the supply sets the pace and not
  the cap, which is why 65 mm strokes run on 16 % at any speed above 55 %.

So a setting of 0 % is a cap of 15 % for most patterns, 16 to 17 % for long
strokes at high speed, and up to 27 % for short strokes at high speed. The
speed and acceleration come from the move's own plan, at the moment the
move starts, so the cap is up before the carriage needs it. The floor
follows the pattern up at once and down only after it has needed less for
four seconds, and it does not move while the carriage is held
(`drive_cap::FloorLevel`): a cap is never raised against an obstacle,
whatever the speed knob does. RAD BLE reports it as `floorPercent` in
`motion.forceLimit`.

Until 2026-12-10 the cap came from the setting alone (10 % at a setting of
0, 11 % at 10, 14 % at 20, 17 % at 30). Every setting under about 20 % was
in the clamp or the band for any pattern faster than 75 mm/s, and Warm Up
Mode's 17 % was scaled down by up to two percent by the pumped supply
reading at high speed, into the band for 65 mm strokes from 55 % speed up
and for any shorter stroke sooner. That is the erratic running at high
speed.

A carriage counts as held when the command is more than 1.5 mm + 30 ms of
travel ahead of the encoder and the encoder is moving at less than a quarter
of the commanded speed, on two readings in a row. Being held no longer
changes the cap; it changes what the pattern does next.

What the user sees:

- **A held carriage turns round with the pattern, and comes back slower**
  (Stroke Engine and Warm Up Mode; `lib/OSSMLogic/src/held_stroke_logic.h`,
  "A held stroke" below). When the command gets 3 mm ahead of a held carriage
  the mode stops feeding steps. The servo keeps pushing at the pressing cap
  for as long as the stroke would still have travelled out, and follows if
  what holds the carriage gives way. When that stroke would have turned
  round, the carriage turns round too and is brought back from rest, slower
  than the pattern, so that it is back where and when the pattern's own
  retraction would have been. Nothing is retracted early.
- **Simple Penetration still waits.** There the mode stops feeding steps and
  waits for as long as the rest of that stroke and its return would have
  taken (`drive_cap::holdMilliseconds`, at most 10 s), then carries on with
  the retraction at its own speed.
- **The speed is the user's.** The cap never changes the speed setting.
- **A drawn or saved pattern waits at the obstacle and joins in again.** Its
  clock runs on, so the drawing keeps its timing; the command waits where the
  carriage is held and comes back with the drawing. No stop, no error, and the
  speed setting stays ("A held drawing" below).
- **The cap is never raised on a held carriage.** Switching the limit off,
  losing the readings or leaving the mode while the carriage is held leaves
  the cap where it is until the carriage is free.
- **Outside play the servo has its own cap.** Entering the menu or the error
  page asks for the drive's own value (`forceLimit::rest()`), and homing waits
  for it (`forceLimit::releaseDriveCap`) because finding the stops takes the
  whole output. The drive's own value is recorded once in NVS (`ossmHat` /
  `outputCap`) before the first cap is written, so a cap that outlives a
  restart of this board (reset button, USB connection, crash) is recognised
  and put back before homing.

#### A held stroke

Until 2026-12-12 Stroke Engine waited too: steps stopped 3 mm and more ahead
of the carriage, the mode waited until the pattern's own path had come back
to that point, and then ran the retraction at the pattern's speed. The
command first had to come back through the millimetres it was ahead, so it
was at speed when it reached the carriage, and the carriage was picked up
from standstill at that speed: a jerk. The wait also ended later than the
pattern's own stroke, so the rhythm slipped.

The rules now (AJ, 2026-12-12), for a pattern stroke on its way out:

1. It runs at the speed that is set until the carriage meets something.
2. While the stroke the pattern asked for would still be travelling out, the
   carriage goes on pressing at the cap. If what holds it gives way, the
   command goes on ahead of it by 2.5 mm (`followTarget`), at the stroke's
   own speed and never past the stroke's own end.
3. When that stroke would have turned round, the carriage turns round too,
   wherever it is. Just before the turn the command is taken back to 0.25 mm
   ahead of the carriage (`unwind`), never faster or harder than the stroke
   itself ran, because the cap is sized by how fast the pattern is. For a
   carriage that is still creeping out the move is aimed once at where the
   two will meet, and starts that much later, so the carriage goes on until
   the turn. While it runs the move is only ever made longer (a carriage
   that stopped or was pushed back, `unwindRetarget`): a move that is made
   shorter has to stop inside its own braking distance, and the command then
   runs past the carriage and comes back.
4. The way back is shorter than the pattern's, so it is run slower: the
   pattern's own retraction with its speed scaled by (distance left / the
   pattern's distance) and its acceleration by the same (`retraction`). It
   starts from rest at the carriage and ends where and when the pattern's
   would have. A retraction that starts late (a long lead to take out, or a
   contact in the last tenth of a second of a fast stroke) is run in the time
   that is left, but never above the pattern's own speed and acceleration:
   it then arrives late rather than fast.

A carriage that something slows without stopping it is not held
(`PressDetector` wants it stalled), and the retraction would meet it the same
way. It gets the same turn-round (`held_stroke::Slowed`): the lead is taken
out in time for the turn when, on two readings in a row, the carriage is more
than 3 mm + 30 ms of travel behind the command, is moving at under half the
stroke's top speed, and is not picking up speed (under 1,000 mm/s2). The
last condition is what tells it from a free carriage that cannot keep up
with a short fast stroke: that one is far behind and slow as well, but the
servo is at its cap with nothing against it, so it is gaining speed hard.
A stroke that reaches its end with the carriage still held or slowed short
of it gets the same treatment at the end.

Only a yield at the motor's cap is treated this way. Where the limit works
by the current reading (OSSM ALT, a shared bus, no carriage position) the
stroke still ends early and the pattern's retraction follows at once, as
before. Simple Penetration is unchanged. A drawn or saved pattern has rules of
its own that come to the same ("A held drawing" below).

Measured on Test Rig Thailand, 2026-12-12 (19.2 V, bare carriage, Warm Up
Mode, 81 mm strokes, a Radar-style Bluetooth session owning the speed). The
rig has no load, so the obstacle was simulated by a bench-only build: once
the carriage passed 60 mm on its way out, the servo's cap was forced to 5 %
(the carriage coasts 7 mm and stops: a rigid obstacle) or 9 % (it creeps on
at 30 to 40 mm/s: one that gives way), until the command came back behind
the carriage. Accelerations are from the encoder, smoothed over 70 ms.

| Speed | Obstacle | Hardest pull on the way back, before | After | Top speed back, before | After | Stroke period, before | After |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 10 % (100 mm/s) | none | 320 to 410 mm/s2 | same | 102 to 104 mm/s | same | 2.44 s | same |
| 10 % | rigid | 970 to 1,030 | 340 to 430 | 102 to 103 | 67 to 76 | 2.60 to 2.62 s | 2.44 to 2.45 s |
| 10 % | gives way | 1,100 to 1,240 | 320 to 520 | 103 to 107 | 87 to 90 | 2.43 to 2.44 s | 2.44 to 2.46 s |
| 20 % (200 mm/s) | none | 1,060 to 1,320 | same | 203 to 218 | same | 1.22 to 1.23 s | same |
| 20 % | rigid | 2,010 to 2,180 | 1,060 to 1,360 | 196 to 203 | 185 to 207 | 1.26 to 1.28 s | 1.28 to 1.32 s |
| 20 % | gives way | 2,150 to 2,430 | 990 to 1,120 | 202 to 211 | 198 to 218 | 1.22 to 1.27 s | 1.27 to 1.30 s |

So the carriage leaves an obstacle with the acceleration of a free stroke,
where it was pulled off it two to three times as hard. At 20 % the contact
came 0.1 s before the turn, with the command 14 to 19 mm ahead: that lead
cannot be taken out at the stroke's own acceleration in the time that is
left, so the retraction started late, kept the pattern's own speed, and
each stroke took 0.04 to 0.10 s longer. A first version aimed the lead-out
at where a creeping carriage was, again and again as it moved: at 10 % the
carriage was stopped 0.2 s before the turn and stood still, and a later
version that started the same move later ran the command past the carriage
and back (0.13 s longer strokes, 480 to 600 mm/s2).

What that run does not show. A simulated obstacle does not push back: a pad
or a body that has been compressed returns some of the travel when the
command comes back, and that was not on the rig. The other six patterns ran
against the same obstacle at 15 % without a stuck state, and were not
examined stroke by stroke. Free strokes at 40 to 100 % speed (81 mm) and at
60 and 100 % (33 mm) were never taken for held or slowed; a first version of
the slowed test without the "not picking up speed" condition took every
33 mm stroke at 60 % and above for slowed.

Two things the work turned up. A remote that owns the speed has the running
stroke applied again about ten times a second (`setSpeed(..., true)` while
`wasLastSpeedCommandFromBLE()`), with the same values: anything that keeps
time for a stroke must not start again on each of them, and a retraction
that was scaled must be scaled again there. And the carriage's position
against the step counter of now overstates the lead of a moving carriage by
about 55 ms of travel (the reading's age); the lead at the reading's own
time is in `held_stroke::Carriage::lagSteps`.

#### A held drawing

A drawn or saved pattern is played from a clock, 2 ms at a time
([drawn-patterns.md](drawn-patterns.md)). While the carriage was held it used
to run on, and once the command was 30 mm ahead it braked and playback ended
with the reason `force_limit`. Now it holds at the obstacle at the cap, joins
the drawing again when that comes back, and keeps the drawing's timing
(`lib/OSSMLogic/src/drawn_hold_logic.h`). Nothing stops, there is no error,
and the speed setting is never lowered:

1. **The clock never waits.** What changes while something holds the carriage
   is where the command is, never when. Pause points keep their time.
2. **Hold.** When the command is 3 mm ahead of a held carriage it stops within
   40 ms, comes back to 2.5 mm ahead of the carriage and waits there. The
   carriage goes on pressing at the cap for as long as the drawing is on its
   way out. If what holds it gives way, the command goes on with the same lead,
   never past the drawing. If the obstacle is gone all of a sudden, those
   2.5 mm are all that the carriage makes up at once.
3. **Before the turn.** Just before the drawing turns round the command is
   taken back to 0.25 mm ahead of the carriage, as for a held stroke.
4. **Rejoin.** The way back is the drawing's own, scaled to the distance the
   carriage has to go. It starts when the drawing turns, and ends when and
   where the drawing next stands still below the carriage. From there on every
   2 ms row is the one a play without an obstacle has. A dip of the drawing
   that stays further out than the carriage does not move it.
5. **Free again before the turn.** The command sets out after the drawing from
   where it waits, never faster than the drawing's own fastest way out. So
   after an obstacle the carriage does not come faster than it was drawn. It
   turns round with the drawing from wherever it is then, and that one stroke
   can stay a little shorter. The same goes for a limit that is switched off
   while the carriage waits.
6. **Stop and Speed zero** end that way out as quickly as a hold begins, within
   40 ms. The drawing's clock runs out more slowly, over about a quarter of a
   second at 20 % speed. If the drawing turns round in that time, the carriage
   goes back with it for the rest, away from the obstacle.

Effects (vibration) fade out while the command waits and come back with the
drawing. The way to the drawing's first point has no timing to keep: it waits
while the carriage is held there and then goes on.

How far the command runs past a held carriage before it stops depends on the
speed: about 6 mm at 36 mm/s, 15 mm at 110 mm/s, 39 mm at 290 mm/s and 62 mm at
580 mm/s (calculated for a wall in the middle of a 120 mm window). The servo
never pushes harder for it, because the cap is what limits the push, and about
0.2 s after the hold began the command is back at 2.5 mm. Up to about 60 %
speed all of the lead is taken out before the turn. At 80 and 100 % the hold is
noticed too late for that: the command is still 15 and 41 mm ahead when the
drawing turns, so the carriage leaves the obstacle later and is pulled off it
harder than by a slower drawing.

Without a cap in the motor (OSSM ALT, a shared bus, no carriage position) the
command goes back to where the ceiling was passed and waits there for the rest
of that way out. It comes back a little faster than it drew, up to 1.3 times
the drawing's top speed for a few hundredths of a second, so that it does not
press longer than it has to. Only the way to the first point still ends
playback with `force_limit` there, because without the carriage's position
nothing says when the way is free.

For the same reason a fast drawing presses longer on such an OSSM: at 40 %
speed the command waits 5 to 16 mm past the obstacle, at 20 % less than 6 mm,
and it stays there until the drawing turns (calculated for a smooth drawing
over 87 mm). A lower speed shortens that. So does an OSSM HAT, which puts the
limit into the motor itself.

Checked on a computer at all speeds, with the real planner and hold detection
and a simulated carriage (`test_drawn_hold`, `test_drawn_controller`), and on
the Test Rig up to 20 % speed (2026-12-23, 23.3 V). There the wall was a
pretended one: a bench build told the firmware that the carriage was held at a
line in the middle of the rail, while the real carriage went on with the
command. So the runs show how the command and the carriage move and that the
beat is kept. They do not show a push: the carriage never pressed against
anything. A smooth drawing over 87 mm, held as on an OSSM without a cap in the
motor:

| Speed | Top speed of the drawing | Held for | Waits past the wall | Farthest past the wall | Beat off by at most |
| --- | --- | --- | --- | --- | --- |
| 5 % | 40 mm/s | 1.5 s | 0.8 mm | 3.8 mm | 0.3 ms |
| 10 % | 81 mm/s | 0.7 s | 2.6 mm | 7.9 mm | 1.2 ms |
| 20 % | 162 mm/s | 0.3 s | 4.2 mm | 15.2 mm | 2.1 ms |

With the cap in the motor (the same day, before rule 5 got its present form) the
command waited 2.5 mm past the wall at 5 and 10 % and 1.2 mm at 20 %. When the
wall went away or the limit was switched off, the carriage went on out, never
faster than the drawing's own top speed. A Stop or Speed zero at that moment
ended the way out after another 5 to 11 mm.

Limits of this method. The cap bounds what the motor adds; a fast carriage
also brings its own momentum to a contact. The floor is sized for a bare
carriage: something heavy or stiff on the rod needs more than a setting of
0 % gives at speed, and the carriage then falls behind and races as it did
at every low setting before, until the setting is raised. In Stroke Engine,
where a held stroke turns round with the pattern, the strokes get shorter
instead. A fast pattern holds a contact harder than a slow one at the same
setting, because its floor is higher. Each cap write takes the bus for one
telemetry slot. A cap write that the drive does not confirm three times in a row
switches this method off until the next restart, and the method below takes
over. `motion.forceLimit` (RAD BLE) reports `inMotor`, `capPercent`,
`ownCapPercent`, `pressing`, `lagMm`, `holds`, `capWrites` and `capFailures`.

Hardware status on 2026-12-08: the register behaviour and the two formulas
were measured with a PC as the bus master. The HAT writing the cap itself was
then run on a 19 V machine with a production build. Every cap write was
confirmed by its echo and the HAT stayed the bus's master. Against a rigid
stop in Stroke Engine at 3 % to 6 % speed the supply current held at 0.22 A
with a 30 % limit (ceiling 0.28 A) and at 0.57 A with a 50 % limit, with no
reading above the ceiling, and every stroke retracted fully. A restart with
the cap still lowered put the drive's own value back before homing.

More runs on the same machine, 2026-12-08, with a 30 % limit set. In free
travel Stroke Engine ran every speed up to 100 % and live jumps between 15 %
and 100 % with no hold and no alarm (811 mm/s at the rod, where a 19 V supply
runs out; 0.83 A at the supply), and all seven patterns ran at 35 %. Simple
Penetration ran to 100 % too, after one correction: at 100 % the motor
trails the pattern by 60 mm and is slow for a reading or two at each
turn-round, and that was taken for a hold ten times in seven seconds. A
carriage that is gaining speed towards the command is now not held
(`PressTuning::catchingUpMmS2`).

#### Contact at speed

A fast stroke meets an obstacle with the Force Limit already in force. The
first table is from 2026-12-08, when the cap was the same at every speed (14
and 17 %). Since 2026-12-10 a pattern's cap starts at the floor above; the
contacts on that floor follow it. Test Rig Thailand, 2026-12-08, 19 V, 30 % limit as it was then (17 %
cap, ceiling 0.28 A), Stroke Engine with 80 mm strokes into a
cushioned pad on a wall, the pad's face about 26 mm before the end of the stroke:

| Speed | Arrives at | Cap in force on arrival | Into the pad | Peak supply current | Free travel draws |
| --- | --- | --- | --- | --- | --- |
| 10 % | 102 mm/s | 17 % | 0 mm | 0.24 A, held 0.7 to 1 s | 0.00 A |
| 20 % | 200 mm/s | 17 % | 0 mm | 0.23 A, held 0.3 s | 0.03 A |
| 40 % | 399 mm/s | 17 % | 0 to 1 mm | 0.24 to 0.32 A | 0.16 A |
| 60 % | 584 mm/s | 17 % | 2 mm | 0.34 to 0.45 A | 0.36 A |
| 80 % | 736 mm/s | 17 % | 3 mm | 0.41 to 0.89 A | 0.58 A |
| 100 % | 810 mm/s | 17 % | 4 to 5 mm | 0.84 to 0.91 A | 0.85 A |

From 60 % up the peak is what free travel draws at that speed, so the
contact itself adds little. The cap was written 41 times in the 48 s take,
never between 20 % and 100 % speed, every write was confirmed, and all 27
once-a-second reads of the register matched it. No alarm, and the machine
homed afterwards. In free travel over 56 mm the same firmware ran every
speed with no hold (101, 199, 389, 548, 681 and 765 mm/s at the rod), with 8
cap writes in 33 s.

The servo's output reading (register 0x13) goes to 98 % at speed with the cap
at 17 %, so the register does not limit what that reading shows.

Until 2026-12-08 the cap rose with the pattern's speed and acceleration
(`4.3 + 0.112 x mm/s + 0.0027 x mm/s2` percent, plus headroom), on a
measurement at a 12 % cap where the rod topped out near 75 mm/s. It was at
the servo's own 56 % from 40 % speed, so a fast stroke met an obstacle with
the servo's own output and the limit came into force only after two readings
showed the carriage held. Against the same pad that gave 0.35 to 0.46 A at
10 % speed, 1.35 to 1.66 A at 20 %, 3.3 to 3.9 A at 40 %, 2.6 to 3.8 A at
60 %, and 4.0 A on the first slow stroke after a fast section; against a
rigid stop, up to 4.6 A. Two things came with the flat cap. The cap value
had followed the supply voltage reading by reading (13 to 17 %, 196 writes in
48 s, 7 unconfirmed, readings down to 31 a second); it now follows the
settled voltage. And a fast pattern runs half a stroke ahead of the carriage
under a flat cap, so its command is already coming back while the carriage
is still on its way out; that was taken for a retraction held in and raised
the cap to the servo's own value just before two of 25 contacts at 720 to
810 mm/s (3.3 A). A carriage that is moving is no longer held in.

Contact on the floor of 2026-12-10 (Test Rig Thailand, 2026-12-10, 19.1 V,
the same pad on the wall, the machine not anchored). Warm Up Mode, Stroke
Engine with 54 mm strokes, the pad's face about 12 mm before the end of the
stroke:

| Speed | Arrives at | Cap in force on arrival | Peak supply current | Free travel draws |
| --- | --- | --- | --- | --- |
| 10 % | 102 mm/s | 18 % | 0.24 A, held 0.6 s | 0.00 A |
| 20 % | 200 mm/s | 18 % | 0.23 to 0.24 A, held 0.3 s | 0.00 A |
| 40 % | 393 mm/s | 19 % | 0.30 to 0.37 A | 0.13 A |
| 60 % | 555 mm/s | 20 % | 0.34 to 0.52 A | 0.37 A |
| 80 % | 675 mm/s | 21 % | 0.53 to 0.85 A | 0.58 A |
| 100 % | 760 to 813 mm/s | 25 % | 0.69 to 0.95 A | 0.95 A |

These are the currents of the flat 17 % cap above: the higher floor at
speed is spent on moving the carriage, not on the push. The setting grades
the push, most clearly where the carriage is held (same strokes, Stroke
Engine):

| Setting | Cap at 10 / 40 / 100 % speed | Held at 10 % speed | Peak at 40 % | Peak at 100 % |
| --- | --- | --- | --- | --- |
| 0 % | 15 / 16 / 22 % | 0.13 A | 0.18 to 0.35 A | 0.53 to 0.90 A |
| 10 % | 16 / 17 / 23 % | 0.16 A | 0.23 to 0.30 A | 0.56 to 0.88 A |
| 30 % (Warm Up Mode) | 18 / 19 / 25 % | 0.24 A | 0.30 to 0.37 A | 0.69 to 0.95 A |
| 50 % | 23 / 23 / 28 % | 0.50 A | 0.49 to 0.54 A | 0.61 to 1.19 A |

Short strokes, where the floor is highest (Warm Up Mode, 32 mm strokes): at
60 % speed the cap was 24 to 25 % and the pad was met at 430 to 490 mm/s with
0.47 to 0.68 A; at 80 % and 100 % the cap was 28 %, the carriage arrived at
425 to 627 mm/s, and the peaks were 0.50 to 0.86 A, where free travel in the
same take drew up to 1.16 A. Simple Penetration at a 30 % setting, strokes
over the whole travel with the pad 18 mm before their end: 0.24 A at 10 %
speed (102 mm/s, 18 %, held), 0.63 A at 40 % (399 mm/s, 22 %) and 1.06 A at
80 % (838 mm/s, 29 %; free travel drew 1.07 to 1.13 A), where the rod went
13 mm past the pad's face. In all of it there was no alarm and no stroke was
ended early; a hold was recognised at 10 and 20 % speed and the contact was
too short for one above that. The cap was written 135 times and 6 of the
writes were not confirmed. What the cap cannot take away is the momentum of
a fast carriage: between the homing runs before and after these takes the
rear stop had moved 6.5 mm on the motor's encoder, so the belt skipped about
three teeth at some point in the fast contacts (most likely Simple
Penetration at 838 mm/s), and the machine had slid 5 mm back from the wall.

Free strokes on the floor of 2026-12-10 (Test Rig Thailand, 19.2 V, nothing
on the carriage, a production build driven over Bluetooth): Stroke Engine's
Simple Stroke at strokes of 24, 32, 65, 98, 130 and 151 mm (the full range)
and every tenth of the speed range, at settings of 0, 10, 30 and 50 % beside
the limit off; Simple Penetration over its full 163 mm; the six other
patterns at 98 and 151 mm; speeds of 1 to 7 %; and jumps between 5 and
100 % speed. Every stroke had the length, the top speed and the power of the
same stroke with the limit off, to within a few percent, and no stroke was
taken for held. One corner stays a little rough: 32 mm strokes at 80 %
speed, where the carriage ran 4 to 8 % faster than with the limit off at
settings of 0 to 30 % in one run of three. Released 1.0.78 on the same
machine, 98 mm strokes: at settings of 0 and 10 % the strokes were 28 to
42 mm long from 20 to 60 % speed, with bursts to 790 mm/s at 17 to 30 W
(a clean stroke draws 0.4 to 6 W there) and three to seven strokes taken
for held at each speed; Warm Up Mode's 30 % ran like the limit off up to
90 % speed and lost 7 mm of stroke at 100 %, where the pumped supply reading
had taken its cap from 17 to 15 %. What limits the range at high speed is
the 19 V supply, with or without a limit and the same on 1.0.78: 146 of
151 mm at 100 % in Stroke Engine (which keeps 6 mm clear at each end of the
163 mm that homing measures), 130 of 163 mm in Simple Penetration.

Not yet run on a machine: a rigid stop at speed, a stop in the middle of a
fast stroke, contact in the six other Stroke Engine patterns, drawn and
saved patterns, a supply other than 19 V, and a loaded carriage.

### By the current reading: retract early

Used everywhere else: a bus shared with another master (the HAT is
receive-only), the ALT board, a cap that cannot be written, or while there is
no measured carriage position (it comes back with the next homing run)
(`lib/OSSMLogic/src/force_limit_logic.h`):

- **Retract early.** Three consecutive readings above the ceiling while the
  carriage is extending end that stroke. The mode brakes within 40 ms without
  losing steps (a millimetre or two at warm-up speeds; no harder than a
  pattern's own turn-around at high speed) and carries on with its next
  stroke, the retraction. The brake is never gentler than the stroke's own,
  so a stroke that ends early ends at or before its set depth. Simple
  Penetration and Stroke Engine turn around.
  A streamed position stops where it is and takes no deeper point until the
  stream asks for a retraction of at least 1 mm. It then follows the stream
  again, and the next push is free to go in once the carriage is that far out
  (`streaming_logic::ExtensionHold`): a retraction that had no time to run, or
  that the next point replaced at once (`stream:P:T:now`), does not count.
  Without that hold a stream that keeps asking for depth would go back into
  the load each time the limiter re-arms. A drawn or saved pattern goes back
  to where the ceiling was passed, waits there and joins the drawing again on
  its way back ("A held drawing" above).
- **Not during homing.** The limiter reads no direction, and so ends no
  stroke, while a homing session owns the step counter.
- **The speed is the user's.** Reaching the ceiling never lowers the speed:
  the stroke is shorter, and the retraction and every later stroke run at the
  speed that is set. The machine does not pause, stop or report an error. (Up
  to 1.0.74 every yield also lowered a scale on the requested speed. The knob
  is a potentiometer, so the user could not wind that back, and a low ceiling
  ran a pattern down to a standstill.)
- **Only on the way out.** A retracting stroke is never cut short: that would
  send the carriage back in. The direction comes from the step counter
  (`TravelDirection`). The first 30 ms of an extension are not judged (the
  reading can still show the stroke before it), and an extension yields once.
- **Free travel is not load.** The reading follows power, so a bare carriage
  at 850 mm/s reads 0.5 A. Until 2026-12-10 that was above every ceiling
  below about 40 %, and each extension was cut as soon as it got fast. The
  ceiling now applies to what is left of a reading after the free-travel
  power for the carriage's speed is taken off ("What a free stroke needs"
  above), from 0.03 A at 0 % to 2.8 A along the same curve as the cap. The
  speed looked up is the faster of the carriage's own and the commanded one:
  a 32 mm stroke at 100 % gets to 680 mm/s and draws 18 W trying to keep up,
  what a 98 mm stroke draws at 815 mm/s, and by the carriage's own speed the
  gauge showed 10 to 38 % on such strokes with nothing on the carriage. Run
  on a machine once, by accident (Test Rig Thailand, 2026-12-10): in one boot
  in about a dozen there was no measured carriage position (`lagMm` 0
  throughout, four 100 ms gaps in the servo's replies logged; why was not
  established, and a reset cleared it), and the limit worked by the reading
  for that boot. Simple Stroke at 32 and 98 mm, Simple Penetration over
  the full range and Warm Up Mode, at every tenth of the speed range and
  settings of 0 to 50 %, ran as with the limit off: no stroke was ended
  early and the gauge stayed at 0. Contact has not been run on this path
  since the change.

If the readings stop while a ceiling is set, the ceiling is treated as reached
after 250 ms. On a classic board the interlock stops the motor at the same
moment, with code G2 ([When the motor may move](#when-the-motor-may-move)). The
ALT board has no interlock on the readings: it holds the speed at zero until they
return, which is the only case in which the limit changes the speed.

Readings are 5 to 10 ms apart, the drive filters them, and braking takes
distance, so the push passes the ceiling briefly before it drops. It is a ceiling the machine backs away
from, not a mechanical limit, and it is not a substitute for the emergency
stop. It does not apply during homing.

In Stroke Engine the play screen draws the reading as a moving chart under the
Speed label whenever a HAT answers: one column every 33 ms (about 2.6 s
across), on the setting's own 0 to 100 scale (`percentOfAmps`), with the
ceiling as a dotted line. The trace meets the line where a stroke is cut.

**Warm Up Mode** is the menu entry (listed under Stroke Engine when a HAT
answers). It is Stroke Engine with the ceiling starting at 30 % and the knob on
it: same states (`strokeEngine`, `strokeEngine.idle`, ...), same patterns.
Clicking cycles Stroke, Depth, Sensation and Force. Every other mode entry
starts with the ceiling off.

Over BLE:

| Command or field | Meaning |
| --- | --- |
| `set:force:<0-100>` | Set the ceiling in any play mode; 100 switches it off. Send it after entering the mode. Unlike the other settings it does not brake a running drawn pattern. |
| `go:warmUp` | Enter Warm Up Mode from the menu. Ignored without a HAT. |
| state `hat`, `force` | Sent only when a HAT answers: `"hat":true` and the current setting. |
| RAD BLE `motion.forceLimit` | Read or write the setting; a read also reports `available`, `ceilingAmps`, `motorAmps`, `yields` (strokes ended early) and `speedScale` (1, or 0 while the readings are missing). |
| RAD BLE `target.warmUp` | Same as `go:warmUp`; fails with `unavailable` without a HAT. |
| RAD BLE status notification (`essential.live`) | With a HAT it also carries `forceLoad` and `forceLimit`, for a remote's force gauge. |

**The force gauge on a remote.** The RAD BLE status notification
(`essential.live`, characteristic suffix `2010`) is sent when it changes, four
times a second at most. When a HAT answers it carries `forceLoad`, the live
reading, and `forceLimit`, the setting (100 = off), both 0 to 100 on one
scale: the reading is put on the setting's own scale
(`force_gauge::percent`, the inverse of the ceiling curve), so a reading at
the ceiling of a 30 % limit reads 30 and the two meet where the machine backs
off. `forceLoad` is the highest reading of the last 0.3 s, which then falls
at 2 A a second (`force_gauge::Meter`): a stroke's peak is shorter than the
time between two notifications. A read of `motion.forceLimit` reports the
same number as `load`. The RADR draws it as a bar with a tick at the limit.
It is the supply current described above, not newtons.

## Ramp Test (tuning-test images)

The `tuning-tests-16mb` and `tuning-tests-4mb` images add a wired-remote
**Ramp Test** that runs Stroke Engine patterns at a list of values of the
drive's internal acceleration register (0x03). It writes the register in RAM
only, only as the bus's one master with the drive on STEP/DIR, and puts the
drive's own value back afterwards. Procedure, safety limits and log format:
[ramp-test.md](ramp-test.md).
