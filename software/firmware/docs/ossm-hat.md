# OSSM RS-485 HAT: STEP/DIR motion with read-only feedback

Every OSSM moves its motor with STEP/DIR pulses from FastAccelStepper: V1, a V2
without a HAT, a V2 with the V2.3 RS-485 HAT and the S3 ALT board. The HAT is a
sensor. It reads the 57AIM30 drive's encoder position, current, supply voltage,
speed, temperature, alarm and control mode over UART2. The firmware only sends
FC03 register reads; it never writes a drive register, its gearing, EEPROM,
baud or absolute encoder, and nothing in it removes physical motor power.

The shared motion code uses the HAT in three ways:

- an interlock that enables outputs only while the drive is in STEP/DIR control
  (`lib/OSSMLogic/src/step_dir_interlock.h`);
- two telemetry trips, a drive alarm and a supply outside 18..36 V;
- the measured encoder position, which can re-anchor the pulse count
  (`lib/OSSMLogic/src/step_anchor.h`).

Without fresh HAT readings a board behaves as one without a HAT, with the
exceptions the interlock below describes.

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

The HAT also needs 3V3 and ground. Its motor connector requires the isolated
RS-485 interface's 5V supply, A, B and ground, plus the motor's separate supply;
see Alex's wiring reference. A powered ESP32 alone does not prove motor power.

There is no dedicated HAT presence pin. `ossmHatDetected()` becomes true only
after a CRC-valid request/reply supplies the complete alarm/current/voltage/
position register block from motor address 1. It remains true after an outage;
`readOssmHatTelemetry()` separately rejects samples older than 250 ms. A gap
longer than that starts a new telemetry continuity, and every position
reference is bound to the continuity it was taken in. An absent, unpowered,
incorrectly wired or differently addressed motor cannot be detected.

`getOssmHatPresence()` reports this as installed `yes`, `no` (discovery
finished without an answer), `checking` or `off` (`hat off`), with the bus mode
of a detected HAT: `stepdir` when the HAT owns its bus, `receive_only` when
another master was heard. The USB console prints it as one readable `OSSM HAT:`
line when it is first known and again if a HAT answers later; the `hat` record
and the BLE `motor.hat` reading carry it as `installed` and `busMode` (see
`docs/serial-identity.md` in the repository root).

Discovery listens at 115200, 19200, 9600 and 38400 baud before attempting any
read-only FC03 probe. Successful operation locks the baud. Reconnection searches
again without changing motor baud or identity. The main state machine waits up
to ten seconds for initial discovery before homing selects its current sensor.

GPIO2/22/33 stay reserved during discovery and reconnection, even when no HAT
answers. Both BLE GPIO interfaces reject writes to these pins, and ADC surface
reads skip them because `analogRead()` can change UART pin modes. The alternate
`AJ_DEVELOPMENT_HARDWARE` display uses GPIO22; HAT initialization is disabled for
that conflicting pinout.

## Polling

A HAT that owns its bus polls every 20 ms. Most polls read the telemetry block
at `0x0E`, count 10. Every 100 ms the poll reads from register 0, count 26,
instead: one coherent reply with the control mode (`0x00`, 0 = STEP/DIR,
1 = RS-485), register `0x01` and the whole telemetry block. Request starts stay
far above the drive's minimum gap of about 3.8 ms, and each request waits for a
quiet bus.

Discovery listens first, requires a quiet bus before probing, and latches
receive-only mode after observing another master's request or any register
write. Listen-first discovery is not an arbitration guarantee: use the explicit
listen-only build (below) when sharing a bus with another master.

The reader takes bytes from the UART driver one hardware FIFO (128 bytes) per
call, and at most 512 bytes (its receive ring) per pass before it publishes
(`lib/OSSMLogic/src/uart_drain.h`). Do not go back to one byte per call. When
the ring is full, the ESP-IDF driver can wait one RTOS tick in every read call.
One byte per call then drains about one byte per millisecond, against about 3.4
from the Test Rig guard's polling, so the pass never ends. On the rig that held
the readings stale for 0.9 to 5.3 s shortly after MQTT started, and motion was
refused on 4 of 20 cold boots.

On a classic ESP32, the read-only USB command `driveconfig` returns
`RAD_DRIVE_CONFIG <observation uptime in ms> <57-byte reply in hex>` or
`RAD_DRIVE_CONFIG unavailable`. The reply comes from the most recent fresh,
correlated FC03 read of registers 0 through 25 and includes the address,
function, byte count and original CRC. This command adds no traffic to RS485.
Use the register table in the YZ-AIM manual to interpret the words. Register
`0x03` selects the drive's internal acceleration curve below 60000. The
electronic gear ratio is in `0x0A/0x0B` and the input function in `0x19`.

## The STEP/DIR interlock

A drive in RS-485 control ignores STEP pulses but counts them, and runs them
when control returns to STEP/DIR. Pulses are therefore valid only while the
drive is in STEP/DIR control. The interlock decides from one coherent HAT
snapshot. "Enable" means lowering ENA for homing or a mode; "continue" means
keeping ENA low while motion runs.

| Board | Enable outputs | Keep running |
| --- | --- | --- |
| No HAT detected this boot | Always | Always |
| HAT owns the bus | A fresh register 0 == 0 | Unless a fresh register 0 != 0 |
| HAT receive-only | Fresh reads of the other master show register 0 == 0 | Same as enable |

- **No HAT.** The board moves on its own sensors, as V1 and a bare V2 do. The
  former rule that kept a once-seen HAT required after a reboot is gone: it
  existed because serial motion could leave a drive counting pulses, and no
  build switches a drive to RS-485 control any more.
- **The HAT owns the bus.** No other master can change the drive's mode while
  this board moves. A fresh register 0 == 0 read is required before outputs are
  enabled. Register 0 == 1 refuses the enable with "Drive is in RS-485 control;
  power-cycle the motor"; the firmware never writes it back. If the readings
  stop mid-motion, motion continues on STEP/DIR and the board's own sensors.
  `motor.guard` and the error reasons report "No fresh RS485 readings from the
  drive; using the board's sensors". A new enable waits for fresh readings.
- **The HAT is receive-only** (see [Shared PC safety bus](#shared-pc-safety-bus)).
  Pulses run only while the other master's reads are fresh and show register
  0 == 0, exactly as before.

Two telemetry trips apply to every HAT board: a drive alarm other than the AIM
battery warning `0x10`, and a supply outside 18..36 V
(`lib/OSSMLogic/src/motor_supply.h`). The 18 V floor only rejects a missing or
failing supply: a 20 V supply that reads 19.8 V still moves, and the drive
alarms on a real undervoltage itself. Either trip refuses an enable. While
outputs are enabled, either one, or a rule above that stops pulses, latches a
fault: ENA goes HIGH at once, queued pulses are flushed, and the reason is shown
on the display, the LED, USB (`RAD_GUARD fault=<code> reason=<text>`) and BLE.
Fault codes keep the earlier guard's numbering: 2 for stale shared-bus reads,
6 for an alarm, 7 for the supply and 16 for a drive that left STEP/DIR control.

A latched fault blocks motion until a reboot or the reviewed BLE
`target.guardReset`, which needs stopped pulses and never enables outputs.
Faults are no longer stored in NVS; the old `motorGuard` keys are ignored.
Homing and a mode entry that the interlock refuses show the same reason; a
drawn pattern it stops ends with `guard`.

The safety monitor runs every 5 ms at the highest task priority. On the ALT
board, which has no ENA line, a trip stops the pulses.

## Shared PC safety bus

Modbus RTU does not arbitrate between masters. A HAT that observes another
master, such as the Test Rig's independent PC guard, stays receive-only until
reboot. It correlates that master's FC03 requests and replies and never
transmits. The other master is the independent monitor:

- Homing uses the current and position decoded from the other master's reads.
- ENA is lowered only while those reads supply fresh telemetry and a fresh
  register 0 showing STEP/DIR control (`0x00 = 0`). The other master must read
  register 0 with count 26 at least once a second alongside its telemetry polls;
  a telemetry-only `0x0E` block omits the control mode. A position-only stream
  cannot make current and voltage appear fresh.
- If the reads stop, or the drive leaves STEP/DIR control, while ENA is low,
  the monitor latches fault 2 or 16, stops pulses and raises ENA.
- When the other master hands the drive back to STEP/DIR control, it may have
  moved the shaft. The pulse count is re-anchored before the next motion (see
  below).

The USB `hat` record reports `externalGuard: true` in this arrangement. The PR
hardware workflow flashes the ordinary staging image, which the Test Rig
guard's polling keeps receive-only. `RAD_HIL_HAT_LISTEN_ONLY=1` builds a
diagnostic image that is receive-only from its first instruction.

On the classic board, a stale shared-bus trip also freezes the UART reader's
progress. The fault reporter prints `RAD_GUARD_RX`. Its uptime fields `tripAt`,
`pollAt`, `byteAt` and `publishAt` give the monitor's fault time, the reader's
last loop entry, its latest software byte read and its most recent snapshot
publication, in milliseconds. `bytesSinceSample` and `crcSinceSample` count
decoded bytes and CRC rejections since the most recent accepted telemetry
frame. Physical byte arrival and UART hardware overruns require separate
measurements.

## Homing

Homing uses STEP/DIR on every board. With a detected HAT, contact is the first
fresh sample above 1.2 A (`Config::Hat::homingCurrentAmps`), and the carriage
retreats at 250 mm/s: the pulses already sent keep pressing the stop until they
are taken back, so the contact ends well inside an external guard's 200 ms
limit. Homing requires samples no older than 100 ms, a supply of at least
18 V and no fault alarm; lost feedback stops pulses and fails the home, and the
log names the pass and the reason. After
the first pass a HAT board starts its second pass directly from the retreated
zero. A board without a HAT uses its analog current sensor and its six-point
threshold, which is not interchangeable with amps.

During homing the firmware learns the encoder's polarity from the first
traverse and records the home reference: at the backed-off zero it waits for at
least three fresh encoder readings spanning 60 ms with less than half a native
step of shaft movement. A failed final reference requires a new home.

Each homing request owns a generation ticket captured before task creation or
blocking preparation. Stop/disarm cancels that ticket and asserts ENA HIGH
before flushing queued homing commands. Delayed work must still own its ticket
when enabling, submitting a move, publishing a reference or completing a pass.
The second pass inherits the same ticket. A completed home returns to the menu;
selecting an operating mode requires a new user action.

## Re-anchoring the pulse count

The pulse count is where motion believes the shaft is. It can drift: the drive
can miss steps, an emergency flush can omit the command in flight (the ESP32
RMT counter does not count it), and another master can move the drive. With a
home reference, the encoder measures the shaft, so the firmware repositions
from whichever source makes sense (`lib/OSSMLogic/src/step_anchor.h`):

- **Keep** the count when it agrees with the encoder within 0.5 mm, or when the
  encoder cannot be used and nothing has disturbed the count.
- **Re-anchor** the count to the encoder when they disagree, or when the count
  is known to be lost. The encoder must be fresh, in the continuity epoch of
  the home reference, inside the homed travel, and the shaft must be at rest:
  pulses idle and the encoder within half a step for 60 ms (waiting up to
  300 ms).
- **Re-home** when the count is lost and the encoder cannot restore it. This is
  the earlier behaviour after an emergency flush.

The firmware checks at three points:

- every mode entry (Simple Penetration, StrokeEngine, Streaming), before the
  frame translation, so drift is corrected before motion starts;
- after an emergency pulse flush during a drawn pattern, instead of clearing the
  home. Streaming resolves it before its next command, and a new Play waits
  until it is resolved;
- after another master hands the drive back to STEP/DIR control.

A re-anchor writes the count in whichever frame is current, Native or
StrokeEngine (`services/stepper.h`), using the same mirror formula as a frame
translation. If a mode entry finds the count lost and the encoder unusable, it
homes again, as a mode entered without a home does. Boards without a HAT, and
the ALT board, keep the earlier behaviour: an emergency flush clears the home.

## Runtime helpers and units

- `getMotorPositionMm()` uses fresh measured feedback after homing establishes
  encoder polarity and a stopped home reference. Otherwise it returns the
  pulse count; `motorPositionUsesRs485()` exposes the choice.
- `readMotorCurrentAmps(float&)` and `readMotorVoltageVolts(float&)` return false
  when fresh physical measurements are unavailable. They never invent a voltage
  from an ADC current input or relabel ADC values as amps.
- AIM position is 32768 encoder counts per revolution, independent of the
  configured 800 STEP/DIR pulses per revolution (40.96 counts per pulse).
  Conversion uses the configured pulley travel, learns direction from a homing
  traverse, and preserves Native and StrokeEngine coordinate frames without
  changing the motor's absolute encoder. An outage invalidates the reference
  even if it occurred between telemetry consumers' reads; another home is needed
  to restore measured position.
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

## Turning the HAT off

The serial command `hat off` (see `docs/serial-identity.md` in the repository
root) makes the next boot run as a board without a HAT, as an
`OSSM_HAT_DISABLED` build does: no reader task or discovery, DE held LOW so
nothing is sent on the bus, and homing on the board's analog current sensor.
GPIO2/22/33 stay reserved. With nothing detected the interlock is in its no-HAT
state, so motion runs on STEP/DIR with the board's own sensors. `hat auto`
turns detection back on from the next boot. The ALT board skips its HAT probe
the same way. The setting is not stored while the motor's outputs are enabled,
because a flash write stalls both cores.

## ALT board

The S3 ALT board's servo sits on an on-board RS-485 transceiver, read by
`services/ossmHatAlt.cpp` every 5 ms, with the control mode read every 100 ms.
The reader never hears another master, so the interlock always treats its HAT
as owning the bus. It keeps its own position model: a pulse counter pairs each
reading with the STEP total, and `motor::getPositionMm()` adds the measured
following error. The ALT board has no ENA line.

## Inspecting the running ESP32

The existing USB input reader accepts the read-only `hat` command on every track.
Its `RAD_HAT` JSON record reports detection, freshness, passive mode, baud, sample
age, position source, fresh measurements and the interlock: `guardReady`
(outputs may be enabled), `guardArmed` (outputs are enabled), `guardLatched`,
`guardFault`, `outputDisabled` and `externalGuard`, with `installed` and
`busMode` as above. It does not reset or move the motor.

RAD BLE exposes read-only `motor.hat`, `motor.guard`, `motor.currentAmps` (A)
and `motor.voltageVolts` (V) resources. `motor.guard` reports `ready`, `armed`,
`latched`, `fault`, `reason`, `outputDisabled`, `activeMaster`, `sampleAgeMs`
and, while fresh, `modbusEnable`. The Analog surface also includes explicitly
named amp/volt fields, and Motion reports `positionSource`. Existing
`analog.motorCurrent` and `analog.motorCurrentFiltered` retain their ADC units.
Absent/stale amp or volt reads return `unavailable`; detailed HAT diagnostics omit
stale measurements. The MQTT state schema is unchanged and uses the position
helper for its existing numeric position field.

### Shaft feedback timing

When the HAT's latest reading is more than 100 ms old while a HAT is detected,
the firmware opens a stall record. The 100 ms is a reporting threshold only. The
interlock's freshness and stop limits do not change. All times use the
controller's `millis()` clock.

The record lists how long ago each stage of the feedback path last happened:

1. the HAT reader task ran (`loop`)
2. it took bytes from the UART driver (`uart`)
3. it decoded the other master's request or sent its own (`request`)
4. it accepted a CRC-valid reply (`frame`)
5. it published the sample (`publish`)

It also records the longest reader-loop gap during the stall and the reader's
last reported position in its loop. From the interlock task on the other core
it samples what the reader's core is running: the reader, the idle task, or
another task, which is named. It also records the most bytes the reader drained
in one pass. The most upstream stage that stopped is reported as the `finding`:

- `reader-preempted`, `reader-blocked` or `reader-busy`: the reader stopped,
  while its core ran another task, sat idle, or kept running the reader.
- `no-uart-bytes`: the reader ran but the UART driver delivered nothing.
- `no-requests` or `no-replies`: bytes arrived, but no request decoded, or no
  reply was accepted.
- `not-published`: replies were accepted, but the published sample did not
  change.
- `guard-only`: every reader stage was fresh.

The firmware writes one `RAD_FEEDBACK {json}` line on USB serial for each stall
when it ends, at most one a second. When the interlock latches a fault (a
refusal), it writes the stall that was open at that moment, then again when that
stall ends. Only the first refusal of a boot is kept. The read-only `feedback`
command prints the latest stall and the refusal. Each line also gives the
longest gap since boot for every stage, with the time it ended (`longest`). The
`last` object gives the last time homing finished, MQTT started and connected,
a pairing-status round started, and a BLE central connected. The pull-request
harness drops these lines from its redacted log, so read them from a raw serial
capture.

## Force Limit and Warm Up Mode

A machine whose HAT answers can limit how hard it pushes. The setting is a
percentage, `settings.force`: 100 is off, and 0 to 99 set a ceiling on the
current the HAT reads from the drive (AIM register 0x0F). A board without a
HAT, or with `hat off`, ignores the setting and does not offer Warm Up Mode.
The reading comes from the same read-only polling as the rest of the HAT's
telemetry, on both the classic and the ALT board.

What that reading is matters. Measured on the Test Rig (57AIM30, 23 V,
2026-12-02) it is the drive's supply current, so it follows electrical power,
not force:

| Condition | Reading |
| --- | --- |
| At rest | 0.004 A |
| Bare carriage accelerating at 12 m/s2 near zero speed | 0.004 to 0.02 A |
| Bare carriage at 550 mm/s | 0.13 A |
| Bare carriage at 850 mm/s | 0.5 A |
| Stalled against a hard stop | 2.8 A within 0.2 s |

A push shows up as mechanical power (push x speed) plus winding heat, which
grows with the square of the push. So the ceiling bounds the push at any given
speed, and it also bounds how fast a pattern may run: at a low setting the
machine is both gentle and slow. The ceiling runs from
`Config::Hat::forceLimitMinimumAmps` (0.03 A) at 0 % to
`forceLimitMaximumAmps` (2.8 A, the stalled reading) with the square of the
setting, so the percentage is roughly the share of the motor's strongest
standstill push. The push itself has not been measured with a force gauge;
the percentage is not newtons.

The firmware never writes a torque limit to the drive; the HAT only reads it.
`services/forceLimit` takes a reading every 5 ms (a timer callback; no task of
its own) and enforces the ceiling on the STEP pulses, in two ways
(`lib/OSSMLogic/src/force_limit_logic.h`):

- **Yield.** Three consecutive readings more than 15 % above the ceiling end
  the stroke that is running (readings only just above it trim the speed by
  5 % and let the stroke finish). The mode brakes within 40 ms without losing
  steps (a millimetre or two at warm-up speeds; no harder than a pattern's own
  turn-around at high speed) and carries on with its next stroke, which moves
  the other way. Simple Penetration and Stroke Engine turn around; a streamed
  position stops and waits for the next streamed point; a drawn or saved
  pattern brakes as it does on Stop, with the reason `force_limit`. The reading
  lags the motor by about a tenth of a second, so the next yield waits at least
  0.4 s.
- **Ease off.** Every yield lowers a scale applied to the requested speed in
  every mode, so a pattern too fast for the ceiling slows until it fits under
  it. The cut follows how far over the reading was (10 to 40 %). Two seconds
  after the last yield the scale recovers at 10 % a second up to nine tenths
  of the speed that passed the ceiling, creeps at 1 % a second to 97 % of it,
  and crawls above that, so a pattern settles just under the ceiling. Raising
  the setting recovers at the quick rate. A ceiling too low for the machine
  to move at all brings it to a stop.

If the readings stop while a ceiling is set, the speed scale is zero until
they return: a ceiling that cannot be measured is treated as reached.

Readings are 5 to 20 ms apart, the drive filters them, and braking takes
distance, so the push passes the ceiling briefly before it drops. It is a
ceiling the machine backs away from, not a mechanical limit, and it is not a
substitute for the emergency stop. It does not apply during homing.

**Warm Up Mode** is the menu entry (listed under Stroke Engine when a HAT
answers). It is Stroke Engine with the ceiling starting at 30 % and the knob on
it: same states (`strokeEngine`, `strokeEngine.idle`, ...), same patterns.
Clicking cycles Stroke, Depth, Sensation and Force. Every other mode entry
starts with the ceiling off.

Over BLE:

| Command or field | Meaning |
| --- | --- |
| `set:force:<0-100>` | Set the ceiling in any play mode; 100 switches it off. Send it after entering the mode. Unlike the other settings it does not take motion ownership or brake a running drawn pattern. |
| `go:warmUp` | Enter Warm Up Mode from the menu. Ignored without a HAT. |
| state `hat`, `force` | Sent only when a HAT answers: `"hat":true` and the current setting. |
| RAD BLE `motion.forceLimit` | Read or write the setting; a read also reports `available`, `ceilingAmps`, `motorAmps`, `speedScale` and `yields`. |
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

## Verification

Run the native suites `test_step_dir_interlock`, `test_step_anchor`,
`test_ossm_hat`, `test_motor_feedback`, `test_homing_logic`,
`test_homing_session`, `test_state_json`, `test_uart_drain`,
`test_feedback_timing`, `test_hat_presence`, `test_position_telemetry`,
`test_force_limit` and `test_force_gauge`. They cover the interlock matrix,
the re-anchor decisions, fixed protocol vectors, leading zeroes, CRC errors,
incomplete and mismatched replies, other masters, noise recovery,
freshness/continuity, encoder rollover, polarity and frame conversion. Build
the staging and production hardware variants through the normal PR workflow.
Required Test Rig evidence must identify the exact enrolled board, show the PC
guard remaining healthy, and compare the ESP32's `hat`/BLE readings with
independently observed position/current/voltage/alarm while recording the motor
and remote. Record absence/disconnect behaviour separately.

**The amp threshold, stop dynamics and physical homing behaviour require
validation on the actual fixture before merge.** Native tests establish
parsing, decisions and math, not safe physical contact.
