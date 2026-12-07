# OSSM V2.3 RS-485 HAT motion and feedback

The firmware discovers a live 57AIM30 feedback path at startup, then reads motor
position, current, supply voltage and alarm through UART2. A detected HAT that
owns its bus selects absolute RS485 position commands for homing, Simple
Penetration, Streaming and StrokeEngine. Boards without a detected/remembered HAT
retain STEP/DIR, and so does a HAT that shares its bus with another master (see
[Shared PC safety bus](#shared-pc-safety-bus)) or whose drive is in STEP/DIR
control (see [STEP/DIR drive on an owned bus](#stepdir-drive-on-an-owned-bus)).
Discovery is read-only; serial motion requires an explicitly armed session and a
proven independent GPIO or UART timer stop. A HAT that selected serial motion never silently falls back to pulses.

This serial motion backend applies to classic ESP32 V2 boards. The ESP32-S3
OSSM ALT build retains its existing read-only HAT telemetry and STEP/DIR motion;
the classic ESP32 emergency UART/timer peripheral code does not run on the ALT.
The shared `motor::` API, smaller motion task stacks, start retries and negative
native Streaming coordinates are preserved from the newer firmware.

The supported serial admission state is already-configured Modbus mode1 with
output bit0 off, exclusive 115200-baud ownership and fresh feedback. Firmware
refuses arbitrary mode0-to-mode1 transitions because a stale serial target could
become active. It does not write gearing, EEPROM, baud or the absolute encoder.
No firmware command in this feature removes physical motor power.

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
GPIO2/22/33 stay reserved. The HAT requirement remembered from earlier boots is
not applied while the HAT is off, and it is kept for when `hat auto` turns
detection back on. Builds with `OSSM_HAT_REQUIRE_SAFETY` still require the HAT,
so they refuse to home with it off. The ALT board skips its HAT probe the same
way.

## Shared PC safety bus

Modbus RTU does not arbitrate between masters. A HAT that observes another
master, such as the Test Rig's independent PC guard, stays receive-only until
reboot. It correlates that master's FC03 requests and replies, and it can send
neither a serial target nor a serial stop. The firmware therefore keeps motion on
STEP/DIR, as on a board without a HAT, with the other master as the independent
monitor (`lib/OSSMLogic/src/shared_bus_logic.h`):

- The onboard serial guard and its per-boot stop qualification are not required.
  Homing uses the current and position decoded from the other master's reads.
- ENA is lowered only while those reads supply fresh telemetry and a fresh
  register 0 showing STEP/DIR control (`0x00 = 0`). The other master must read
  register 0 with count 26 at least once a second alongside its telemetry polls;
  a telemetry-only `0x0E` block omits the control mode. A position-only stream
  cannot make current and voltage appear fresh.
- If the reads stop, or the drive leaves STEP/DIR control, while ENA is low, the
  guard latches `TelemetryStale` or `StopPathUnverified`, stops pulses and raises
  ENA. A drive in serial control stores pulses and runs them on handback.
- A latched fault still blocks motion until `target.guardReset`; that reviewed
  reset accepts the same stopped STEP/DIR evidence.
- A board whose HAT selected the serial backend before another master appeared
  never returns to pulses.

### STEP/DIR drive on an owned bus

Polled discovery reads registers 0 through 25, so the reply that detects the HAT
also carries register 0. If this board is the only master and the drive reports
STEP/DIR control (`0x00 = 0`), the board latches that classification until reboot.
Motion stays on STEP/DIR with this board's own polling as the monitor, under the
same interlock as a shared bus: ENA is lowered only while its reads supply fresh
telemetry and a fresh register 0 showing STEP/DIR control. Homing uses the HAT's
current and encoder, and the serial guard and its per-boot qualification are
not required. A drive reporting serial control (`0x00 = 1`) selects the serial
backend as before.

A drive in STEP/DIR control answers the register1=0 output-off with register 1
unchanged, so that write can never verify. In this mode the stop is not sent:
ENA is the stop for STEP/DIR motion. In any mode, an FC06 reply in this board's
own reply window is matched on address, function and register, not value, so a
write the drive declined is never mistaken for another master's request.

`motor.driveSafety` reports `stopMethod: external-guard` and the USB `hat` record
reports `externalGuard: true` in this arrangement. The PR hardware workflow
flashes the ordinary staging image, which the Test Rig guard's polling keeps
receive-only. `RAD_HIL_HAT_LISTEN_ONLY=1` builds a diagnostic image that is
receive-only from its first instruction.

Normal staging and production builds poll the full telemetry block at `0x0E`,
count 10, plus control/telemetry at register 0, count 26, once a second, with
a nominal 20 ms interval subject to transaction time. They listen first, require
a quiet bus before probing, and latch receive-only mode after observing another
master. Listen-first discovery is not an arbitration guarantee: use the explicit
listen-only build when sharing any bus with another master.

A reply that does not arrive is asked for again after the time the request and
its whole reply take at the bus's baud rate plus 15 ms (`pollReplyWaitMs`: 32 ms
for the ten-register read and 48 ms for the 26-register read at 19200 baud),
not after the 100 ms that other exchanges wait. One lost reply then leaves
readings 55 to 75 ms apart, inside the 100 ms homing accepts. With the old
100 ms wait a single lost reply during a homing move failed the homing with
"OSSM HAT feedback lost". On a 19 V machine replies are lost now and then,
often in the first seconds after boot, and where they land depends on the
build: released 1.0.76 lost one before homing began in 2 of 16 boots; a build
whose boot timing differed lost one during the homing move in 6 of 17. With the
shorter wait that same build homed in 15 of 15 boots (2026-12-08).

The reader takes bytes from the UART driver one hardware FIFO (128 bytes) per
call, and at most 512 bytes (its receive ring) per pass before it publishes
(`lib/OSSMLogic/src/uart_drain.h`). Do not go back to one byte per call. When
the ring is full, the ESP-IDF driver can wait one RTOS tick in every read call.
One byte per call then drains about one byte per millisecond, against about 3.4
from the Test Rig guard's polling, so the pass never ends. On the rig that held
the guard's snapshot stale for 0.9 to 5.3 s shortly after MQTT started, and the
guard refused motion on 4 of 20 cold boots.

Once serial position preparation is requested, every existing telemetry poll
includes register0/count26, through cancellation and final quiet. This supplies
fresh control-mode evidence during the GPIO stop test without adding a second
polling transaction or a second UART owner.

The explicit `hat-validation-16mb` profile uses the ESP32 guard as the primary safety
monitor instead: pause the PC RTU master before using it. That image requires a
working HAT and boots into a stopped inspection menu. It cannot fall back to ADC
homing, and it does not auto-home after flashing. Existing installed PC-based HIL
gates remain separate; a manual onboard-guard run must not be relabeled as a
passing PC-guard run.

Serial motion requires exclusive UART ownership; the HAT cannot send targets
while the PC is acting as an RTU master.

On a classic ESP32, the read-only USB command `driveconfig` returns
`RAD_DRIVE_CONFIG <observation uptime in ms> <57-byte reply in hex>` or
`RAD_DRIVE_CONFIG unavailable`. The reply comes from the most recent fresh,
correlated FC03 read of registers 0 through 25 and includes the address,
function, byte count and original CRC. This command adds no traffic to RS485.
Use the register table in the YZ-AIM manual to interpret the words. Register
`0x03` selects the drive's internal acceleration curve below 60000. The
electronic gear ratio is in `0x0A/0x0B` and the input function in `0x19`.

## Serial position commands and commissioning

`MotionAxis` adapts the existing motion modes to the HAT or FastAccelStepper.
Logical coordinates remain pulse-equivalent steps. The serial adapter anchors
them to fresh absolute encoder counts, converts direction/frame changes locally,
and never re-zeros the motor. A bounded local acceleration planner submits at
most one waypoint per20ms, requires the preceding request's correlated ACK before
advancing, and stops advancing beyond a1mm following envelope. The immediate
FC7B position word need not equal the requested target. Arrival requires fresh,
quiet FC03 encoder samples; an ACK alone is never physical arrival.

The vendor absolute command is FC0x7B (MSB-first request, low-word-first reply).
FC0x10 at register0x0C is incremental and is not used for moves. RAM speed/ramp
limits are written and read back only while serial output is disabled. The initial
normal cap is37RPM (24.67mm/s with the stock40mm/revolution pulley), with a
1500RPM/s motor ramp cap; the local trajectory may request less. Ordinary targets
must use the same verified limits. Enable is a separate final guarded write.
Stop cancels pending work, asserts GPIO26 HIGH as a best effort, writes only register1=0 and
verifies mode1/output0 plus physical stationarity. It never changes control mode.

GPIO26 drives the PCB's ENA transistor; it is not a motor-power switch. Its ability
to stop a serial move must be characterized on the actual connected harness.
The tested harness did not establish this GPIO stop authority in serial mode.
Each boot starts with normal serial motion blocked until a separate stop path
is qualified. The explicit BLE
`target.guardProbe` commissioning request requires a lease and both
`reviewed:true` and `positiveCorridorClear:true`. The operator must verify an
unoccupied positive encoder direction before requesting it. It is one-shot per
boot and is never automatically run at startup.

The independent safety task supervises this single target of at most+0.5mm at
1RPM/15RPM/s, bounded to0.25A,2mm/s, a0.75mm envelope and3seconds. After measured
positive progress, it asserts ENA HIGH while at least0.25mm remains to the target.
It then requires six unique quiet samples over100ms, after100ms braking, with
no intervening UART control write and ENA continuously HIGH. UART output-off is
mandatory within250ms of the GPIO cut, followed by a fresh readback and separate
physical quiet proof. Any failure blocks ordinary serial operation and latches
the warning; there is no reverse, retry or automatic homing. Success grants only
a volatile proof tied to the current telemetry continuity. Fault, mode change,
bus contention, lost feedback or reboot revokes it. A normal home remains a
separate explicit action with exactly two allowed contacts.

### UART timer stop qualification

The alternate stop uses an unused UART1 and raw level3 IRAM interrupts on core1.
It isolates both TX22 and DE2 from the ordinary UART2 owner, waits for a quiet
RTU bus, and sends only the fixed register1=0 frame. Actual shift-register idle
ends DE assertion. The stop obligation begins before output enable and survives
software disarm until fresh output-off and physical quiet are verified.
Guard silence beyond34ms, coherent telemetry silence beyond80ms, a pending
off request beyond50ms, or a fault can trigger the alternate path. No task lock,
normal UART driver or flash code is required to transmit that frame.

Before any enable, reviewed `target.guardTimerPreflight` requests with explicit
`cacheOff:false` and then `cacheOff:true` must each pass. They never enable the
drive. The second uses the pinned SDK's shared flash-operation lock and real
cache-disabled interval; it performs no erase or write. Both require an actual
interrupt transmission, echo, coherent output-off readback and500ms of measured
quiet at an observed rate of at least45Hz. GPIO DE LOW/TX HIGH fencing remains
through full UART2 teardown and reset. Every queued target and old reply loses
authority before clean transport restoration with a new telemetry continuity.

The separate one-shot `target.guardTimerProbe` then requires `reviewed:true` and
`positiveCorridorClear:true`. It uses one+0.5mm target at1RPM/15RPM/s, a0.25A
limit, a0.75mm envelope and3second deadline. It requires measured positive
progress, a real timer-originated stop while at least0.25mm remains, and fresh
physical quiet before and after restoration. Powered samples are limited to
2mm/s. Only after the first coherent output-off sample may passive settling use
the separate30mm/s ceiling. All nonzero alarms block these non-homing tests,
including the battery warning otherwise permitted by the homing policy.

Success grants a volatile UART timer proof bound to the restored emergency epoch
and new telemetry continuity. It does not change `gpioStopVerified`. A fault or
reboot revokes authority. Genuine fault takeovers never automatically restore
UART2; only a successful reviewed qualification can do so. Homing and normal
motion remain separate requests after qualification.

This mechanism assumes bounded level3 interrupt masking and a functioning CPU,
APB clock, UART, bus and motor controller. It cannot cover a permanently masked
interrupt, failed processor or broken physical bus. A transmitted stop without
fresh readback and physical quiet is never reported as a verified stop.

## Independent onboard motor guard

A high-priority FreeRTOS task runs every 5 ms, independently of the UART reader and
motion tasks. It accepts only coherent physical encoder/current/voltage/alarm
samples. Before arming, it requires at least 30 Hz observed over 500 ms, samples no
older than 100 ms, healthy 18..36 V supply/alarm data, GPIO26 HIGH readback, and at
least 100 ms of measured stationary position with current below0.5A. HAT motion
requires mode1 and a per-boot GPIO or UART timer stop proof, followed by a disabled,
verified hold before enabling serial output. Register readback and actual GPIO
stop authority are distinct checks.

Every firmware output-enable path, including StrokeEngine, goes through the
guard. Fault/disarm and output enabling share a lock. A separate hardware timer
asserts ENA HIGH and invokes the qualified UART fallback if the safety task
misses its34ms deadline. Serial disable is credited only to a proven GPIO path
or actual fresh register1=0 readback; GPIO HIGH alone is insufficient. The sole
ordinary UART owner also requests and verifies mode1/output bit0=0 when it owns
the bus; it refuses to compete with another master.

The initial conservative policy bounds current to 2.2 A (not a motor rating), loaded contact to 200 ms, and actual homing speed
to 30 mm/s. Only two explicitly sequenced homing contacts are allowed. Homing and
retreat use 25 mm/s. After the two contacts it learns physical encoder boundaries;
normal operation enforces 6 mm margins plus conservative velocity projection over
the telemetry/stop allowance. Unexpected stationary load trips within 50 ms.
High-speed stopping dynamics require separate physical validation; this policy
can conservatively reject fast travel before a nominal trajectory reaches an end.

The homing speed limit uses an encoder window spanning at least 60 ms and three
distinct samples. Individual UART completion intervals vary with reply length
and scheduler timing; they must not turn a steady 25 mm/s traverse into a false
overspeed. Instantaneous estimates remain conservative inputs to bounds and
stopped/contact checks. `motor.guardFault` and USB fault logs freeze the last
accepted sample, interval and both speed estimates at a live fault. A fault
restored from NVS can lack that in-memory sample detail.

On the classic board, a stale shared-bus trip also freezes the UART reader's
progress. The stopped fault reporter prints `RAD_GUARD_RX`. Its uptime fields
`tripAt`, `pollAt`, `byteAt` and `publishAt` give the monitor's fault time,
the reader's last loop entry, its latest software byte read and its most
recent snapshot publication, in milliseconds. `bytesSinceSample` and
`crcSinceSample` count decoded bytes and CRC rejections since the most recent
accepted telemetry frame. The counters are sampled during draining and at
publication. Physical byte arrival and UART hardware overruns require
separate measurements.

Each commanded homing approach and retreat also starts an encoder-progress
watchdog. Under-threshold current cannot hide a stalled axis: absent directional
progress of 0.25 mm trips within 100 ms. Only one contact-qualified retreat marker
can grant a new 100 ms grace period, with an absolute 200 ms no-progress cap.
Loaded contact retains its separate 200 ms limit. Oscillation cannot renew the
progress clock; stopped-reference capture starts before this motion clock.
The HAT's second pass starts directly from the first retreated zero, so the
whole uncalibrated traverse is watched. The final parking move uses the normal
guard with both measured boundaries. Concurrent cached telemetry snapshots are
ordered by sequence; an older snapshot cannot rewind or refresh the guard.

Faults persist in NVS, including an interrupted armed run. A remembered HAT makes
later boot failures fail closed rather than selecting ADC homing. Faults show on
the display/LED, USB and BLE. A reviewed reset requires fresh stopped-motor proof
and never arms automatically. `target.guardPrepare` prepares the serial hold and
RAM limits while outputs stay disabled; it is distinct from clearing a fault
or enabling motion. None of these operations claims physical power removal.

## Runtime helpers and units

- `getMotorPositionMm()` uses fresh measured feedback after homing establishes
  encoder polarity and a stopped home reference. Otherwise it returns the
  existing command-counter estimate; `motorPositionUsesRs485()` exposes the
  choice. The serial motion adapter also uses measured position for completion;
  its requested/acknowledged targets remain separate from physical position.
- `readMotorCurrentAmps(float&)` and `readMotorVoltageVolts(float&)` return false
  when fresh physical measurements are unavailable. They never invent a voltage
  from an ADC current input or relabel ADC values as amps.
- AIM position is 32768 encoder counts per revolution, independent of the
  configured 800 STEP/DIR pulses per revolution. Conversion uses the configured
  pulley travel, learns direction from a homing traverse, and preserves Native
  and StrokeEngine coordinate frames without changing the motor's absolute
  encoder. An outage invalidates the reference even if it occurred between
  telemetry consumers' reads; another home is needed to restore measured position.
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

Homing selects RS-485 current when the HAT is detected. Its separate
`Config::Hat::sensorlessCurrentLimitAmps` is initially 1.5 A; the legacy threshold
is six ADC percentage points and is not interchangeable. Contact requires three
distinct loaded samples over at least 30 ms with less than 0.25 mm encoder travel.
At the backed-off zero, homing waits for at least three fresh encoder readings
spanning 60 ms with less than half a native step of shaft movement before
recording the physical origin. Stroke and Depth use this origin. A failed
final zero reference requires a new home.

Homing requires samples no older than 100 ms, supply at least 18 V, and no fatal
alarm (AIM battery warning `0x10` is permitted). Lost feedback stops pulses and
disables output, including during retreat and final reposition. The independent
guard still enforces the two deliberate contacts and their current/duration limits.

**The amp threshold, stop dynamics and physical homing behavior require validation
on the actual fixture before merge.** Native tests establish parsing and math,
not safe physical contact. A previously detected/required HAT losing feedback
latches the motion interlock rather than resuming from a position estimate.

Each homing request owns a generation ticket captured before task creation or
blocking preparation. Stop/disarm cancels that ticket and asserts disabled output
before flushing queued homing commands. Delayed work must still own its ticket
when arming, enabling, submitting a move, publishing a reference or completing a
pass. The second pass inherits the same ticket. A completed home returns to the
menu; selecting an operating mode requires a new user action. This cancellation
contract covers homing. Normal-mode task creation captures the control revision;
stale startup/fault events cannot adopt a newer Home request's revision.

## Inspecting the running ESP32

The existing USB input reader accepts the read-only `hat` command on every track.
Its `RAD_HAT` JSON record reports detection, freshness, passive mode, baud, sample
age, position source and fresh measurements. It does not reset or move the motor.

### Shaft feedback timing

When the guard's telemetry snapshot is more than 100 ms old, the firmware opens a
stall record. The 100 ms is a reporting threshold only. The guard's freshness and
stop limits do not change. All times use the controller's `millis()` clock.

The record lists how long ago each stage of the feedback path last happened:

1. the HAT reader task ran (`loop`)
2. it took bytes from the UART driver (`uart`)
3. it decoded the other master's request or sent its own (`request`)
4. it accepted a CRC-valid reply (`frame`)
5. it published the sample to the guard (`publish`)

It also records the longest reader-loop gap during the stall and the reader's
last reported position in its loop. From the guard task on the other core it
samples what the reader's core is running: the reader, the idle task, or another
task, which is named. It also records the most bytes the reader drained in one
pass. The most upstream stage that stopped is reported as the `finding`:

- `reader-preempted`, `reader-blocked` or `reader-busy`: the reader stopped,
  while its core ran another task, sat idle, or kept running the reader.
- `no-uart-bytes`: the reader ran but the UART driver delivered nothing.
- `no-requests` or `no-replies`: bytes arrived, but no request decoded, or no
  reply was accepted.
- `not-published`: replies were accepted, but the guard's snapshot did not change.
- `guard-only`: every reader stage was fresh.

The firmware writes one `RAD_FEEDBACK {json}` line on USB serial for each stall
when it ends, at most one a second. When the guard faults (a refusal), it writes
the stall that was open at that moment, then again when that stall ends. Only the
first refusal of a boot is kept. The read-only `feedback` command prints the
latest stall and the refusal. Each line also gives the longest gap since boot for
every stage, with the time it ended (`longest`). The `last` object gives the last
time homing finished, MQTT started and connected, a pairing-status round started,
and a BLE central connected. The pull-request harness drops these lines from its
redacted log, so read them from a raw serial capture.

RAD BLE exposes read-only `motor.guard`, `motor.guardControl`, `motor.hat`, `motor.currentAmps` (A) and
`motor.voltageVolts` (V) resources. The Analog surface also includes explicitly
named amp/volt fields, and Motion reports `positionSource`. Existing
`analog.motorCurrent` and `analog.motorCurrentFiltered` retain their ADC units.
Absent/stale amp or volt reads return `unavailable`; detailed HAT diagnostics omit
stale measurements. The MQTT state schema is unchanged and uses the position
helper for its existing numeric position field.

`motor.drive` reports the selected backend and trajectory state;
`motor.serial` separates queued/acknowledged targets and raw vendor reply words;
`motor.serialTx` counts actual accepted UART control writes;
`motor.driveSafety` distinguishes GPIO and UART timer proofs and verified limits;
`motor.serialProbe` reports the GPIO commissioning result. The separate
`motor.serialTimerProbe` and `motor.serialEmergency` use3 and5 read-only pages,
respectively, selected by integer `page`. Match their procedure identities and
bracket terminal evidence with unchanged summary pages. Raw microsecond timer
values have their own clock domain; `nowUs`/`capturedAtMs` provide a paired capture.
None of these
read-only resources arms or resets anything.

## Verification

Run native suites `test_ossm_hat`, `test_motor_feedback`, `test_motor_guard`,
`test_homing_logic`, `test_homing_session`, `test_ossm_hat_position`,
`test_serial_axis`, `test_serial_interlock_probe`, `test_hat_emergency`,
`test_serial_timer_probe`, `test_serial_stop_diagnostics` and `test_state_json`.
They cover independent fixed protocol vectors, leading zeroes,
CRC errors, incomplete and mismatched replies, other masters, noise recovery,
freshness/continuity, encoder rollover, polarity, frame conversion and contact
qualification. Build both staging and production hardware variants through the
normal PR workflow. Required Test Rig evidence must identify the exact enrolled
board, show the PC guard remaining healthy, and compare the ESP32's `hat`/BLE readings
with independently observed position/current/voltage/alarm while recording the motor and
remote. Record absence/disconnect behavior separately; do not claim a passing
motion demonstration if any safety preflight is unavailable.

An explicitly authorized manual run using the onboard-guard inspection profile
with the PC master paused is supplemental evidence. Label its firmware commit,
guard mode, actual result and recording timebase separately; it cannot satisfy
the required Test Rig checks. A failed or incomplete home is not a normal-operation
demonstration. Keep a fault latched and halt further motion when contact or stop
behavior needs review.

## Force Limit and Warm Up Mode

A machine whose HAT answers can limit how hard it pushes. The setting is a
percentage, `settings.force`: 100 is off, and 0 to 99 set a ceiling on the
current the HAT reads from the drive (AIM register 0x0F). A board without a
HAT, or with `hat off`, ignores the setting and does not offer Warm Up Mode.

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
speed. The ceiling runs from
`Config::Hat::forceLimitMinimumAmps` (0.03 A) at 0 % to
`forceLimitMaximumAmps` (2.8 A, the stalled reading) with the square of the
setting, so the percentage is roughly the share of the motor's strongest
standstill push. The push itself has not been measured with a force gauge;
the percentage is not newtons.

`services/forceLimit` takes a reading every 5 ms (a timer callback; no task of
its own) and enforces the ceiling in one of two ways.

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
`(0.0468 x (cap % - 6.3))^2` A of supply current, and a free carriage needs
about `4.3 + 0.112 x mm/s + 0.0027 x mm/s2` percent to follow its command.
`drive_cap::Model` holds those numbers; they scale with the supply voltage.

Three caps:

- **Pressing.** The cap whose stalled current is 80 % of the Force Limit's
  ceiling. Used while the carriage is held: the command is more than
  1.5 mm + 30 ms of travel ahead of the encoder and the encoder is moving at
  less than a quarter of the commanded speed, on two readings in a row.
- **Running.** The larger of the pressing cap and what the move in progress
  needs (its top speed and acceleration, from the ramp generator and the step
  counter, kept for 1.5 s, plus 2 %). Without it a low limit would stop the
  motor from following a fast pattern at all.
- **Retracting.** The drive's own value, once the command is on its way back
  and has passed the carriage by 0.25 mm, so the drive is pulling back and no
  longer closing up on what held it. A pattern
  faster than 150 mm/s keeps its running cap, because the cap cannot be
  switched twice per stroke at that pace.

What the user sees:

- **A held carriage waits.** When the command gets 3 mm ahead of a held
  carriage the mode stops feeding steps and waits for as long as the rest of
  that stroke and its return would have taken (`drive_cap::holdMilliseconds`,
  at most 10 s), then carries on with the retraction. The servo keeps pushing
  at the pressing cap meanwhile. Nothing is retracted early.
- **The speed is the user's.** The cap never changes the speed setting.
- **A drawn or saved pattern** is a timed stream and cannot wait; it brakes
  (reason `force_limit`) only when the stream is 30 mm ahead of the carriage.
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

Limits of this method. The first contact is made at the running cap, and the
cap drops to the pressing value only after two readings (about 50 ms) show
the carriage held, so a fast stroke meets an obstacle harder than a slow one.
Each cap write takes the bus for one telemetry slot. A cap write that the
drive does not confirm three times in a row switches this method off until
the next restart, and the method below takes over. `motion.forceLimit`
(RAD BLE) reports `inMotor`, `capPercent`, `ownCapPercent`, `pressing`,
`lagMm`, `holds`, `capWrites` and `capFailures`.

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

Contact at speed is bounded less well than a slow contact. The cap has to
cover the pattern's speed until the encoder shows the carriage stopped, which
takes two readings and a write, so the first tenth of a second of each
contact is pushed at the running cap. Against the rigid stop, 30 % limit
(ceiling 0.28 A), Stroke Engine, 59 mm strokes:

| Speed | Arrives at | Peak supply current | Then holds at |
| --- | --- | --- | --- |
| 5 % | 52 mm/s | 0.22 A | 0.22 A |
| 10 % | 103 mm/s | 0.37 A | 0.23 A |
| 15 % | 150 mm/s | 0.8 to 1.0 A | 0.24 A |
| 20 % | 200 mm/s | 1.5 to 1.8 A | 0.24 A |

Every stroke retracted fully at every speed, and back at 5 % the contacts
returned to 0.22 A.

Above 20 % the limit does not act at all on a contact near the end of the
stroke. The same machine, 30 % limit, 83 mm strokes with the stop 22 mm
before the end of the stroke, 2026-12-08:

| Speed | Arrives at | Peak supply current seen | Hold recognised |
| --- | --- | --- | --- |
| 10 % | 100 mm/s | 0.29 to 0.35 A | yes, holds 0.22 A |
| 20 % | 200 mm/s | 1.5 A for 0.2 s | yes |
| 40 % | 400 mm/s | 2.1 to 4.3 A | no |
| 60 % | 590 mm/s | 2.0 to 4.6 A | no |
| 80 % | 750 mm/s | 1.4 to 2.9 A | no |
| 100 % | 811 mm/s | 0.6 to 2.3 A | no |

From 40 % the pattern has turned round before two readings can show a
stopped carriage (the contact lasts 20 to 170 ms), so the cap stays at the
drive's own value and the current is bounded only by that. The carriage is
also still moving at 95 to 155 mm/s while it presses into whatever gives, an
unanchored machine in this case, which the detector does not count as
stopped. At 60 % and above the contact is shorter than one reading, so the
peaks in the table are what a 34 to 43 Hz reading happened to catch, not the
true peak. The first slow contact after fast running also peaked 2.5 A: the
cap follows the recent top speed of the pattern and had not come down yet.
No alarm at any speed, and the machine homed afterwards. Not yet run on a
machine: a stop in the middle of a fast stroke, contact in Simple
Penetration, and drawn and saved patterns.

The same run against a cushioned pad on the wall (83 mm of travel, the pad's
face 70.7 mm out, 2026-12-08) shows what the servo was allowed at each
contact. The servo held every cap it was given: 29 of 30 once-a-second reads
of the register matched the last write, the other was read while a write was
on its way, and with the rod stopped the output stayed at the cap (19.5 %
against a 20 % cap). What changes with speed is the cap the firmware has
asked for when the rod arrives:

| Speed | Arrives at | Cap in force on arrival | Into the pad | Peak supply current |
| --- | --- | --- | --- | --- |
| 10 % | 103 mm/s | 20 to 22 % | 0 mm | 0.35 to 0.46 A, then held for 0.5 to 1 s |
| 20 % | 200 mm/s | 34 to 36 % | 3 mm | 1.35 to 1.66 A, cap lowered to 17 % |
| 40 % | 397 mm/s | 56 % (the servo's own) | 11 to 12 mm | 3.3 to 3.9 A |
| 60 % | 580 mm/s | 56 % | 11 mm | 2.6 to 3.8 A |
| 80 % | 725 mm/s | 56 % | 10 mm | 2.1 to 3.0 A |
| 100 % | 808 mm/s | 56 % | 9 mm | 2.2 to 2.6 A |

The firmware raises the running cap with the pattern's speed and
acceleration, and from 40 % speed on this machine it is at the servo's own
56 %. A rod that arrives that fast arrives with the servo's own output, and
the Force Limit's value is not in force until a hold is recognised. The
first 10 % stroke after the 100 % section pressed at 4.0 A for the same
reason: the cap was still at the recent top speed's value.

#### Bench experiment: a cap that does not rise with speed

The rising cap rests on a measurement at a 12 % cap, where the rod topped out
near 75 mm/s. A bench build that keeps the cap at the pressing value at every
speed (not in this firmware) shows that this holds only for a low cap. Same
machine, same day, free travel over 56 mm:

| Force Limit | Cap | Rod speed reached at a 10, 20, 40 and 100 % setting |
| --- | --- | --- |
| 30 % | 17 % | 102, 200, 390 and 807 mm/s, full strokes |
| 20 % | 14 % | 103, 199, 403 and 807 mm/s, full strokes |
| 10 % | 11 % | 55 to 65 mm/s outwards at 10 and 20 %, strokes cut short and uneven above |

With the cap flat at 17 % the servo's output reading still went to 98 % at
speed, so the register does not limit what that reading shows. Against the
padded wall, the same pattern as the table above:

| Speed | Arrives at | Peak supply current, rising cap | Peak supply current, flat cap | Into the pad, flat cap |
| --- | --- | --- | --- | --- |
| 10 % | 103 mm/s | 0.35 to 0.46 A | 0.24 A | 0 mm |
| 20 % | 200 mm/s | 1.35 to 1.66 A | 0.24 A | 0 mm |
| 40 % | 398 mm/s | 3.3 to 3.9 A | 0.26 to 0.31 A | 0 to 1 mm |
| 60 % | 584 mm/s | 2.6 to 3.8 A | 0.34 to 0.67 A | 1 to 3 mm |
| 80 % | 806 mm/s | 2.1 to 3.0 A | 0.65 to 0.85 A | 3 to 5 mm |
| 100 % | 808 mm/s | 2.2 to 2.6 A | 0.76 to 0.87 A | 4 to 5 mm |

The flat-cap peaks from 60 % up are what free travel draws at those speeds
(0.38, 0.80 and 0.87 A with no wall), so the contact itself adds little. No
alarm, and the machine homed afterwards. Two things to settle before this
could replace the rising cap: the cap value followed the supply voltage
reading by reading (13 to 17 %), which cost 196 writes in 48 s, 7 of them
unconfirmed, and slowed the readings to 31 a second; and at a 20 % limit two
free strokes were taken for holds.

### By the current reading: retract early

Used everywhere else: a bus shared with another master (the HAT is
receive-only), a drive in serial control, the ALT board, or a cap that cannot
be written (`lib/OSSMLogic/src/force_limit_logic.h`):

- **Retract early.** Three consecutive readings above the ceiling while the
  carriage is extending end that stroke. The mode brakes within 40 ms without
  losing steps (a millimetre or two at warm-up speeds; no harder than a
  pattern's own turn-around at high speed) and carries on with its next
  stroke, the retraction. Simple Penetration and Stroke Engine turn around.
  A streamed position stops where it is and takes no deeper point until the
  stream asks for a retraction of at least 1 mm; it then follows the stream
  again, and the next push is free to go in (`streaming_logic::ExtensionHold`).
  Without that hold a stream that keeps asking for depth would go back into
  the load each time the limiter re-arms. A drawn or saved pattern still
  brakes as it does on Stop, with the reason `force_limit` (a timed drawing
  has no stroke to end early yet).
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
- **A fast pattern under a low ceiling has short strokes.** The reading
  follows power, so a bare carriage at 850 mm/s reads 0.5 A, above every
  ceiling below about 40 %. Each extension is then cut as soon as it gets
  fast. Raising the ceiling or lowering the speed is the user's choice.

If the readings stop while a ceiling is set, the speed is held at zero until
they return: a ceiling that cannot be measured is treated as reached. That is
the only case in which the limit changes the speed.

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
| `set:force:<0-100>` | Set the ceiling in any play mode; 100 switches it off. Send it after entering the mode. Unlike the other settings it does not take motion ownership or brake a running drawn pattern. |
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
