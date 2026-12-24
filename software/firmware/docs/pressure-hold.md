# Constant-pressure hold and grind (OSSM HAT)

A mode that finds a body, presses against it with a set pressure, and holds
that pressure steady, pulsing or as a slow wave. The pressure is the 57AIM30's
output cap (register 0x18), not a distance: the target goes a few millimetres
past the contact point and the servo presses with what the cap allows. Rules:
`lib/OSSMLogic/src/pressure_hold_logic.h` (native tests in
`test/test_pressure_hold`); firmware: `src/ossm/pressure_hold/`.

Menu › **Pressure Hold** (under Stiffness, on a machine with an OSSM HAT).
Bluetooth: `go:pressureHold`. It works only where this board is the RS-485
bus's one master and the drive runs on STEP/DIR (where the Force Limit writes
0x18); elsewhere the page says so and goes back to the menu.

Release images leave this mode out until its test list below has passed with a
person at the machine (`ossm-hat.md`, "Features that wait for a test with a
person").

## Controls

| Control | Wired remote | Bluetooth | What it does |
| --- | --- | --- | --- |
| Pressure | the speed knob | `set:speed` | 0 retracts and waits. 1-100: the cap from 8 % (`floor`, just over the 6.3 % at which a held carriage presses at all) to 30 % (`top`) of output at 19.2 V, scaled by the settled supply. The thermal guard scales the part above the floor |
| Past | encoder (button selects) | `set:depth` | how far past the contact point the target goes, 0-20 mm (`maxPast`); default 25 = 5 mm |
| Motion | encoder | `set:sensation` | 45-55: steady. Below 45: pulse (a square with soft edges), 0.25 Hz at 44 up to 2 Hz at 0. Above 55: wave (the grind, a slow cosine), 0.1 Hz at 56 up to 1 Hz at 100 |
| Swing | encoder | `set:stroke` | how far a pulse or wave dips: the share of the pressure above the floor, 0-100 % |
| Release | double press | `pressure release` (USB, dev) | retracts and waits; a second one approaches again |
| Stop | long press | `go:menu` | retracts, then the menu (a second long press while it retracts leaves at once) |

The knob must be at zero to start, as in every play mode (preflight).

## How it works

1. **Approach.** The cap goes to 20 % (`approachCap`; 12 % fell 6 mm behind
   in free travel on the first bench run); nothing moves until the
   drive confirms it (`capInForce`). The carriage moves out at 15 mm/s
   (`approachMmS`) towards the end of travel less the 6 mm keepout.
2. **Contact.** Three new readings in a row (`contactReadings`) that show
   contact, ignoring the first 300 ms: the Force Limit's hold detection says
   held, or the carriage trails its command by more than 1.5 mm plus 30 ms of
   travel (times the Stiffness lag scale; `contactLag`) while the drive's own
   speed reading is under 40 % of the approach speed (a carriage that trails
   but still moves has met nothing), or the force reading
   reaches 40 on the Force Limit's scale (`contactForce`). The carriage stops;
   the measured position is the contact point.
   A hold that sits at its target with lag under 0.3 mm and force under 5 for
   1.5 s pressed on nothing: `PRESSURE,falseContact` and the approach goes on
   from there (at most 3 times an approach).
3. **Press and hold.** The cap goes to the pressure (modulated), and the target
   to the contact point plus Past, at 10 mm/s. The servo cannot reach it and
   presses at the cap.
4. **The 3 s stall.** With 0x18's units digit 0 the drive halves its output
   after 3 s of stall: it rewrites 0x18 to half by itself (560 to 280 on Test
   Rig Thailand, 2026-12-11), and gives it back when the cap is written or the
   carriage moves. The Force Limit already writes the cap again once a full
   read (once a second) shows the halved value, so without anything else the
   force dips for up to a second every few seconds. The stall keeper avoids
   that dip; which one works is a bench result (test 4):
   - `rewrite` (default): the same cap is written again every 2.4 s
     (`rewriteMs`), with no motion (`requestOssmHatOutputCapRewrite`).
   - `relief`: every 2.4 s (`reliefEveryMs`) the target goes 1 mm behind the
     contact point for 250 ms (`reliefForMs`), so the carriage moves.
   - `dither`: the target swings ±0.8 mm at 1 Hz around the hold target.
   - `none`: nothing, to measure the halving.
5. **Retract.** To the contact point less 8 mm (`backOff`) at 30 mm/s, the
   cap at the approach level first, on: the knob at zero, a release, lost
   telemetry (no new reading for 300 ms, `staleMs`; then the knob has to go
   to zero before it presses again), the drive guard (too hot or an alarm:
   retract, then the cool-down or error page), no contact by the end of travel,
   and a long press or menu request.

**Every way out drops the cap to the least** (register 50, 5 %, under the
6.3 % that presses at all) before anything else, emergency stop included: a
57AIM30 left pressing goes on pressing whatever the enable pin says
(`ossm-hat.md`, "A servo left pressing on a stop"). The cap stays there in the
menu. The next play mode hands it back to the Force Limit, which raises it
only once the carriage is not held, and homing puts the servo's own cap back
first (`forceLimit::releaseDriveCap`).

## How it writes the drive

Only register 0x18, to RAM, units digit 0, never above the servo's own value,
through the Force Limit's cap writer (`forceLimit::setPressureCapPercent`):
the same path, NVS record and restore on homing as the Force Limit and Warm
Up Mode. Not through a drive tuning session (`driveTuning`), on purpose: a
session's restore on Stop raises 0x18 to the drive's own value at once, which
would push a held carriage at full output into whatever it is pressing. The
Force Limit's writer never raises the cap while the carriage is held. The
Stiffness setting still applies (its gains, through the tuning layer, once
the carriage rests), and the hold's contact allowance grows with its lag
scale. The Force Limit setting is off in this mode; the hold sets the cap.

## What to see

- Wired remote: the page shows the phase ("Finding contact...", "Holding
  52mm", "pulse 52mm ~" during a relief), Pressure and the force reading in
  percent, and Past, Motion and Swing with `>` on the one the encoder sets.
  The drive guard's notices take the header.
- BLE: `motion.pressureHold` (phase, last retraction, keeper, cap asked for
  and held, contact point, force, halved, hold time), and the usual
  `motion.forceLimit` and `motor.health`.
- USB serial: `pressure` prints `RAD_PRESSURE {...}`; `pressure stream <hz>`
  prints
  `PRESSURE,<ms>,<phase>,<pressure>,<capPercent>,<capRegister>,<capKnown>,<force>,<lagMm>,<commandedMm>,<measuredMm>,<contactMm>,<targetMm>,<relief|->,<halved>,<holdMs>`.
  Event lines: `PRESSURE,session,...`, `PRESSURE,approach,...`,
  `PRESSURE,contact,cause=...,at=...`, `PRESSURE,holding,...`,
  `PRESSURE,retract,reason=...`, `PRESSURE,noContact,...`,
  `PRESSURE,halved,...`.
- Development builds also take: `pressure enter` (from the menu, as the
  wired remote's press), `pressure knob <0-100>` / `pressure knob off`
  (replaces the knob), `pressure past|motion|swing <0-100>`,
  `pressure release`, `pressure leave` (as `go:menu`),
  `pressure keeper rewrite|relief|dither|none`, and `pressure set <name>
  <value>` for `approachCap`, `approachMmS`, `contactLag`, `contactForce`,
  `contactReadings`, `floor`, `top`, `maxPast`, `backOff`, `rewriteMs`,
  `reliefEveryMs`, `reliefForMs`, `reliefMm`, `ditherMm`, `ditherHz`,
  `staleMs`, `capUpdateMs` (RAM only, back to the defaults at restart).

## Not measured yet

Every number above is a named constant in `pressure_hold::Config`. The approach
cap and speed, the contact thresholds, the pressure range (floor 8 %, top 30 %:
about 0.01 to 1.2 A of held supply current by `drive_cap::heldAmps`), the
stall keeper and its timing, and the retract margin all wait for the bench.
The force reading's own constants are not measured either
(`force-reading.md`), so the contact threshold on it is a guess; the lag test
is the one the Force Limit's hold detection already uses on the rig.

## Bench checklist

Run on a development build (`pio run -e development -t buildprog`, the only
build this needs) with an OSSM HAT on a bus it owns, the drive in STEP/DIR,
the USB serial log kept with host timestamps, and a Bluetooth central for
`set:speed` as in `stiffness.md` where the knob is not used (every test
below can use `pressure knob <n>` instead). Each test runs from a script:
send the commands, collect the lines named, apply the pass rule. Before and
after the run send `pressure`, `driveconfig`, `force` and `guard`, and keep
the replies. Use `pressure stream 20` and `force stream 20` throughout.
Leave `stiffness 100` unless a test says otherwise.

A body for the rod to meet: a padded stop or a hand-held force gauge fixed in
the rod's path at about half the stroke. Tests 3 and 5 need a gauge that
reads newtons; the rest need only something to press on. Measure the
gauge's face position from home once (`driveconfig` with the rod touching
it by hand, or the stroke readout).

1. **Entry, refusal and nothing at full output.**
   Steps: in the menu, `pressure enter`; `pressure`; then `pressure leave`.
   With a knob not at zero, `pressure enter` again (preflight page, `screen`
   capture); knob to zero. Then `hat off`, reset, home, `pressure enter`;
   afterwards `hat auto` and reset.
   Pass: `RAD_PRESSURE_ENTER ok`, state `pressureHold.idle`, `phase:"waiting"`,
   `capRegister` 200 at 19.2 V (scaled by supply), `capKnown` equal within
   200 ms, `capInForce:true`. Preflight waits for the knob. With `hat off`:
   `PRESSURE,unavailable`, the page says so and the menu is back within 3 s;
   no 0x18 write (`force` `capWrites` unchanged).

2. **Free travel finds nothing.**
   Setup: nothing in the rod's path.
   Steps: `pressure enter`, `pressure knob 30`, wait for
   `PRESSURE,noContact`; `pressure knob 0`. Repeat at `stiffness 0` and
   `stiffness 100`.
   Log: the highest `lagMm` and `force` during `approach`.
   Pass: no `PRESSURE,contact`; `noContact` within 1 mm of stroke − 6 mm;
   `PRESSURE,retract,reason=noContact`; the page asks for the knob at 0 and
   nothing moves until it has been. Highest free `lagMm` stays under 1.5 mm
   (stock) / 1.5 × lag scale (soft), and `force` under 40: record both, they
   set `contactLag` and `contactForce`.

3. **Contact, and held force against the setting.**
   Setup: the gauge in the path; `pressure past 25` (5 mm), motion 50.
   Steps: for knob 10, 25, 50, 75, 100: `pressure knob <n>`, hold 5 s, read
   the gauge, `pressure knob 0`, wait for `waiting`.
   Log: `PRESSURE,contact` (cause, at), gauge peak at contact and steady
   value, `capRegister`/`capKnown`, `force`, `FORCE,` lines.
   Pass: contact within 2 mm of the gauge face each time; the contact peak
   under the knob-10 steady force + 20 %; the steady force rises with the
   knob and is repeatable within 10 %; `capKnown == capRegister` while
   holding. Record newtons per knob step: they set `floor` and `top`.

4. **The 3 s halving and the stall keeper.**
   Setup: as test 3, knob 50, steady.
   Steps: `pressure keeper none`, hold 10 s with `driveconfig` every 0.5 s;
   knob 0. Then `pressure keeper rewrite`, `relief`, `dither`, each held
   20 s the same way.
   Log: 0x18 from `driveconfig`, gauge, `force`, `PRESSURE,halved`.
   Pass (none): 0x18 reads half the cap 3 to 3.5 s into the hold, or the gauge
   falls to about half (`PRESSURE,halved`); within about 1.2 s the cap is
   written back. This confirms the halving. Pass (each keeper): 0x18 never
   reads half, and the gauge stays within ±10 % of its 1 s value for 20 s.
   Choose the default from the keepers that pass: `rewrite` if it does (no
   motion), else `relief`. Note how a relief feels.

5. **Past contact.**
   Steps: knob 50; `pressure past 0`, `25`, `50`, `100`, 5 s each.
   Pass: `targetMm` = contact + 0 / 5 / 10 / 20 mm (clamped to stroke − 6);
   the held force is within 15 % across 25-100 (the cap sets it, not the
   distance). Past 0 may press less: record it.

6. **Pulse and wave.**
   Steps: knob 60, swing 50 and 100; motion 44, 20, 0 (pulse) and 56, 80,
   100 (wave), 10 s each.
   Log: `capRegister` from the stream with timestamps, gauge, `force`
   (`capFailures`), `feedback`.
   Pass: the cap swings between the pressure's value and the swing's floor at
   the expected rate (0.25 / 1.2 / 2 Hz pulse, 0.1 / 0.6 / 1 Hz wave, ±10 %);
   no more than one cap change per 100 ms; `capFailures` unchanged; telemetry
   rate (`feedback`) within 10 % of test 3's. The gauge follows the cap.

7. **Retraction on every path.** Hold at knob 50 before each:
   a. `pressure knob 0` (and the real knob): `PRESSURE,retract,reason=knobZero`
      within 100 ms; the carriage at contact − 8 mm; gauge near 0 within
      0.5 s.
   b. `pressure release`: `reason=release`, `phase:"released"`; a second
      `pressure release` approaches again.
   c. `pressure leave` (go:menu): `reason=stop` retract, then `menu.idle`
      within 1.5 s; `capKnown` 50 afterwards.
   d. Long press (wired remote, if fitted): as c, and the machine is unhomed.
   e. RAD BLE `target.emergencyStop`: the menu at once; `capKnown` 50 within
      200 ms; the gauge falls to near 0 within 0.5 s although the target is
      still past contact.
   f. Lost telemetry: `pressure set staleMs 5`: `reason=telemetry`, then the
      page waits for the knob at 0; `pressure set staleMs 300`.
   g. Guard: `guard sim temp 68` while holding: `capPercent` drops to about
      85 % of its part above the floor. `guard sim temp 82`:
      `reason=guard` retract, then `coolDown.idle`; `guard sim off`. Then
      `guard sim alarm 0x15`: `reason=guard` retract, then `error.idle` with
      the over-voltage message; reset.
   h. BLE speed as pressure (`set:speed:50` from a central, knob at 0), then
      drop the central's link: the speed eases to 0 within 3 s and
      `reason=knobZero` follows.

8. **Home after a hold.** After 7e, home from the menu.
   Pass: `driveconfig` 0x18 back at the drive's own (600 on the rig) before
   the first homing pass; homing succeeds (the resting press is unloaded).

9. **Timer and RAM.** Test 6 with a RADR linked.
   Pass: free RAM within 1 KB of PR 124's build; no esp_timer warnings;
   `DISPLAY_RATE` not under 20.
