# Belt tension test (OSSM HAT, wired remote)

**Status: experimental.** It has run on one OSSM so far, with a loose and with a
tight belt (December 2026). The thresholds in
`lib/OSSMLogic/src/belt_tension_logic.h` (`Tuning`) are still first guesses to be
checked with the procedure below.

The menu entry **Belt Tension** (under Get Help, shown when an OSSM HAT
answers) presses the carriage against the machine's rear hard stop at rising force
until the belt skips a tooth, and reports the belt's tension as the highest
force it held. Force is a share of the servo's own output cap (register 0x18):
100 % is everything the motor can push with. It then tells the user to
tighten the tension screw by 1/4, 1/2 or 3/4 turn (a quarter turn per 10 %
short of 100 %, at most 3/4; `tightenQuarters` in
`lib/OSSMLogic/src/belt_tension_logic.h`), or "Belt held full force" when it held
everything, and the user presses to try again. The next attempt picks up at
the cap that slipped instead of starting over, and assumes the advised turn
was made (logged as `turnsBefore`). Levels run from 50 % in 5 % steps
(Alex, 2026-12-14).

The page is headed "TENSION CHECK" and opens on "Rail will retract to test
belt tension". While it runs it shows the force being tested, a
progress bar over the attempt's levels, and the HAT current; no phase or
position lines.

When the machine is not homed, opening either tension test homes first and
then goes straight on into the test (not back to the menu).


Menu names (Alex, 2026-12-14): the HAT test is "Tension Check RS485" and
Tension Test Simple is "Tension Check analog" in the menu. "Belt Tension
Check RS485" is 132 px in the menu's bold font and the row clips at 114 px,
so "Belt" was dropped.

## How it works

- Needs a homed machine with an OSSM HAT, this board the bus's one master and
  the drive on STEP/DIR (the case where the Force Limit lowers register 0x18).
  On the ALT board it shows why and does nothing.
- Neither tension test runs while another master guards the bus (the Test Rig's
  PC guard): "Another device guards the motor." Such a guard allows one short
  touch of each stop, and both tests press for seconds.
- A test that stops says why in one sentence and, where there is one, the step
  to take. The motor guard's engineering reason goes to the log.
- The cap is written to the drive's RAM only, through the Force Limit's
  writer (`forceLimit::beginFixedCap` / `setFixedCap` / `endFixedCap`), in
  whole percents, units digit always 0 (no stall alarm). The servo's own cap
  is recorded first, as a play mode does, so a restart puts it back, and
  homing puts it back before it seeks.
- The cap is only raised with the carriage backed off the stop (free), never
  while it presses.
- The servo's encoder is on the motor. While the belt holds, the motor stops
  where the carriage meets the stop, plus a little belt stretch. When the belt
  skips, the motor turns on and the carriage does not, so the stop seems to
  move by a tooth (2 mm).
- Each attempt:
  1. Contact cap (18 %): one free 5 mm move learns the encoder's direction
     against the step counter (the first attempt only), then the carriage
     creeps towards the rear stop at 5 mm/s until the motor lags the command
     by 0.8 mm. Where the motor settles is the contact point.
  2. For each force level, from 50 % (or the level that slipped last time)
     in 5 % steps up to 100 %: back off 1 mm (Alex, 2026-12-14; was 3 mm), set the register cap to that
     share of the servo's own cap (`regCap` in the log), command
     3 mm past the contact at 10 mm/s, hold 300 ms, record how deep the motor
     got (`depthMm`) and the peak current. Back off clear, set the contact cap,
     touch the stop again (`shiftMm`: how far the stop seems to have moved).
  3. A slip is a stop that moved 1 mm or more (`shift`), a push 1.2 mm deeper
     than the level before (`jump`), or a push 6 mm past the stop (`runaway`,
     stopped at once).
- Tension = the highest force level held. 100 % means the belt held
  everything the motor can push with; a slip at the first level counts as
  one step under it.
- The adaptive turn advice below is still computed and logged
  (`adviceTurns`), but the screen shows the fixed quarter-turn rule above.
  It is a quarter turn at first. Once two attempts at different
  screw positions exist, it uses the slope between the newest two (tension
  points per turn), between 1/8 and 1 turn, rounded to 1/8. The slope is kept
  in NVS (`beltTension`/`slope100`) and blended with each new session's, so
  the next session on this machine starts from it. The relationship is not
  linear; the newest pair steers, so it adapts as the screw gets tighter.
- Leaving (long press, a remote's menu request, its link dropping) keeps the
  home unless the belt slipped in that session. An emergency stop still drops
  the home (Alex, 2026-12-14). Both tension tests work this way.
- After a slip the OSSM has to home again, because a skipped tooth moves the
  carriage against the motor's frame. It never does that by itself: a remote
  can fall asleep while somebody turns the tension screw. However the test
  ends, the OSSM stops, forgets its home and shows "Belt Slipped / Take your
  hands away. The rod moves when you click." (state `menu.beltSlipped`). A
  click on the OSSM's own button homes, with "Belt Slipped / Re-homing" on the
  screen. The page takes the menu's place until that homing is done: after a
  homing that somebody stopped it is there again, and holding the button does
  nothing.
- A push counts as slipped until the test has judged that the belt held. So a
  test that ends in the middle of a push, and Tension Test Simple without a
  decision or without a stop, ask for the click that homes too.
- Nothing that comes over Bluetooth starts that homing, not even a home
  command, and only a restart leaves the page. The released RADR asks for
  Stroke Engine up to four times each time it connects, and an OSSM that rests
  in its menu without a home would home for that. In the test itself a mode, a
  home command and an app's virtual button do nothing either.

## Screen while it runs

The screen has no header. It updates up to ten times a second from the
servo's readings, and every force on it is a percent of the servo's full
output (raw register values appear only in the log as `regCap`/`ownRegCap`):

```
Step 3/11 force 60%      level of this attempt
Pressing                 setting force / moving to stop / learning direction /
                         finding stop / pressing / backing off / checking for slip
2.31A  peak 2.40A        supply current now, and the peak in this phase
+0.42mm last 0.38        motor position past the stop, last level's depth
```

## Console records

Every line starts with `BELT_TENSION` (USB, 115200 baud, every build):

```
BELT_TENSION polarity steps=-400 counts=-16384 ratio=1.00
BELT_TENSION contact attempt=1 contactMm=3.12 stopSteps=1250 ownRegCap=56 polarity=1
BELT_TENSION level attempt=1 force=20 regCap=11 depthMm=0.21 shiftMm=0.02 peakA=1.10 volts=19.2 slip=none
...
BELT_TENSION level attempt=1 force=66 regCap=37 depthMm=0.47 shiftMm=2.03 peakA=2.31 volts=19.2 slip=shift
BELT_TENSION result attempt=1 turnsBefore=0.000 totalTurns=0.000 startForce=20 heldForce=64 slipForce=66 slip=shift below=0 ownRegCap=56 tension=64 heldA=2.10 volts=19.2 sessionSlope=nan storedSlope=nan adviceTurns=0.250
BELT_TENSION error "Rear stop not found"
```

`turnsBefore` is what the user dialled in before that attempt, `totalTurns`
the sum for the session. These lines are the data for learning the screw-turn
to tension relationship.

## Test procedure (real OSSM)

Use an OSSM with an OSSM HAT, nothing else on the RS-485 bus, the drive on
STEP/DIR (the usual setup; `hat` on the console shows `busMode` `stepdir`),
the wired remote, and a USB console open at 115200 baud with logging to a
file. Keep a hand near the power switch for the first runs.

1. **Entry and refusal.** Boot, let it home, open the menu. Belt Tension sits
   under Get Help. On a board with `hat off`, the entry is not listed.
   Expect: a long press on the intro page returns to the menu and the home is
   kept.
2. **Direction and contact.** Start the test (short press). Watch the first
   moves: a 5 mm move away from the rear stop and back, then a slow creep
   towards the rear stop. Expect a `polarity` line with `ratio` near 1.00 and
   a `contact` line. If the carriage creeps *away* from the rear stop, or the
   test says "Rear stop not found" or "Encoder scale wrong", long-press at
   once and send the log.
3. **False contacts.** Note `contactMm` across attempts. If the contact cap
   (18 %) is too weak to move the carriage, the creep stalls in free travel
   and the first pushes then go 3 mm deep with no slip. Look for `depthMm`
   close to 3.0 at the first levels. If you see that, the contact cap needs
   raising (`Tuning::contactPercent`).
4. **Stretch vs slip, tight belt.** With a belt you consider well tensioned,
   run once. Record each level's `depthMm` and `shiftMm`. Expected: `shiftMm`
   within about ±0.3 mm on every level, `depthMm` rising slowly, a result of
   100 % or close. If a level reports `slip=jump` without an audible skip
   and with `shiftMm` near 0, the jump threshold (1.2 mm) is too tight.
5. **Slip detection, loose belt.** Loosen the tension screw by about a turn.
   Run. Expected: an audible tooth skip and a `slip=shift` with `shiftMm`
   near 2.0 (or 4.0 for two teeth). The screen shows the tension and the
   advice. Send the log either way: whether the skip was heard at the level
   reported is the most useful single fact.
6. **Resume.** On the result page, tighten by the advised amount (or your own
   choice), dial in what you actually turned (one knob click = 1/8 turn,
   tightening positive), and press. Expected: the attempt touches the stop
   again and starts at the force that slipped, not at 20 %.
7. **Learning the curve.** Repeat step 6 in small steps (1/8 or 1/4 turn)
   until the belt holds the servo's own cap. Keep every result line. With the
   `turnsBefore` and `tension` columns these give the tension curve for this
   machine; please repeat on a second machine if you can.
8. **Exit and home.** Long-press on any page. Expected without a slip: back in
   the menu with the home kept. Expected after a slip: the rod stays where it
   is, the "Belt Slipped" page asks for a click, and the click homes. Do the
   same once by switching the remote off instead of the long press. Run Simple
   Penetration briefly to confirm the servo's own cap is back (full speed
   works, strokes are not cut short).
9. **Mid-push stop.** Start a run and long-press while it pushes. Expected:
   the motor stops (ENA high). On the next homing run the firmware frees a
   servo left pressing (`unloadRestingPress`); check the homing completes.

Values to tune from these runs: `contactPercent`, `startPercent`,
`stepPercent`, `pushMm`, `contactLagMm`, `slipShiftMm`, `slipJumpMm`,
`holdMs` in `belt_tension::Tuning`.

## Known limits

- The press at the servo's own cap is a full-force static push on the rear
  stop (about 5 A for 0.3 s on a 56 % servo at 19 V). The homing run only
  touches the stops at 1.2 A.
- Bluetooth: a remote's menu request (or its link dropping) ends the test,
  after a slip on the page that waits for a click. Modes, a home command and
  an app's virtual button are refused while the test runs. The test has no
  Bluetooth target.
- The servo halves its output after 3 s on a stall; each press holds 0.3 s
  after the command arrives, about 0.6 s in all.

## Tension Test Simple (any board, full torque)

"Tension Test Simple" sits under Get Help on every board, HAT or not. It
writes nothing to the drive, so the servo runs at its own full torque, and
nothing from the HAT steers it. It is a data run: the question is whether
the board's analog current (CSENSE) shows where the belt skips a tooth.

1. It homes if needed, parks 8 mm short of the rear stop (the stop as homing
   found it), moves to 5 mm short and reads the board current for 300 ms at
   rest (`baseline`).
2. It moves to 3 mm short of the stop estimate, then steps the command in
   0.1 mm increments until it decides (step 3), at most 20 mm past the
   estimate (safety limit; "No stop in 20mm" if nothing was found).
   Starting 3 mm short keeps the start free even if the estimate is off
   (homing's stop is where its current trip fired, so it can sit past the
   real stop by the servo's lag). After each step it waits 15 ms and
   averages the board current over 10 ms.
3. After each step it decides from the board current and the commanded
   position only (`lib/OSSMLogic/src/belt_scan_logic.h`):
   - contact: the first step at the homing limit (6.0 over idle);
   - slip: the current falls below 60 % of the peak it reached since
     contact, with the command still going in. A skipped tooth drops the
     belt's load at once; full-output noise on the bench dipped 12 % at most;
   - held (tension 100 %): the current has stopped rising and holds steady.
     The peak has not grown by more than 3 % over the last 1.0 mm of
     command, and no reading in that stretch fell below 80 % of it. The
     servo is at whatever full output it has and the belt holds it.
   The homing limit is the only absolute level; slip and held are shares of
   this machine's own current, so another board gain or motor changes the
   numbers but not the decision (Alex, 2026-12-14). The amps shown (`estA~`,
   "Slipped at ~x A") come from a one-board fit and are labels only; the
   tension estimate's 100 % is the plateau of this machine's last held run
   (NVS), the bench's 35.4 until a run has held. On the bench (scan 2) that was decided 1.8 mm after contact, at
     -0.8 mm, so the press stays well inside the drive's 3 s stall limit.
   It stops stepping at the first decision.
4. It backs off to 8 mm short, prints one line per step, and shows the
   result: "Slipped at ~x A" (the peak before the drop, the force the belt
   held) or "Held full torque". The HAT's own skip (its position jumping
   more than 0.5 mm ahead of the command between two steps, or its lag
   turning negative from 0.3 mm or more) is printed beside
   it as `hatSkipAtMm`, for validation only. Press to run again; hold to
   leave (after a slip in the session, a page asks for the click that homes).
   There is no screw-turn dial for now (Alex, 2026-12-14);
   `turnsBefore`/`totalTurns` log 0. The page is headed "TENSION CHECK", in the
   normal small font.
   Both tests' result screens share one layout: "Tension: N%", then
   "Tighten tension screw" and "1/4", "1/2" or "3/4 turn", or "Belt held
   full force".
5. A skipped tooth moves where the stop is to the motor, so after a slip
   the place the motor stopped at (the slip step's command) becomes the
   stop estimate for the next run, which again starts 3 mm short of it.
   `BELT_SCAN stop run= why=slip slipAtMm= oldShiftMm= newShiftMm=` logs
   the move, and `stopShiftMm=` on each start line says how far the
   estimate is past where homing found the stop. The 20 mm limit is per
   run only; the total shift over a session is not capped.

Without a decision the press can now run much longer (up to 20 mm); the drive halves its
output after 3 s of stall. Bench (2026-12-13, runs in test/test_belt_scan):
held runs decided 1.8 mm after contact; the first real skip (run 4, looser
belt) held 5.3 to 5.9 A, then the board current fell to 3.9 A and to idle
over two steps, called a slip at -0.2 mm, the same step the HAT saw.

```
BELT_SCAN turns run=2 turnsBefore=0.250 totalTurns=0.250
BELT_SCAN start run=2 baseline=3.10 baselineMax=3.30 hat=1 polarity=1 regCap=560 startMm=-3.00 endMm=4.00 stepMm=0.10 settleMs=15 sampleMs=10
BELT_SCAN step run=2 i=0 cmdMm=-3.00 rise=0.02 estA~=-1.08 analog=3.12 analogMax=3.40 hatMm=-3.002 lagMm=0.002 hatA=0.010 ms=31
...
BELT_SCAN end run=2 outcome=held contactMm=-2.60 slipAtMm=nan hatSkipAtMm=nan steps=19 peakRise=35.72 peakEstA~=5.90 peakAtMm=-1.30 ms=800
```

`rise` is the board current over the idle baseline in the firmware's units
(percent of the 12-bit ADC range, what sensorless homing compares with its
6.0 limit); `estA~` is a rough amps figure from a one-board fit against the
HAT's supply current (rise ~ 5.12 x A + 5.53), not a calibration. `analog`/
`analogMax` are the raw percent readings. `cmdMm` is relative to homing's
recorded stop, which is the commanded position at its current trip. `hatMm`, `lagMm` and `hatA` are the HAT's encoder
position (mm in the same frame as `cmdMm`), the servo's lag and its supply
current, logged for validation only; they are `nan` without a HAT. A skipped
tooth shows on the HAT as `lagMm` dropping by about 2 mm (one tooth) between
steps; compare that against the board current around it.

A run after a skip starts from the home's stop, which the skip moved by a
tooth: leave, click to home and enter again for a clean reference.

### Tension estimate

When Tension Test Simple calls a slip, it shows "Current Tension ~N%": the
force the belt held before it skipped, as a share of the force at which this
machine's belt last held the servo's full output (`belt_scan::tensionPercent`).
The board reads supply current, which grows with the square of the motor's
force at a stall, so N = 100 x sqrt(slip amps / full amps), amps from the
one-board fit above. 100 % is the plateau of a held run, stored in NVS
(`beltTension`/`fullRise100`, default rise 35.4 from four held bench runs)
and replaced by every held run. `BELT_SCAN result` logs it with the turns.

This rests on one slip (bench run 4, 2026-12-13: 5.7 A against a 5.8 A
plateau, read as 98 %) and on the square-law shape. Treat N as an ordering
of looser and tighter, not a calibrated figure, until slips at several
screw settings are logged.

## Belt slip during homing

Homing presses on both stops, so it is also where a loose belt shows first. Each
pass looks for a skipped tooth in two ways. How a pass finds its stop is
described in [ossm-hat.md](ossm-hat.md#homing-with-the-readings).

**By comparing two touches.** The first touch comes at 25 mm/s and is stopped a
moment late: on the bench (2026-12-13) the command ran 1.0 to 1.4 mm into the
stop at 4.9 to 9.5 A, more than a loose belt holds (3.4 to 5 A), and a belt that
skipped there still tripped the limit. So the pass backs off 3 mm, touches the
stop again at 5 mm/s and compares where the two touches stopped
(`HOMING_RETOUCH pass= shiftMm= skip=`). With the belt intact the slow touch
lands a little short of the first (6 passes: -0.1 to -0.3 mm; one read
+0.25 mm). A skipped tooth moves the stop by 2 mm, and those passes read +1.3
and +1.5 mm. More than 0.8 mm past the first is a skip. The second touch adds
about 1.5 s per pass, and a bench leaves it out.

**By the load falling before the limit.** A belt loose enough to skip below the
homing limit would skip for the whole pass. `belt_scan::HomingSlipWatch` follows
the servo's current with a HAT (limit 1.2 A) and the board's without (limit
6.0): the load climbs over 60 % of the limit, taking at least 0.25 mm of travel,
and falls back below 40 % of its peak. Twice within 10 mm, at least 1.2 mm
apart, is a slip (`HOMING_SLIP pass= why=drops fromMm= peak=`). A stiff rail
stays high instead of falling, and electrical noise jumps within a tenth of a
millimetre; neither counts. A skip below 60 % of the limit is still not caught.

Either way the pass homes on the furthest position the command reached (Alex,
2026-12-13), and homing ends on the "Belt Slipping" page instead of the menu. A
click opens Tension Test Simple; a hold goes to the menu, and so does going to the
menu on a remote. A remote's request for a mode does not leave the page: a remote
asks again right after homing, and the mode would start before anybody had read
it. **Neither has run on a slipping belt yet.**

### The trip

The seek reads the board's current sensor every millisecond, and stops when
three readings in a row are over the limit (6.0 over the level at rest). Before,
a board without a HAT had one reading per 50 to 60 ms and one with a HAT one per
35 to 55 ms, which at 25 mm/s is the overrun above. With a HAT both sensors look
and the first one stops the pass.

A reading is two conversions. The homing task runs above Bluetooth and Wi-Fi on
the same core, so every conversion keeps those waiting. With 16 of them, back to
back, one of some thirty homes printed a watchdog warning: the core had had no
idle moment for five seconds. The Test Rig compared both on 2026-12-23, with a
bench image that counts processor time:

| During a home | 16 conversions, back to back | 2 every millisecond |
| --- | --- | --- |
| The homing task's share of core 0 | 83 to 87 % | 45 to 48 % |
| Core 0 idle | 0 to 2 % | 19 to 44 % |
| Longest time without an idle moment | 4.5 s | 0.5 s |
| Slowest answer to an app over Bluetooth | 2.5 s | 0.4 s |
| Rod at rest after a stop over Bluetooth | 0.53 s (one try) | 0.09 to 0.20 s (six tries) |

So two conversions and the rest of the round still take almost half a
millisecond. Anything more in this loop comes off Bluetooth's time.

`stopMove()` ramps down behind the pulses already queued, so the command still
went on for 35 to 60 ms, 0.85 to 1.55 mm. The trip now stops hard:
`forceStopAndNewPosition(getCurrentPosition())` drops the queued pulses and
keeps the count of those already sent. What is left is the servo's own following
error, about 1 mm at 25 mm/s: it still runs the pulses it has received.

`HOMING_CONTACT pass= touch= why= by= cmdMm= stopMm= board= amps= freeBoard=
freeAmps= restBoard=` records every touch: which sensor saw it (`by`), where the
command stood then and where it stopped, the load at that moment, and the
highest load of the free travel before it. `board` and `freeBoard` count from
`restBoard`, what the board's sensor reads at rest: 45.6 to 46.0 % on the Test
Rig, which is what the published drawings of the boards from V2 on give, and
about 3 % on the board of the bench runs above. The line is printed once the
carriage has left the stop, so that writing it does not lengthen the contact.

## Power loss

A supply that cuts out while the motor presses the stop drops the current
just like a slipping belt. After a slip the analog check waits 500 ms and
reads the board's supply; under 10 V it stops with "The motor has no power."
and prints `BELT_SCAN slip was power loss`. Both tests' stop screens show a low
supply in place of any other reason.

## Homing speeds

Seek 25 mm/s, slow touch 5 mm/s, back-off, retreat and return 250 mm/s. Alex ran
the seek and the touch 20 % faster for a while (2026-12-15); the first contact
was then harder than a guarded bench allows, and it waits for a measurement of
the contact at both speeds. After the first stop every board, HAT or not,
returns fast to where the pass started before the second pass seeks; HAT boards
used to crawl the whole stroke at seek speed.

## No hard stop found (2026-12-16)

When either test's search runs out of distance without finding the rear
stop (RS485: `Rear stop not found`; analog: no stop within 20 mm), the
screen reads "No hard stop found." / "Check pulley screws" / "Tighten belt"
with Press: retry and Hold: exit. The RS485 test logs `BELT_TENSION nostop`.
