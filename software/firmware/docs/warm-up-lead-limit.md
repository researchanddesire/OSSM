# Warm Up Mode: lead limit

In Warm Up Mode (Stroke Engine with the Force Limit, OSSM HAT, STEP/DIR), the
STEP pulses may run at most a few millimetres ahead of where the encoder says
the carriage is. Before this, a body that slowed the carriage (without
stopping it dead) let the pulses run on: by the end of the stroke the servo
could owe tens of millimetres, and the moment the body moved, the carriage
made all of it up at once. That is the jerk and the "discontinuous" motion.

Release images slow nothing down until the test list below has passed with a
person at the machine (`ossm-hat.md`, "Features that wait for a test with a
person"). They measure the lead only while `lead stream` runs.

Code: `lib/OSSMLogic/src/lead_limit_logic.h` (the governor, native tests in
`test/test_lead_limit`), `src/services/leadLimit.*` (the firmware side and the
serial commands), the speed hook in `src/services/motorMotion.cpp`
(`setMotorLeadLimitHz`), and one call from the Force Limit's 5 ms reading
(`forceLimit.cpp`, `watch()`).

The lead is worked out in Warm Up Mode only. In every other mode the Force
Limit's reading asks `leadLimit::due()`, which is in instruction memory, and
leaves the rest alone: 2.3 KB of code that 200 times a second would have to be
read from flash again (`fast_code.h`).

## What it does

Every carriage reading (about 40 a second) gives the **lead**: commanded minus
measured position, along the way the command is going (the Force Limit's own
`lagMm`, taken at the reading's time). The command may lead by

    allowed = leadMm + (1 + margin) x free lead

`leadMm` (4 mm) plus what a free carriage trails anyway: the larger of the
trail at its measured speed (17 ms of travel with the drive's own gains;
`trail` is 0.03 s, and the Stiffness lag scale widens it for a softer drive)
and the **free lead learned** this session. A low cap or a soft drive can
leave a free carriage much further behind than the trail says: the first
bench run (2026-12-12, Warm Up at speed 15 %) had a free carriage 13 mm
behind, and the model alone governed it. So readings where the carriage
keeps up (at least 90 % of the pulse speed, not governed) are averaged over
0.5 s, and nothing is governed in the first 2.5 s of motion of each Warm Up
session, so there is something to learn from. `margin` (0.3) widens the
allowance in proportion to that free lead, so a fast pattern whose free
carriage trails 20 mm is not sitting on its limit (see "Bench, 2026-12-12"
below). Once the lead is within `engage` (1 mm) of the allowance, the running
move's pulse speed is eased towards

    carriage speed + gain x (allowed - lead)

(`gain` 10 per second), never below `floor` (0.5) of the carriage's own speed
or `creep` (1 mm/s), falling at most `fall` (4000 mm/s²) and rising at most
`rise` (1500 mm/s²), until it is back at the pattern's own speed. Governing
does not start right after the command turns round while the carriage is
still going the old way (at most `turn`, 600 ms): a capped carriage trails
far there with nothing in the way. So:

- A **free** carriage is never governed: it trails by 17 ms of travel, far
  short of the limit, on cruise and on steep ramps alike.
- A carriage that is **slowed** (a body that gives way) gets a command that
  moves with it, about `leadMm` ahead, instead of one that runs away from it.
- A carriage that **stops** gets a command that comes to rest about `leadMm`
  ahead. That is past the Force Limit's hold (3 mm, `PressTuning::holdLagMm`),
  so the stroke still ends there, waits and retracts with the pattern as
  before. `leadMm` cannot be set below 3.5 mm for that reason.
- When the body **moves away**, the carriage speeds up, and the command with
  it, at no more than `rise`, back to the pattern's speed. What the
  carriage makes up is at most the lead it was held at.

The Force Limit's cap is sized from the mode's own speed, not the held pulse
speed (`forceLimit.cpp`, `plannedSpeedMmS`): sized from the held speed, the
cap's running floor came down, the carriage slowed, and the pulses were held
slower still.

`settings.speed`, the knob and the Bluetooth speed are never changed: only the
running move's pulse rate is held lower, like the drive guard's speed ceiling.
The next move gets the pattern's speed back.

### Bench, 2026-12-12 (33912a5): the first law stopped free travel

Warm Up at 376 mm/s on a bare carriage, 11 minutes of `lead stream 20`
(PR 128). The capped carriage topped out far below the pattern's speed and
trailed 18 to 21 mm in free travel (32 to 47 mm just after each turn-round)
against an allowance of 22 mm, so it was governed 81 % of the time and the
limit dropped to the 0.1 mm/s creep 697 times. At 0.1 mm/s the pulse engine
makes 2 steps a second and only takes a new speed at its next step, so a
raised limit waited up to 0.5 s while the carriage ran into the stopped
command, then lunged after it at up to 533 mm/s. The margin, the turn-round
excuse, the floor, the rate limits and the 1 mm/s creep replace that; in the
model of that run (`test_a_capped_warm_up_carriage_is_not_stopped_and_started`)
the command no longer drops below 20 mm/s in free travel.

Not covered: the moment of contact. The readings are 20 to 40 ms late and the
pulses slow at the move's own acceleration, so a carriage that stops dead at
speed sees the command run on by about speed x 50 ms plus its stopping
distance before it settles (about 8 mm at 100 mm/s in the model). That case is
the Force Limit's hold, which brakes at the machine's full acceleration.

Why carriage speed is in the formula: a gain on the lead alone strong enough
to follow a moving carriage hunted between creep and full speed in the model
(readings that late), and predicting the carriage from the pulses to stay off
free ramps hunted too. Following the measured carriage speed keeps the gain
at 10 per second, and the 1 mm engage threshold keeps free strokes out.

## Serial

All builds: `lead` prints `RAD_LEAD {...}` (state, last lead and limit, peak
lead and engagements since `lead reset`, tuning); `lead stream <hz>` prints
one line per reading while Warm Up Mode plays, at most 50 a second. In a release
image the lead is 0 unless the stream runs:

    LEAD,ms,sequence,governing,leadMm,allowedMm,limitMmS,commandedMmS,wantedMmS,carriageMmS,measuredMm,simCapPercent,freeLeadMm

Development builds (RAM only, back to the defaults at restart):

| Command | Effect |
| --- | --- |
| `lead on` / `lead off` | Governor on (default) / off. Off still reports the lead. |
| `lead mm <v>` | `leadMm`, 3.5 to 40 (default 4). |
| `lead gain <v>` | Per second, 2 to 40 (default 10). Higher follows tighter and hunts sooner. |
| `lead engage <v>` | mm of room left when governing starts (default 1). |
| `lead trail <v>` | Seconds of free trail per mm/s (default 0.03). |
| `lead creep <v>` | Slowest pulse speed, mm/s (default 1; much lower and a raised limit waits for the next step). |
| `lead margin <v>` | Extra allowance as a share of the free lead (default 0.3). |
| `lead floor <v>` | The governed speed never goes below this share of the carriage's speed (default 0.5). |
| `lead fall <v>` / `lead rise <v>` | How fast the governed speed may fall / rise, mm/s² (defaults 4000 / 1500). |
| `lead turn <ms>` | After a turn-round, no governing while the carriage still goes the old way, for at most this long (default 600). |
| `lead free <v>` | Share of the pulse speed at which a carriage counts as free, for learning (default 0.9). |
| `lead learn <v>` | Seconds the free lead is averaged over (default 0.5). |
| `lead smooth <v>` | Seconds the carriage speed is smoothed over (default 0.01, max 0.3). Raise it (0.06) if the governed speed ripples; the lead then overshoots about 1.5 mm more when a body gives way. |
| `lead grace <ms>` | Motion at the start of a session that only learns (default 2500). |
| `lead defaults` | All of the above back. |
| `lead play <speed%>` | From the menu, start Warm Up Mode at that speed the way a Bluetooth controller that does not use the knob as a limit would (no knob preflight). |
| `lead speed <speed%>` | Change that speed. |
| `lead window <depth%> <stroke%>` | Set Depth and Stroke as Bluetooth `set:depth`/`set:stroke` would, once `lead play` has started (entering Stroke Engine resets them to Depth 10, Stroke 50, which on the bench gave a stroke of a few mm). Like the Bluetooth commands it puts the knob on that control. Depth 80, stroke 65 gave the 20 to 140 mm window of the 2026-12-12 hands-on run. |
| `lead stop` | Speed 0, back to the menu, knob restored. |
| `lead sim <cap%> <fromMm> [holdMs]` | Simulated obstacle: in Warm Up Mode, once the carriage is `fromMm` out (the stream's `measuredMm`), the servo's cap is forced to `cap%` for `holdMs` (0: until the carriage is back behind `fromMm`), then let go as if the body moved away. Re-arms once the carriage is 5 mm back. |
| `lead sim off` | Ends it. |

## Bench check

`software/scripts/lead_limit/bench_lead_limit.py --port <port>` on a homed
development build in the menu, nothing on the carriage:

1. **Free**: Warm Up at 15 % until the pattern has turned round five times
   (the stroke and its period are measured here, so slow speeds work). Pass:
   never governed.
2. **On**: the same with `lead sim 9 <60 % of the stroke> 800` (9 % gives way,
   per the Test Rig runs in `docs/ossm-hat.md`). Pass: the lead when the
   obstacle goes is within the limit (+1 mm).
3. **Off**: the same obstacle with `lead off`. Pass: the catch-up after the
   obstacle goes (peak carriage speed in the 1.5 s after) is faster than in 2.

It prints and writes (`--json`) peak lead, lead at release, share of readings
governed and the catch-up speed for each run; `--csv` keeps every reading.
Try `--cap 5` (rigid) and `--speed 30` too. Then feel it by hand: `lead play
15`, hold the rod back with a hand and let go, with `lead on` and `lead off`.

Not measured on hardware yet: the defaults come from the model in the native
tests.
