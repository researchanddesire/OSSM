# The nearest and the deepest point of the stroke

Depth and Stroke say how deep the stroke goes and how long it is. So a change
of Depth also moves the end that is near the machine. The two points set each
end of the stroke by itself: one moves, the other stays where it is.

The idea comes from OSSM-Lite, which sets its stroke this way. The code here is
our own.

- **Wired remote:** Menu › **Knob: Depth + Stroke** (under Streaming). A press
  changes the line to **Knob: Near + Deepest** and back. The choice is kept
  over a restart. A new or updated machine starts with Depth + Stroke.
- **Bluetooth:** `motion.nearest` and `motion.deepest` on RAD BLE, `set:min:N`
  and `set:max:N` as text. Both work whatever the knob sets.

Logic: `lib/OSSMLogic/src/stroke_points_logic.h` (native tests
`test/test_stroke_points`). The travel in play: `test/test_guarded_moves` runs
the real Stroke Engine and pulse library in simulated time,
`test/test_simple_penetration_points` the real loop of Simple Penetration.
Emulator scenario: `stroke-points`.

## What the points mean in each mode

Both are percent of the measured rail. Depth and Stroke stay the two values
that are stored, sent in the state and used by the motion; a point is turned
into them (`stroke_points::place`) and read back from them (`pointsOf`).

| Mode | Nearest | Deepest |
| --- | --- | --- |
| Stroke Engine, Warm Up Mode | Depth less Stroke | Depth |
| Streaming, drawn patterns | Depth less Stroke's share of it | Depth |
| Simple Penetration | not there, always 0 | Stroke |
| Pressure Hold, Teach by Hand, Find Depth, menu | not there | not there |

Where a mode does not have a point, a write changes nothing, and RAD BLE
answers `invalid_state`.

Stroke Engine keeps 6 mm free at both ends of the rail and cuts a Depth beyond
that, so on a 240 mm rail it turns round at 95 %. The points count this in.

## What keeps the motion safe

1. **The points never cross.** One stops 2 % before the other (`minGap`). The
   nearest point never pushes the deepest one further out.
2. **Nothing gets deeper at once.** From the first time a point is set until
   the mode is opened again, the travel follows its settings: an end that comes
   closer to the other one does so with the next stroke or at once, an end that
   moves away goes no faster than 100 mm a second (`growMmPerSecond`). This
   holds for every later change of Depth and Stroke too, whoever sends it.
3. **A short travel strokes no more often than today.** Stroke Engine turns a
   stroke round the harder the shorter it is. When Depth is turned down, the
   Stroke that the mode began with (50 %, `usualStroke`) stays set, and with it
   the softer turns of a long stroke. Between two points closer than that, the
   stroke gets the turns of a 50 % one (`shortStrokeAcceleration`). So the way
   to less motion, the deepest point turned down, never makes the machine
   quicker than Depth turned down. This too holds from the first point set
   until the mode is opened again; a short Stroke without the points is as
   quick as before. The other modes need no such limit: Streaming and drawn
   patterns take their time from the app or the drawing, and in Simple
   Penetration the deepest point is Stroke itself.
4. **Both ends change in one step** (`StrokeEngine::setWindow`,
   `streaming::playWindow`), so no stroke is planned with one end new and the
   other one old. While the travel changes, a stroke stays between the old and
   the new one.
5. **A drawn pattern that plays brakes and ends** when a point is set, as it
   does after Depth and Stroke. Play starts it again in the new travel.

As long as nobody sets a point, Depth and Stroke work exactly as before,
sudden changes included.

## A remote that still knows the old values

The RADR reads the OSSM's Depth and Stroke when it connects, and later sends
its own last value plus or minus one click. If a point was changed at the
machine meanwhile, the next click of the RADR's dial brings its old Depth or
Stroke back. The same happens with Depth and Stroke set at the machine. After a
point was used, rule 2 makes the way out slow; before that the machine takes
the old value at once, as it always did.
