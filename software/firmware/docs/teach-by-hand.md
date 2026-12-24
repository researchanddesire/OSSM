# Teach by hand (OSSM HAT)

Record a stroke by moving the rod by hand, save it as a drawn pattern and
play it back. Rules: `lib/OSSMLogic/src/teach_logic.h` (native tests in
`test/test_teach`); firmware: `src/ossm/teach/`.

Menu › **Teach by Hand** (under Pressure Hold, on a machine with an OSSM HAT).
Bluetooth: `go:teach`. It works only where this board is the RS-485 bus's one
master and the drive runs on STEP/DIR (where the Force Limit writes 0x18);
elsewhere the page says so and goes back to the menu.

Release images leave this mode out until its test list below has passed with a
person at the machine (`ossm-hat.md`, "Features that wait for a test with a
person").

## Controls

| Control | Wired remote | USB serial (development) | What it does |
| --- | --- | --- | --- |
| Method | encoder, or double press before recording | `teach method free\|guided` | **Free** (default): the motor disabled on its enable line, so the shaft turns freely. **Guided**: the motor stays on at the Stiffness table's softest gains and the least output cap |
| Record / stop | press | `teach record`, `teach stop` | starts and ends the recording (it also ends at 60 s) |
| Save and play | press on the review page | `teach save` | saves to a pattern slot, selects it, opens Streaming |
| Record again | double press on the review page | `teach again` | drops the recording |
| Leave | long press, `go:menu` | `teach leave` | stops, puts the drive's own values back, menu (a second long press leaves at once) |

Teach does not use the speed knob, so it has no preflight. Streaming, where
the saved stroke plays, has its own.

## How it works

1. **Ready.** The carriage holds where homing left it. Nothing is written.
2. **Arming.** The output cap (0x18) goes to its least (register 50, 5 %,
   under the 6.3 % at which a held carriage presses at all) through the Force
   Limit's cap writer, and the drive must confirm it within 1.5 s or nothing
   else happens. Then a drive tuning session (`Owner::Teach`) opens and
   writes the Stiffness table's softest row (0x07, 0x05, 0x06, keeping the
   parity of 0x05/0x07, softest-first). That is all **Guided** does.
   **Free** also stops the pulses and disables the motor on its enable line
   (ENA HIGH, `TEACH,enable,off`). The soft gains and least cap are there for
   a drive that ignores ENA, and for the moment it is enabled again. The
   servo's own output enable (0x01) is not used: in STEP/DIR control the
   servo ignores a write to it (`docs/ossm-hat.md`).
3. **Recording.** You move the rod by hand. Each new carriage reading
   (0x16/0x17) moves the STEP target to the carriage (the *follower*: 400 mm/s,
   0.15 mm deadband, never closer than 2 mm to either end). The servo never
   has a target to pull back to, its following error stays small (no 0x12
   overflow alarm), and nothing snaps back when the output comes on again.
   The depth is logged every 20 ms. Recording stops on a press, at 60 s, if
   readings stop for 300 ms, if the carriage stays 15 mm from its target for
   250 ms (not counted while the rod is pushed past an end), or on a drive
   guard stop.
4. **Finishing.** The target goes onto the carriage. In Free the servo's
   following error is read (`fe=` in `TEACH,stopped`), and the motor is
   enabled again while the cap is still at its least and the gains still
   soft, and where the carriage went in the next 300 ms is logged
   (`TEACH,enable,on,before=..,after=..`). Then the session ends: the drive's
   own gains go back and are read back. The cap stays at its
   least until the next mode or homing hands it back. A Free recording
   always leaves teach unhomed, so the next play homes first (the drive did
   not hold its target while disabled). After Guided the home is checked: if
   commanded and measured carriage disagree by more than 1.5 mm, or the
   telemetry dropped out, the machine also homes before the next play.
5. **Review.** The log is trimmed to where the rod first and last moved
   (1 mm), smoothed, and resampled to 64 Q16 samples over one cycle of the
   recorded length (the drawn player's longest is 60 s). The samples are
   normalized to the travel the hand covered; the page shows the period, the
   travel, and how far the 64-sample curve strays from the recording (RMS and
   worst). Under 3 mm of travel, or under a usable length, it says so and asks
   for another try.
6. **Save and play.** A press leaves teach for the menu (a slot is written
   only there, with the motor stopped, as the Dashboard's save is), saves to
   the first empty slot, or the last slot named "Taught …", or else the slot
   before the selected one, names it "Taught N", selects it, and opens
   Streaming. After a Free recording that press homes first and returns to
   the menu: open Streaming again. The first time Streaming starts with that
   slot selected, its Depth and Stroke are set to put the stroke back where
   it was recorded. **Double press** plays it with the current Force Limit
   and Stiffness, then turn the speed knob up: it sets the tempo, not the
   recorded period, and at zero the pattern waits.

## Every way out

| Exit | What puts the drive back |
| --- | --- |
| press to stop, 60 s, lost readings, lag | the task enables the motor again (Free), then ends the session (`driveTuning::endSession`) |
| long press, `go:menu` | `teach::leave` calls `driveTuning::restore()` at once, then the task ends the session |
| second long press, emergency stop, home, drive alarm, cool-down, safety fault | `ossmEmergencyStop` (`driveTuning::restore()`, the cap to its least; ENA stays off until the next mode enables it) |
| power loss or ESP reset while recording | the boot restore writes the NVS record back; the cap comes back at homing |

## RAD BLE and USB serial

- RAD BLE `motion.teach`: running, phase, method, enableOff,
  capKnown, stopCause, outcome, recordedMs,
  outOfRange, measuredMm, needsRehome, periodMs, depth, stroke, rmsMm, maxMm,
  savedSlot.
- USB serial, every build: `teach` (one `RAD_TEACH {...}` JSON line),
  `teach stream <hz>` (`TEACH,<ms>,<phase>,<recordedMs>,<measured>,<commanded>,<lag>,<cap18>,<ticks>,<follows>,<enableOff>,<gainsSoft>`),
  `teach pattern` (`RAD_TEACH_PATTERN` with the 64 Q16 samples).
- Development builds also: `teach enter`, `teach method free|guided`,
  `teach record|stop|save|again|leave`, `teach play` (menu: open Streaming;
  Streaming: double press), `teach synth <lo> <hi> <hz> <seconds>` (a
  synthetic recording, nothing moves) and `teach set <name> <value>`
  (followDeadband, followMmS, followMmS2, maxLag, lagForMs, staleMs, keepout,
  still, rehome, maxRecordMs).
- Event lines: `TEACH,session`, `TEACH,arm,...`, `TEACH,gains,...`,
  `TEACH,enable,...`, `TEACH,recording,...`, `TEACH,stopped,...`,
  `TEACH,review,...`, `TEACH,save,...`, `TEACH,unavailable,...`.

## Not measured yet

Every constant in `teach::Config`; whether the 57AIM30 releases its shaft on
ENA HIGH (`docs/ossm-hat.md` notes a servo holding its target with the enable
pin off) and what it does on re-enable; whether a disabled drive keeps its own
target following the pulses (the following error read in step 4 answers it); how far
the rod can be moved by hand at the least cap in Guided.

## Bench checklist

Run on a development build (`pio run -e development -t upload`, the only
build this needs) with an OSSM HAT on a bus it owns, the drive in STEP/DIR,
the USB serial log kept with host timestamps. Every step below is a serial
command, so each test runs from a script: send the commands, collect the
lines named, apply the pass rule. Before and after the run send `teach`,
`driveconfig`, `force` and `guard`, and keep the replies. Use
`teach stream 20` throughout. Tests marked **hand** need a person to move the
rod; the script prompts and waits for `TEACH,stopped`.

1. **Entry and refusal.**
   Steps: home; `teach enter`; `teach`; `teach leave`. Then `hat off`, reset,
   home, `teach enter`; afterwards `hat auto` and reset.
   Pass: `RAD_TEACH_ENTER ok`, `TEACH,session`, `phase:"ready"`, nothing
   written (`driveconfig` unchanged, `force` `capWrites` unchanged). With
   `hat off`: `TEACH,unavailable`, the page says so, menu within 3 s.

2. **Free frees the shaft (hand).**
   Steps: `teach enter`, `teach method free`, `teach record`; once
   `TEACH,enable,off` prints, turn the pulley / slide the rod by hand through
   about 50 mm; `teach stop`; `driveconfig`.
   Log: `TEACH,enable,off`, `TEACH,enable,on,before=..,after=..`,
   `TEACH,stopped` `fe=`, the stream's `measured`.
   Pass: the rod moves with no felt holding torque (compare with the same
   test in Guided); `after` within 1 mm of `before` (no jump on re-enable);
   `rehome=1`; after stop, `driveconfig` 0x05/0x06/0x07 equal the
   "before" reply. If the rod is still held, ENA does not free this drive:
   record it.

3. **Recording fidelity, slow (hand).**
   Steps: `teach method free` (or guided if test 2 refused), `teach record`;
   move the rod in five even strokes over about 40 mm of travel at about one
   stroke per 2 s; `teach stop`; `teach pattern`.
   Log: `TEACH,stopped`, `TEACH,review`, the stream.
   Pass: cause `user`, `outcome=ok`, `periodMs` within 10 % of the time you
   recorded, `hi-lo` within 2 mm of the travel seen in the stream, `rms` under
   1.5 mm, `max` under 3 mm, `follows` > 0, no `lag` stop.

4. **Recording fidelity, fast (hand).**
   As test 3 at about 3 strokes per second for 5 s.
   Pass: no `lag` stop at the default 15 mm (record the stream's largest
   `lag`: it sets `maxLag`), `outcome=ok`. Expect `max` to grow: record it.

5. **Synthetic round trip (no hand).**
   Steps: `teach enter`, `teach synth 20 60 0.5 8`, `teach pattern`.
   Pass: `TEACH,review,outcome=ok`, `periodMs` 8000 ± 40, `lo` 20 ± 0.5,
   `hi` 60 ± 0.5, `rms` under 0.5 mm.

6. **Pushed past the stroke limits (hand).**
   Steps: record; push the rod gently into the home end and hold 1 s, then
   pull it past the far end of the measured stroke as far as it goes and hold
   1 s; stop.
   Log: the stream's `commanded`, `outOfRange`, any drive alarm (`guard`).
   Pass: `commanded` never below 2 mm or above stroke − 2 mm; `outOfRange` > 0;
   no lag stop while past an end; no drive alarm; the saved pattern stays
   inside the stroke (`lo` ≥ 0, `hi` ≤ stroke). Then `TEACH,stopped` reports
   `rehome` honestly: if `measured` and `commanded` differ by more than 1.5 mm
   the next mode homes first.

7. **Restore on every exit path.** For each of these, start a Free recording
   (`teach record`), move the rod a little, then:
   a) `teach stop`; b) long press (`teach leave` twice in 200 ms for the
   immediate exit); c) Bluetooth `go:menu`; d) emergency stop (`target.emergencyStop`
   or the wired remote's stop); e) `guard sim alarm` (drive alarm path);
   f) unplug the HAT's telemetry for 0.5 s (lost readings).
   After each: `driveconfig`.
   Pass: every time, 0x05/0x06/0x07 equal the "before" reply within
   1 s of the exit, 0x18 reads register 50 until the next mode or homing,
   then the Force Limit's own value; no motion when the output came back (the
   stream's `measured` changes under 0.5 mm in the 500 ms after).

8. **Power loss and ESP reset while recording.**
   Steps: start a Free recording; a) press the ESP reset button; b) on a
   later run, pull the controller's power (the drive's supply stays on).
   After boot: `driveconfig`, then home.
   Pass: before homing, the gains equal the "before" reply (the boot
   restore), 0x18 is still at the least; homing completes; no move happens
   before homing.

9. **Save, window and replay.**
   Steps: after test 3, `teach save`; then `teach play` (opens Streaming;
   complete its preflight with the knob at zero), `teach play` again (double
   press) and raise the speed to 30 with `set:speed:30`; stop after 10 s.
   Log: `TEACH,save,ok,slot=<n>,name=Taught <n>`, Streaming's depth/stroke.
   Pass: the slot shows in the saved patterns with that name; Streaming starts
   with Depth and Stroke equal to the review's `depth`/`stroke`; the played
   travel (stream `measured`) covers `lo`..`hi` within 2 mm; Force Limit and
   Stiffness settings apply as for any drawn pattern. Save four times: the
   fifth save replaces a "Taught" slot, never a named one, never the
   selected one.
   Once more with a Guided recording and the knob at zero before the press
   (Streaming then opens without its preflight page): the stroke plays with
   the servo's own force, `capPercent` of `motion.forceLimit` equal to
   `ownCapPercent`.

10. **Rehome after a doubted home.**
    Steps: record (Free); while recording, power-cycle only the drive's
    telemetry link (or force `teach set rehome 0.3` and push the rod past the
    home end); stop; save.
    Pass: `TEACH,stopped,...,rehome=1`; the machine leaves teach unhomed;
    opening Streaming homes first.
