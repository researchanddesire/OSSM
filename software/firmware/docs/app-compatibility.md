# Apps that control the OSSM over Bluetooth

Which apps can drive an OSSM with the official R+D firmware, what works in each of them, and what would close the gaps that are left.

**Checked:** 23 December 2026, with the firmware of [pull request 161](https://github.com/researchanddesire/OSSM/pull/161) (newer than 1.0.81) on one real OSSM: 16 MB board (V2), OSSM HAT, no load, and a Speed setting of 6, which is 60 mm/s. A second computer read the position of the carriage from the motor's own encoder. The firmware after it, "newer firmware" below, drives the first moves of Streaming one after the other and knows the word `now` for a target that replaces the running move. Both were checked on 24 December on the same OSSM, at Speed 6 and 10. Rows that this changes say so.

- [Compatibility table](#compatibility-table)
- [Before you start](#before-you-start)
- [What is still missing](#what-is-still-missing)
- [For app developers](#for-app-developers)
- [How it was checked](#how-it-was-checked)

## Compatibility table

**Supported** means it does what the app promises, on a real OSSM. **Partial** means it works, with the limits named in the row. **Failed** means it doesn't work. **Untested** means nobody has tried it here.

| App and version | Speed (Stroke Engine) | Position (Streaming) | Stop | Lost connection | How it was checked |
| --- | --- | --- | --- | --- | --- |
| **xToys**, block "OSSM (Official Firmware)", web app 5.1, driver of 24 November 2026 | Supported | Partial: a move back waits for the running one. Before the newer firmware the first moves also replaced each other | Supported: disconnecting in the app stops the machine | Supported: it stops, and reconnecting moves nothing. Opening Streaming again does | Messages replayed |
| **xToys**, block "OSSM (Custom Firmware)", same day | Failed: it is made for [another firmware](https://github.com/denialtek/XToys-OSSM-Firmware) | Failed, same reason | Nothing to stop | Nothing to stop | Messages replayed |
| **xToys** phone and desktop apps | Untested | Untested | Untested | Untested | |
| **Intiface Engine 5.0.4** (the OSSM driver of Buttplug) | Supported | Partial: the first command does nothing, and a move back waits for the running one | Supported | Supported: it stops, and reconnecting moves nothing | Messages replayed |
| **Intiface Central 3.2.2 and newer** | Untested | Untested | Untested | Untested | Its Stop works differently, see [Before you start](#before-you-start) |
| **R+D Funscript Player** (web), firmware 1.0.67 | Not used | Partial: a script that starts at 0 ms loses its first move | Supported | Not checked | Messages replayed, 23 November 2026 |
| **R+D Bluetooth controller** (web, in the user guide), firmware 1.0.67 | Connects and shows the mode. Nobody checked its motion | The same | The same | Not checked | The app itself with a real OSSM, 23 November 2026 |

The 4 MB board (V1) gets a smaller build of the same firmware. No app was tried on one, so the table is for the 16 MB board.

## Before you start

1. **One app at a time.** The OSSM takes one Bluetooth connection. While the wireless remote, the dashboard or another app is connected, no other app can find it.
2. **Turn the speed knob on the wired remote to zero** before an app starts a mode. Otherwise the OSSM asks for it on its screen and waits.
3. **Set the range and a low top speed in the app first.** xToys (Streaming) and Intiface ask the OSSM for its whole travel. xToys starts with a speed limit of 100, and Intiface sets Speed 100 for Streaming.
4. **Know how to stop without the app.** To stop, press the wired remote's encoder long: that ends whatever an app plays at once. The speed knob only slows down what an app plays, and it can't be turned down when it already stands at zero.
   - **Turn it down,** and the OSSM goes no faster than the knob. Stroke Engine follows at once. Simple Penetration follows during the stroke, a small turn from the next one, and at zero it stops at once. Streaming follows from its next target: a move that is already running goes to its end, also at zero.
   - **To give the app its speed back,** turn the knob all the way up. A worn knob may no longer get that far: then start the mode with the button on the wired remote.
   - **Homing, the belt test, Find Depth and Teach don't use the knob.** The long press stops the first two at once. Find Depth and Teach end in their own time after one long press, and at once after a second one.
5. **An OSSM that hasn't homed yet needs a second try.** It homes when an app asks for a mode, and then waits in its menu. Start the mode in the app once more.
6. **Intiface: Stop depends on the version.** Engine 5.0.4 ends a position move at once and leaves the OSSM in Stroke Engine at Speed 0. Central 3.2.2 no longer changes the mode, so after Stop the running move still goes to its end. We checked the first one, and only read the published code of the second.
7. **A Windows PC takes about 3 seconds to end a connection.** When the app closes or crashes there, the OSSM keeps moving until Windows has really hung up, and then stops at once.

## What is still missing

Rows with a star come from the published code of both sides. The others were also seen on the real OSSM.

| What you notice | Why | What closes it |
| --- | --- | --- |
| The app doesn't find an OSSM that has another name * | Both apps look for the exact name `OSSM` | A change in the app: look for the OSSM's Bluetooth service |
| The knob doesn't limit the speed until you turn it down * | Both apps switch the limit off | A change in the app: leave the setting alone, or ask first |
| Position moves reach further than you like * | Both apps ask for full depth and stroke in Streaming | A change in the app: take over the depth and stroke that are set |
| The first moves in Streaming are cut short, on a firmware from before the word `now` | The OSSM took its first targets as going the same way, so each one replaced the one before | The newer firmware. With an older one an app can send its first target alone and wait |
| A slider that changes direction reacts late | A target that turns back waits until the running move has ended | A change in the app: send the slider's targets with [`now`](#for-app-developers) |
| Fast scripts don't reach their end points * | The OSSM never goes faster than its Speed setting, so it shortens the move | Nothing: this is the limit you set. A slower script or a smaller range helps |
| Intiface: the first position command does nothing * | It arrives before the app has set a speed | A change in the app: set the speed before the first target |
| Intiface: position commands do nothing after the OSSM asked for the knob * | The app sends its settings once, while the OSSM still waits for the knob | Knob to zero before starting. In the app: send the settings when the mode has really started |
| Intiface: a move of more than 60 seconds is refused * | The app allows 100 seconds, the OSSM 60 | A change in the app |
| xToys: the machine moves as soon as Streaming is opened again after a lost connection | The app still holds a target from before and sends it | A change in the app: forget waiting targets when the connection is lost |

## For app developers

Look for the Bluetooth service `522b443a-4f53-534d-0001-420badbabe69` and not for the name, because owners can change the name.

| Characteristic `522b443a-4f53-534d-XXXX-420badbabe69` | What it does |
| --- | --- |
| `1000` | Takes one text command for each write |
| `1010` | `true` or `false`: whether the knob limits the speed. `false` lasts while your app is connected; write it again after a new connection. A read says what counts now (see "The speed knob") |
| `2000` | The state as JSON, on every change and about once a second. Subscribe to it |

**Modes.** `go:strokeEngine`, `go:streaming`, `go:simplePenetration` and `go:menu`. A mode opens only from the menu. Wait until the state is `strokeEngine.idle` or `streaming.idle` before you send settings or targets, because opening a mode resets them. Compare the whole word: `streaming.preflight` means that the OSSM still waits for the knob. A mode request during homing is dropped, and homing ends in the menu.

**Settings.** `set:speed:N`, `set:depth:N`, `set:stroke:N`, `set:sensation:N` and `set:pattern:N`. Except for the pattern, N is a percentage from 0 to 100. Speed 100 is 1,000 mm/s.

**The two ends of the stroke.** `set:min:N` sets the nearest point and `set:max:N` the deepest one, in percent of the measured travel. One moves and the other stays where it is, which `set:depth` and `set:stroke` can't do. Both only work while Stroke Engine or Streaming is open (in Simple Penetration only `set:max`), so read the state first. A point stops 2 % before the other one. To move the whole stroke deeper, send `set:max` first; to move it back, send `set:min` first. The state message still shows depth and stroke, with the values that say the same. See [stroke-points.md](stroke-points.md).

**The speed knob.** With `false` in `1010` your app has the speed alone, wherever the knob stands. These rules stand above that, so that the person at the machine can slow down what your app plays:

- When the person turns the knob down (by 5 % or more) while your app plays, the limit is back: the machine then runs at N percent of the knob, N being the last `set:speed:N`. The OSSM shows `Knob limits speed`, a read of `1010` says `true`, and `speed` in the state is the speed the machine really has. Writing `false` again, starting the mode again or connecting again doesn't change that. It ends when the person turns the knob all the way up or starts a mode with the button. A mode that your app starts while the knob still holds the speed waits for the knob at zero, and then stands still until your app sends `set:speed:N`: turning the knob up doesn't move it. Show the `speed` from the state, and tell the person to turn the knob all the way up, or to start the mode with the button, when it stays below what you asked for. Keep the speed you asked for apart from the reported one, so that a pause and a new start don't make it smaller and smaller.
- The knob never takes the machine above the speed your app asked for, on its way down or up.
- When the last app that wrote `false` disconnects, the limit is back.
- `false` counts at once, also while another app plays with the limit on: the speed then rises to all that was asked for. Write it before a mode starts.

**Targets.** `stream:P:T` moves to position P (0 to 100) in T milliseconds (0 to 60,000).

- **0 is the deepest point and 100 the shallowest.** Depth and stroke set what lies between them.
- The OSSM keeps up to 64 targets. One that goes further in the same direction takes over at once. One that turns back waits until the running move has ended.
- **`stream:P:T:now` replaces the running move** and every target that still waits. It is for a slider that somebody drags. Leave the word out for a script, or its points cut each other short. A target further in the same direction takes over without a stop. For any other one the carriage brakes first, in about 50 ms (longer with a low Sensation), and then moves to P in T milliseconds from where it stands. T 0 only ends the running move.
- **A firmware that doesn't know `now` drops such a target.** To find out, write `stream:0:0:now` while the OSSM shows its menu, where a target moves nothing. Then read characteristic `1000`: it starts with `fail:` when the word is unknown.
- A move that can't be done in time within the Speed setting gets shorter, not slower.
- Targets that arrive at Speed 0 are used up without moving. With `now` they still end the running move.

**Stop.** `go:menu` ends the mode and the motion at once, and so does a lost connection. The OSSM keeps its home position. `set:speed:0` slows Stroke Engine down to a stop and leaves the mode open. In Streaming it ends the running move as well, from firmware 1.0.85. `go:menu` is the stop that every firmware knows.

**When your app stops answering.** A page or a phone can freeze while its connection stands, and the OSSM then goes on with what it was told last. An app that must not leave it running takes the control lease of the [RAD BLE interface](https://github.com/researchanddesire/rad-ble#stopping-when-the-lease-runs-out) with `"onExpiry":"stop"` and renews it while it is alive. When the lease runs out, the OSSM does what it does for a lost connection: it stops and returns to its menu. The answer repeats `"onExpiry":"stop"` when the firmware does this; older firmware leaves it out. The app can take a new lease on the same connection.

- **Don't start by yourself after that.** The OSSM gives an app that woke up a new lease at once, and the text commands need none. An app that repeats its mode and speed then sets the machine in motion while nobody expects it. Show that the OSSM stopped, and wait until a person starts it again.
- **A page in the background counts as frozen.** Browsers can slow down or halt the timers of a hidden page. It then no longer renews in time, and the OSSM stops. Tell people to keep the page in front.

**A stop from another device.** Over the RAD BLE interface, the emergency stop (`target.emergencyStop`) and a `motion.speed` of 0 work without the control lease, also while another app holds it. That app keeps its lease and can start the motion again. Only a mode, a target or a speed above 0 makes an app the one that drives. An app that stops the motion, or changes the depth, the stroke, the sensation or the pattern, doesn't take it over. The emergency stop also ends a homing; the OSSM then homes again before the next mode. Today the OSSM accepts one connection at a time, so for now this helps an app that wants to stop the machine without taking the lease first.

**The state message can be cut.** It had between 103 and 267 bytes here. When your connection carries smaller packets, the end is missing: ask for a larger packet size (MTU), or read the characteristic.

**A read never gives you half a state.** It is the whole state before or the whole new one. Only a connection with small packets reads it in several pieces, and those can come from two states: check that the JSON is complete, and read again if it isn't.

**Reconnecting moves nothing.** The OSSM waits in its menu. Don't send targets from before the interruption.

Drawn patterns use another interface on the same connection. It also stops the machine when the app stops answering: see [drawn-patterns.md](drawn-patterns.md).

## How it was checked

"Messages replayed" means that a test program sent the OSSM exactly what the published version of the app sends, at the same moments and with the same settings, except that the Speed setting was 6 and that the moves stayed between 10 and 90 % of the travel. The app itself did not run. So its screens, its pairing window and the Bluetooth of a phone are not part of the result.

The messages come from the published xToys drivers (SHA-256 `07836bee…` for the official block, `7c9a71cb…` for the custom one) and from the [OSSM driver of Buttplug](https://github.com/buttplugio/buttplug/blob/6d879ff831bcf175249c094ff7ada76b1dee7bc2/crates/buttplug_server/src/device/protocol_impl/ossm.rs).

| Case | What the carriage did |
| --- | --- |
| Either app connects | Nothing |
| xToys opens Streaming with three moves waiting | The later ones replaced the earlier ones. 27 mm in two directions, up to 60 mm/s |
| The same three moves, newer firmware | One after the other: 38 mm out and then 13 mm back, up to 60 mm/s |
| xToys: a new move further the same way | One move, without a stop in between |
| Both apps: a new move back | Waited for the running move to end |
| A new move back while the carriage drives at 30 to 37 mm/s, newer firmware | Turned after 0.13 s and 3 to 4 mm with `now`. Without it after 1.7 and 2.5 s, 59 and 81 mm further on |
| `now` with T 0 during a move, newer firmware | Stood still after 0.13 s and 3 mm |
| xToys: disconnected by hand during a move | Stood still after 0.09 s and 2.6 mm |
| Intiface: Stop during a position move | Stood still after 0.15 s and 5.6 mm |
| Intiface: Stop during strokes | Slowed down and stood still after 0.8 s and 31 mm |
| The app's PC ends the connection during strokes | The OSSM noticed it 3.3 s later, and stood still within 0.05 s after that |
| Connecting again | Nothing |
| xToys opens Streaming again after a lost connection | Moved 10 mm at once, to the place it still remembered |
| Position after stops in the middle of a move | Right within 0.1 mm |

Faster moves are covered by the firmware's own tests for the planner and by the hardware check of every pull request, which plays the built-in patterns at Speed 5 to 20. No app ran at those speeds.

**Not checked:** the apps themselves, phones, a Speed setting above 6 (above 10 for `now`), a load, the 4 MB board, and an OSSM without the HAT.
