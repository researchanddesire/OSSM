# After a restart that nobody asked for

A home goes out to the front end stop, whatever Depth is set. Only somebody at
the OSSM can see whether that way is clear. So after a restart that nobody asked
for the OSSM rests: the rod stays where it is and the screen says:

```
OSSM Restarted
Move clear of the rod. It goes all the way out when you click.
Click to home
```

(state `menu.restarted`). A click on the OSSM's own button homes; after that
everything is as usual.

## When it rests

| The start | What the OSSM does |
| --- | --- |
| Switched on | Homes at once |
| Switched on after a power cut in the middle of a mode | Rests |
| Switched on after a power cut in the first ten seconds of the page | Rests again |
| A crash, a watchdog, or a reason the chip can't name | Rests, whatever ran before |
| A dip in the supply | Rests, whatever ran before |
| A dip after switching on, before the first home has switched the motor on | Homes at once |
| Restart in the menu, from a remote or an app; a click on the error page | Homes at once |
| The same while it rests, also with an error page over the page | Rests again |
| The end of an update over Wi-Fi | Homes at once (`restsAfterUpdate` in `restart_rest_logic.h`) |
| The first start of an image loaded by cable | Homes at once |
| After a crash of a version that is new on this OSSM, and the first start of the version that comes back for it (`docs/firmware-updates.md` in the repository's root) | Rests, also when it was switched off since: until a home is done or the page was up for ten seconds |

The rule is `restart_rest::rests` (`lib/OSSMLogic/src/restart_rest_logic.h`,
native tests `test_restart_rest` and `test_rest_after_restart`). An OSSM that
crashes again and again ends on the page each time and never homes in between.

## A power cut looks like switching on

The chip reports both as the same reset, and it names a crash only to the start
right after it. So the OSSM notes in flash that the next start has to rest
(`src/services/restartRest.cpp`, NVS `restartRest`/`modeOpen`):

- **Written once when a mode starts**, before the rod moves.
- **Written once when a start rests**, before anything moves: a power cut right
  after a crash doesn't hide the crash. Several crashes in a row write once.
- **Removed once the mode is over** and the rod rests: back in the menu, on the
  error page, on the page about the hot motor. A flash write holds up both
  cores, so it must never fall into a stroke. An emergency stop doesn't remove
  it itself; the button task does, on its next look.
- Not removed by a homing: a home that a mode asked for belongs to the mode.

That is two small writes for each session or crash, and NVS spreads them over
its pages. A write that fails is logged. A start after a crash rests all the
same, only a power cut isn't recognised then. Removing erases the entry, which
needs no free space, so a full storage can't keep the OSSM on the page.

Somebody who switches the OSSM off while a mode is still open, at speed 0, gets
the page at the next start. It costs one click, never more.

## A weak supply

A supply may give in to the start of the radios or of the motor. A dip restarts
the OSSM, and most dips rest. Up to the moment a home switches the motor on
(`restartRest::rodMayMove`) the rod has not moved since somebody switched the
OSSM on, so a dip until then counts as part of that, however many follow each
other. The word for it stands in memory that a dip leaves alone; when that is
lost, the OSSM rests. So a supply that gives in to every home gets one home for
each time somebody switches the OSSM on.

Without an OSSM HAT a home first reads the board's current sensor for a second,
with the motor off. With one it switches the motor on almost at once.

## An OSSM without a button

Once the page has been up for ten seconds, the rest is forgotten, and so is the
crash of a version that is new on this OSSM (`src/services/newVersion.cpp`).
Switching the OSSM off and on again then homes at once. A plug that slips twice
within the ten seconds still finds the page. Keep it so that nothing here can
only be ended by a press (`test_nobody_ever_presses`, for both together in
`test_both_rests`).

That is the way out when the button is broken, and the only one on the OSSM ALT,
which has neither a button nor a screen: it rests without showing it. Its chip
differs in two more things:

- It has USB of its own, and a tool resets it through that. ESP-IDF 4.4 has no
  name for this reset, so `restartRest.cpp` asks the chip. It counts as switched
  on.
- It reports a dip in the supply as switching on. So a dip rests there only in
  a mode, as a power cut does.

## A restart by software out of the rest

Whoever asks for it (a remote, an app, a new name, a click on an error page),
nobody has pressed the OSSM's button on the page yet. So it rests again, however
long the page was up. No command has to know about it: a start that rests leaves
a word in memory that a restart by software doesn't clear and a power cut does
(`src/services/restAgain.*`), and a home takes it back. It needs no flash.

## What a remote or an app can do on the page

Nothing that moves the rod. The released RADR asks for its mode by itself each
time it connects, up to four times, and the OSSM can't tell that from a person.
So requests for a mode or a home, a virtual button and the menu's pages do
nothing there (`remote_request::isHomeFirstPage`); RAD BLE answers that the
OSSM waits for its own button. The state's name begins with `menu` because the
released RADR goes on asking for the menu until it sees one that does.

The page stands in for the menu until a homing is done: after a homing that
somebody stopped, and after a motor fault that somebody cleared, it is there
again.

## A new image

Without a homing at start-up there is no quiet moment to hash a new image
(1.5 s and more in which the processor does little else). When a new image's
first start rests, `setup()` hashes it before the page opens, so a click can't
start a homing in the middle of it.
