# After a restart that nobody asked for

A home goes out to the front end stop, the deepest point the machine can reach,
whatever Depth was set. When the OSSM restarts by itself in the middle of a
session, the person may still be in place. So it doesn't home then. The rod
stays where it is and the screen says:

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
| A crash, a watchdog, a dip in the supply, or a reason the chip can't name | Rests, whatever ran before |
| Restart in the menu, from a remote or an app; a click on the error page | Homes at once |
| The end of an update over Wi-Fi | Homes at once (`restsAfterUpdate` in `restart_rest_logic.h`) |
| The first start of an image loaded by cable | Homes at once |
| After a crash of a version that is new on this OSSM, and the first start of the version that comes back for it (`docs/firmware-updates.md` in the repository's root) | Rests, also when it was switched off since: until a home is done or the page was up for ten seconds |

The rule is `restart_rest::rests` (`lib/OSSMLogic/src/restart_rest_logic.h`,
native tests `test_restart_rest` and `test_rest_after_restart`). An OSSM that crashes again and again ends on
the page each time and never homes in between.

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

## An OSSM whose button is broken or missing

Once the page has been up for ten seconds, the rest is forgotten, and so is the
crash of a version that is new on this OSSM (`src/services/newVersion.cpp`).
Switching the OSSM off and on again then homes at once. A plug that slips twice
within the ten seconds still finds the page. A restart from a remote or an app
homes too: a person asked for it. Keep it so that nothing here can only be ended
by a press (`test_nobody_ever_presses`, for both together in `test_both_rests`).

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
