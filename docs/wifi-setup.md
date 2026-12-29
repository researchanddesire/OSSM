# Wi-Fi setup

Wi-Fi Setup in the menu opens a network named "OSSM Setup" with one page: pick
your network and type its password. Pairing and Update open the same page when
the OSSM has no Wi-Fi yet. There are three ways to set the network:

- the setup page, with a phone or a computer,
- the dashboard or the app, over Bluetooth,
- a Radar that shares its own network, over Bluetooth.

## Saving a network

Save on the setup page tries the network at once. The OSSM shows
"Connecting..." and the name, and the page on the phone asks every three seconds
how it went. Then both say the same:

| They say | What happened |
| --- | --- |
| "Wrong password" | The router refused it twice, or it has fewer than eight characters. |
| "Network not found" | None of three tries found the network. |
| "Can't connect" | The network is there, but the OSSM was not on it within 30 seconds. |

The setup page stays open, so the network can be saved again. When the OSSM gets
on the network, the setup network closes, as it always did, and the phone goes
back to its own Wi-Fi.

A new network is stored only once the OSSM is on it. Until then the flash keeps
the one it had, so a mistyped password, a restart or a power cut in between
loses nothing. After a failure, or when the page is left while the OSSM tries,
the old network is the one in use again, and the OSSM connects to it as soon as
the setup page has closed.

A network is stored in one place, the Wi-Fi driver's own settings, whichever way
it came.

## The setup page closes by itself

The setup network closes five minutes after the last page a browser asked for,
or after fifteen while a phone or computer is still connected to it. It stays
open while the OSSM joins a network. The screen then says "Setup has closed",
and a click leads back to the menu. Leaving the page on the OSSM, or choosing
Exit in the browser, closes the network at once. So does a network that arrives
over Bluetooth while the page is open. Opened again straight away, the page has
its network back a second or two later.

The state is `wifi.closed` while that message is on the screen.

## Changing the network over Bluetooth

An OSSM that isn't paired with an account yet takes a network over Bluetooth at
once. A paired one takes a network only while Wi-Fi Setup or Pairing is open on
its screen, opened with its own button, or once it has been without Wi-Fi for
about a minute. While it plays, it never does.

The minute also starts when the OSSM starts, and again with every look for
networks, because both take it off Wi-Fi for some seconds. Once it is over, the
OSSM takes a network until it is on Wi-Fi again. While it tries one, it takes no
other. So after a change of router,
the dashboard, the app or a Radar can set the new network a minute after the
OSSM was switched on. A Radar offers its network when it connects: connect it
again if it was there earlier. Wi-Fi Setup on the OSSM works at once.

A network that arrives this way is tried by the same rules as one from the setup
page, and stored only once the OSSM is on it. If it cannot be joined, the OSSM
goes back to the one it had. The app that sent the network reads "not connected"
while the OSSM tries it, and for a minute after that has failed: the old network
is no success. The setup page answers "Please Wait" if somebody saves another
network there in the meantime.

| Request | Answer when refused |
| --- | --- |
| `set:wifi:` and `9;` | `fail:wifi:locked`, `fail:wifi:busy_motion` while it plays, or `fail:wifi:busy` while it tries another network |
| RAD BLE `wifi.configure`, `wifi.connect`, `wifi.forget`, `target.set` on `target.wifi` | `unauthorized`, or `invalid_state` while it plays or tries a network |
| The first three while the OSSM homes or measures its belt, and a new `device.name` while it is in use at all | `invalid_state` |
| RAD BLE `wifi.scan` while the OSSM tries a network | `invalid_state` |

A remote's press or menu request opens the setup network under the same rule. The
OSSM's own button always opens it. When a remote may not, Wi-Fi Setup stays
closed (`guard_rejected` for `input.emit`), and Pairing and Update show their
page for a missing Wi-Fi.

Reading the connection (`wifi.status`) is always answered, and so is looking for
networks (`wifi.scan`) at any other time. Holding the button on the Wi-Fi page forgets the network
and the driver's list of the last ones, and only the OSSM's own button does that.

## Tests

`test_setup_portal`, `test_wifi_join`, `test_wifi_window` and `test_wifi_access`
in `software/firmware/test`.
