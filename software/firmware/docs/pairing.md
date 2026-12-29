# Pairing with the dashboard

Pairing links an OSSM to an R+D account. It has one place on the OSSM: the pairing window behind the menu's Pairing entry. The knob, an app and a remote all open the same window.

An OSSM that is not paired plays, updates and takes patterns as before. Pairing adds its statistics to the owner's dashboard.

## On the screen

| Page | What it means | Click | Hold |
| --- | --- | --- | --- |
| Pairing, "Getting a code..." | It is asking the dashboard for a code | menu | menu |
| Pair OSSM with a code, a QR code and "4:59 left" | Type the code into the dashboard, or scan the QR code | menu | menu |
| Paired! | Somebody has just claimed this OSSM | menu | menu |
| Already Paired | It has an owner. The ID in small print is the end of its MAC address: it names the OSSM for support and proves nothing | menu | menu |
| Pairing Failed, with a reason and a hint | See the table of reasons | another try | menu |
| Code Expired | Nobody used the code within its five minutes | a new code | menu |

Opened with the knob while there is no Wi-Fi, Pairing leads to the Wi-Fi setup first. Opened by an app or a remote, it fails with the reason `wifi`, because nobody may be standing at the OSSM.

| Reason | What happened |
| --- | --- |
| `wifi` | The OSSM is not on a Wi-Fi network |
| `server` | The dashboard did not answer, or gave an answer that makes no sense |
| `low-memory` | There was no room for a secure connection, for example because a remote is linked as well |
| `storage` | This OSSM could not store the secret that the dashboard knows it by. A restart lets it try again |
| `rate-limited` | Too many codes in a short time. The dashboard gives new ones a few minutes later |
| `replaced` | This OSSM has asked for a newer code since |
| `refused` | The dashboard knows this OSSM by another secret (its settings were erased while it had an owner). The owner unpairs it in the dashboard first |

"Code Expired" needs an answer to the last question. Without one the page says why there was none (`wifi`, `server`, `low-memory` or `rate-limited`), because somebody may have used the code meanwhile. Another try tells: it ends at "Already Paired" then.

## Rules

- **Never during motion.** A request is refused while the machine plays, homes, updates, restarts or shows an error, and it never interrupts any of them. An update that comes in over Bluetooth counts too, although the machine waits for its end in the menu. RAD BLE answers `busy`, and the pairing characteristic reads `busy`. From every other page the OSSM goes to the menu and opens the window from there.
- **An open window stays as it is.** A second request while a code is on the screen changes nothing. After a failed or expired window, a request opens a new one.
- **One task and one connection for all windows.** `pairingTask` (`src/ossm/pages/pairing.cpp`) holds the pause of MQTT and one HTTPS connection from the first request to the end, so a window costs one TLS handshake. A window that is left while an answer is awaited ends within four seconds. A connection that is just being made cannot be cut short: there it takes 15 seconds at most. If somebody opens the page again meanwhile, the same task goes on with the new window.
- **A window has a number.** What an older window still has to say changes nothing on the screen (`PairingEnded`, `isCurrentPairingWindow`).
- **Nothing is asked in the background.** The OSSM signs in once after a start (next section). Only the pairing window asks whether a code has been claimed: every five seconds, at once after `C` on the pairing characteristic, and once more when the time is up.

## The sign-in after a start

After the boot homing run the OSSM signs in with the dashboard once, `POST /api/ossm/auth`. The answer says whether it has an owner, and can bring a broker login of its own for MQTT (`src/services/deviceIdentity.h`). The OSSM keeps the answer (NVS namespace `pairing`, key `paired`; no key means that it has never had one) and whether a code is out (key `codeOut`).

The sign-in's handshake and the MQTT client do not fit into internal RAM together, so MQTT starts when the sign-in is over. `lib/OSSMLogic/src/sign_in_schedule.h` holds the rules:

- It looks for room one second after homing and then every two seconds, and waits while the machine homes, plays a drawn pattern, takes an update over Bluetooth or uses the RAM for another connection.
- MQTT waits 15 seconds for it, counted from the moment Wi-Fi is up. An OSSM that has never had an answer and has a phone linked is being set up: there MQTT waits up to two minutes.
- After a failed try, or when it did not fit in time, it tries again, first after a minute, then less and less often up to once an hour.
- One answer ends it until the next start.

What it brings goes to flash while the OSSM rests (`src/services/flash_rest.h`), because a write holds up both cores: at once, or when the mode that opened meanwhile has ended. Until then it counts from RAM, except a broker login, which is used once it is stored. A new OSSM has to store its secret before it can sign in, so in a mode the sign-in waits for the end of it.

`pages::mayHaveOwner()` decides whether the OSSM sends its play to the dashboard. It does with an owner, before it has ever had an answer, and as long as a code is out: from the moment the dashboard gives it until the dashboard says that somebody has used it, or that nobody can any more. If the page is left, the last question gets no answer or the power goes off, nobody knows, and the OSSM goes on sending, also after a restart. A sign-in that answers "not paired" settles it only for the next start, because the code works until it runs out. What is not sent is missing from the owner's statistics. Each answer that says that nobody owns the OSSM, a new code included, also drops the plays that were counted before it and not sent yet: the next owner never gets them.

## What it asks the dashboard

Both requests carry this OSSM's secret, which the dashboard has bound to it.

| Request | Answers |
| --- | --- |
| `POST /api/ossm/v2/pairing` with `mac`, `chip`, `md5`, `device`, `version`, `secret` | 200 `{isPaired: false, pairingId, code, expiresIn}`; 200 `{isPaired: true, mqtt?}`; 403 `{status: "refused"}`; 429 |
| `POST /api/ossm/v2/is-paired` with `mac`, `secret`, `pairingId` | 200 `{status: "paired", mqtt?}`; 418 `{status: "waiting"}`; 410 `{status: "expired"}` or `{status: "replaced"}`; 403 `{status: "refused"}`; 404 `{status: "unknown"}`; 429 |

- `isPaired` is read before the code: an OSSM with an owner gets none.
- An answer without the route's own `status` comes from something in between and counts as no answer. The OSSM asks again.
- A code is six characters long and works for five minutes. Every window gets a new one, and the one before it stops working.

## Over Bluetooth

### The pairing characteristic

`522b443a-4f53-534d-0010-420badbabe69`, read and write, no notifications.

A read gives eight fields: `MAC;chip;wifi;md5;version;phase;detail;expiresIn`. The first five are as old as the characteristic, and firmware without this window ends there.

| `phase` | When | `detail` | `expiresIn` |
| --- | --- | --- | --- |
| `idle` | A window can be opened | empty | 0 |
| `busy` | It cannot, because the machine homes, plays, updates, restarts or shows an error | empty | 0 |
| `connecting` | A window is open and has no code yet | empty | 0 |
| `code` | The code is on the screen | the code | seconds left |
| `paired` | The OSSM has an owner now | `already` if it had one before, else empty | 0 |
| `failed` | The window has ended without an owner | the reason | 0 |
| `expired` | The time ran out | empty | 0 |

`paired`, `failed` and `expired` stay until their page is left. An app in Bluetooth range can read the code here, as it can in the OSSM's state, so a code shows that somebody is near the OSSM, not that they see its screen.

| Write | What it does |
| --- | --- |
| `P` | Opens a window, also after a failed or expired one. Nothing happens while `phase` is `busy` |
| `C` | The app has claimed the code: the OSSM asks the dashboard at once |
| `X` | Leaves the pairing page for the menu. Nothing happens on any other page |
| `9;ssid;password` | Wi-Fi credentials, as before |

`P`, `C` and `X` have no answer of their own: read the characteristic, twice a second is plenty. The writes only queue the request, so a read right after `P` can still give the end of the window before. Read half a second later. Nothing here runs the state machine or a connection on the Bluetooth host's task.

### Other ways to ask

- The text command `go:pairing` does the same as `P`.
- RAD BLE `target.set` with `target.pairing` answers: success when a window opens or is open already, `busy` while the machine plays or updates, `invalid_state` while it homes or shows an error.

### The state a remote follows

The names and fields that remotes know have not changed: the states `pairing.idle`, `pairing.failed` and `pairing.success.idle`, and in the state's JSON `pairingCode`, `isPaired` and `error`. `error` is `pairing-failed` for the reason `server`, as before, and has five new values: `expired`, `rate-limited`, `replaced`, `refused` and `storage`.

## Where the code is

| What | Where |
| --- | --- |
| The rules of a window, the Bluetooth fields, the reasons | `lib/OSSMLogic/src/pairing_session.h`, tests in `test/test_pairing_session` |
| The dashboard's answers | `lib/OSSMLogic/src/pairing_answers.h`, same tests |
| When the sign-in runs and when MQTT starts | `lib/OSSMLogic/src/sign_in_schedule.h`, tests in `test/test_sign_in_schedule` |
| When a request is refused | `src/services/communication/remote_request.h`, tests in `test/test_remote_request` |
| The page, its task, the sign-in | `src/ossm/pages/pairing.cpp`, tests of what it writes to flash and when in `test/test_sign_in_writes` |
| The connection that is kept | `src/utils/https_client.hpp`, tests in `test/test_https_client` |
| The words on the screen | `lib/ui/src/Strings.h`, `lib/ui/src/NetworkErrorText.h`, tests in `test/test_text_page_bounds` |
