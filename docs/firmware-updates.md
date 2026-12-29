# Firmware updates

An OSSM gets new firmware in two ways: over Wi-Fi from the dashboard (Update in
the menu, or a request from the Radar or the dashboard), or over USB with the
web flasher. This page describes the first one. A build you make yourself is
installed over USB and is not affected by anything here.

## What the OSSM installs over Wi-Fi

The OSSM asks the dashboard whether there is an update. An offer is installed
only when all of this is true:

- It carries a signature by Research + Desire's release key for the release
  track the dashboard names. Each track has its own key.
- The signature is for an OSSM, and for exactly the version, build and kind of
  release that is offered.
- The signature is for this board: `v1` with 4 MB of flash, `v2` with 16 MB.
- The signature names the checksum and the size of the offered file, and
  nothing else is offered with it.
- The file lies in Research + Desire's release storage.

All of this is checked before the first byte is downloaded. The download is
then checked against the signed checksum before the OSSM starts it.

A change of the release track and an older release are installed like any other
release, as long as they are signed.

## When an update is refused

Nothing is downloaded and nothing changes on the OSSM. The screen shows "Update
Refused", and a remote reads the error `update-refused` in the state.

The next firmware report the OSSM sends to the dashboard says what was refused:

```json
"updateRefused": {
  "reason": "wrong-hardware",
  "track": "main",
  "version": "1.0.35",
  "buildSha": "0123456789abcdef0123456789abcdef01234567"
}
```

| Reason | Meaning |
| --- | --- |
| `missing-signature` | The offer has no signature. |
| `invalid-signature` | The signature is not Research + Desire's for this track, device, version and build. |
| `release-mismatch` | The signature is for another file: its checksum, its size or its kind differs. |
| `unsigned-file` | The offer has a file the signature does not name. |
| `wrong-hardware` | The release is for another board. |
| `foreign-address` | The file is not in Research + Desire's release storage. Only `reason` is sent. |

The entry stays until a check ends without a refusal, or until the OSSM
restarts.

## The first starts of a new version

A new version is on trial until it has shown that it works on this OSSM, with
its settings, its OSSM HAT and its network. There are two points:

1. **It has started.** The screen, the search for the OSSM HAT and the stored
   settings are through, right before the home. That is about a second after
   the power came on, and up to ten seconds more when the search gets no clear
   answer. A start that doesn't come this far has failed, whatever ended it.
2. **It has settled.** It has run for two minutes and the machine is not in
   use, or it has loaded the next update, right before that one is switched on.
   A crash before that is a failed start too. Switching the OSSM off is not,
   and a dip in its supply is not.

After three failed starts the version before comes back, if it is still whole.
When it does depends on what is known about it:

- **It is the version that settled last.** The next start brings it back, also
  right after a crash, because it rests by itself (see below).
- **No version has settled on this OSSM yet.** Nothing is known about the
  version before, so it doesn't start after a crash. The new version rests, and
  the next time that somebody switches the OSSM on, the version before is back.
  If the page about the crash was up for less than ten seconds, it comes once
  more first, but only once.
- **It is another program,** for example after a flash by cable. The new
  version stays, and rests after each crash.

The boot loader can also go back, after the first start of a new version that
does not come to point 1. A version that crashes before its own code runs can't
count that itself: there only the boot loader helps. If the note about all this
can't be stored, nothing is counted and nothing is switched. Once a version has
settled, nothing is counted any more, and nothing is written to flash.

What a person sees:

| | |
| --- | --- |
| After a crash | "OSSM Restarted". The rod stays where it is until somebody clicks the OSSM's own button. Once the page has been up for ten seconds, switching the OSSM off and on homes as well: the way out when the button is broken or missing. The next crash brings the page back. A restart that a remote or an app asks for finds the page again: from there nobody can see the machine. |
| Back on the version before | It rests in the same way first, because nobody asked for that start. "Update Undone", with both versions, comes once the OSSM has homed. A click on the OSSM ends it. Otherwise it comes at the next start again, at three starts in all. A remote or an app that goes back to the menu ends it for that start only. A remote reads the error `update-undone` in the state. |
| No version to go back to | The new one goes on, and rests after each crash. |

The dashboard goes on offering the version that was undone. Installing it once
more is a new trial.

## Over Bluetooth

Release builds (`staging` and `production`) take no firmware over Bluetooth.
Over RAD BLE they report `directOta: false` and answer `ota.begin` with
`ota_unavailable`. `ota.start` with the transport `wifi` still opens the Update
page on every build.

Development builds keep the channel for work on the library. There it installs
signed releases only.

## Tests

- `software/firmware/test/test_firmware_update_protocol` covers the rules above
  except the signature itself.
- `software/firmware/test/security_firmware_provenance/test_response.py` checks
  signatures made by the release script, with keys that exist for one run.
- `software/firmware/test/test_artifact_install` covers the download and the
  moment at which the running version settles.
- `software/firmware/test/test_version_trial` runs the firmware's own
  `newVersion.cpp` and `restAgain.cpp` through every order of starts, crashes,
  dips, restarts and power cuts of a new version: with a version before that
  has settled, with one about which nothing is known and with a strange
  program, with a storage that is full, and with nobody who can press the
  button.
