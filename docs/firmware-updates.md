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
- `software/firmware/test/test_artifact_install` covers the download.
