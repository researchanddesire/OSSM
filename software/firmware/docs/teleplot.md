# Live telemetry in Teleplot

Development builds (`pio run -e development`, or any build with `-D OSSM_TELEPLOT`)
can stream the motor's readings over the USB serial port in the format the
[Teleplot](https://marketplace.visualstudio.com/items?itemName=alexnesnes.teleplot)
VS Code extension plots live. It works in every mode: the menu, homing, Stroke
Engine and Simple Penetration, the belt tension test and the Drive Tuning Lab.

## Use it

1. Install **Teleplot** in VS Code (Extensions, search "Teleplot", by alexnesnes).
2. Close the PlatformIO serial monitor: only one program can hold the port.
3. Open Teleplot (its icon in the status bar, or the command palette: "Teleplot: Start").
4. Pick the OSSM's port, **115200** baud, and press **Open**.
5. In Teleplot's send box type `plot` and press Enter. The board answers
   `TELEPLOT on every 50 ms` (20 samples a second) and the charts appear, one per value.
6. `plot 100` slows it to every 100 ms (30 to 1000 ms), `plot off` stops it.
   It is off again after every restart.

Teleplot ignores every other line, so `BELT_TENSION`, `DRIVELAB` and `RAD_*` lines
still show in its text panel next to the charts. Drag one chart onto another to
overlay them (for example `lagMm` on `drvLagMm`, or `amps` on `capPct`). Pause,
zoom and CSV export are in Teleplot's toolbar.

Teleplot (or another serial monitor) logs the same lines, and a saved capture
can be reopened in Teleplot later.

## Values

Every value carries the board's `millis()` at the reading it came from. Carriage
values are extension positive: away from home is up.

Every sample (50 ms by default):

| Name | What | Source |
| --- | --- | --- |
| `amps` | Supply current, A (drive register 0x0F) | HAT telemetry |
| `outPct` | Output duty, % | HAT telemetry |
| `windA` | Winding current, A: `amps / duty`, only at duty of 15 % and up | derived (stall test on PR 123) |
| `velMms` | Carriage speed from the encoder, mm/s | HAT telemetry (rpm) |
| `alarm` | Drive alarm code, 0 = none | HAT telemetry |
| `posMm` | Carriage position from the encoder, mm | HAT telemetry |
| `cmdMm` | Commanded position (STEP count), mm | stepper |
| `cmdVelMms` | Commanded speed, mm/s | stepper |
| `lagMm` | Commanded minus measured, mm (the ESP32's following error) | Force Limit |
| `capPct` | The drive's output cap (0x18) as last read or confirmed, % | Force Limit |
| `pressing` | 1 while the carriage is held short of the command | Force Limit |

Once a second, at each full register read the HAT reader already makes:

| Name | What |
| --- | --- |
| `drvLagMm` | The drive's own following error (0x0C/0x0D), mm, same sign as `lagMm` |
| `spd05` | Speed loop gain (0x05) |
| `int06` | Integral time (0x06) |
| `pos07` | Position loop gain (0x07) |
| `acc03` | Acceleration ramp (0x03) |
| `cap18` | Output cap (0x18), % |
| `tempC`, `volts` | Drive temperature and supply voltage |

Tuning values that the Drive Tuning Lab or Stiffness writes show up within a
second of the write.

## Bus and serial load

The stream only prints what the firmware already reads. It sends nothing on
the RS-485 bus and does not change the HAT reader's polling, so the Force
Limit, homing and the tuning writes see the same readings with it on or off.

On the USB side, one sample is about 250 bytes: at 50 ms that is about half
of what 115200 baud carries. The 30 ms floor keeps it below the link's limit.
Each sample goes out in one write, so another task's line never lands inside it.

Staging and production builds leave the command out (no RAM, no `plot`).
