# OSSM PCB sources

## Controller V2.3

- [DipTrace PCB](controller/OSSM_rev2_3.dip)
- [DipTrace schematic](controller/OSSM_rev2_3.dch)
- [Schematic PDF](controller/schematic.pdf)

Some part names in these files are wrong or easy to misread. Use these parts:

| Part | Use | In the files |
| --- | --- | --- |
| D11 | 60 V, 20 A Schottky diode in TO-252 (DPAK), for example SL2060DS | LCSC C2763870 and Digi-Key 497-13450-6-ND are a 650 V silicon carbide diode. Don't order by these numbers. |
| C10 | 10 µF X5R capacitor in 0402 | The footprint is right. The "0603" in the name is wrong. |
| U4 | SP3232EEA-L/TR | Don't use the MAX232ECPWR. It needs 4.5 V to 5.5 V, and U4 runs from 3.3 V. |
| D2 | ESD36VD5B (36 V, SOD-523) | The "3V3" is only in the name of the footprint. |
| C12 | 1500 µF, 50 V electrolytic capacitor, 12.5 x 30 mm | Mounted on the bottom side and bent by 90 degrees. |

## Wired remote

- [Eagle PCB](remote/remote.brd)
- [Eagle schematic](remote/remote.sch)
