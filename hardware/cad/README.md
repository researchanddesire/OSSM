# OSSM CAD

[Open the editable OSSM assembly](ossm-assembly.FCStd). It includes the actuator
on both stand configurations. The single-arm stand is shown by default; hide
its group and show the double-arm group in FreeCAD to switch configurations.
Both use the same origin.

The actuator tree groups linear motion, belt drive, body, PitClamp, end fittings
and fasteners into folders. The motor, carriage and belt each use one multibody
model; the linear rail remains separate.

The primary arm is seated at 30.4° above the base. The double-arm stand retains
its second-joint bend, placing the final arm at 60.8°.

The actuator uses the [curved one-piece front body](actuator/README.md), replacing
the stock front and middle covers. The motor clamp uses the current Onshape
parts, including the one-piece lever with its integral pivot loop. The
[integrated PitClamp PCB enclosure](https://github.com/researchanddesire/community-mods/tree/db87f35d98c90a76d35396fbfbe354a51538c2db/mods/ossm/pitclamp-pcb-enclosure)
remains mounted on the final arm of each stand; its files are in the community mods.

See the [lower-pivot parts and print files](stand/lower-pivot/README.md).

STEP models for the parts in [the hardware BOM](../bom.csv):

- `actuator/`: body, belt clamps, tensioner, jam nut and 24 mm rail adapter,
  plus the curved-front native source and export manifest.
- `stand/`: PCB enclosure, PitClamp parts, lower pivots, feet and end caps.
- [remote/](remote/README.md): wired remote body and knobs.
- `end-effectors/`: flange base and 50/63 mm rings.
- [jigs/](jigs/README.md): the actuator's two assembly jigs, a bearing
  alignment jig and a 3.8 mm pulley spacer, with their print projects.

The single-arm stand is sold as the **1-arm stand** and the double-arm stand as
the **2-arm stand**.

STEP files are CAD interchange models. The pulley spacer has no STEP model
and is published as an STL. Most use millimetres; the original PCB mount base
and lid use metres. Pivot plate 1 is the right plate; plate 2 is the left.
The pivot plates and handle spacers belong to the discontinued pivot-plate
stand and are kept for existing stands.
The upper-and-handle BOM entry links to [its own page](stand/README.md).
