# OSSM actuator

The actuator component models come from the [Onshape source](https://cad.onshape.com/documents/d520ea9a8cadb4ae8681f59b/w/00b211a6fa3b76c59ef28f4e/e/5f2c80d9d9c2433a7be7f789),
exported on 2026-10-30: the 57AIM motor, 350 mm rail and carriage, belt, pulley,
end fittings, body and visible fasteners. The earlier combined stand/actuator
assembly is preserved with the optional
[PitClamp PCB enclosure community mod](https://media.githubusercontent.com/media/researchanddesire/community-mods/db87f35d98c90a76d35396fbfbe354a51538c2db/mods/ossm/pitclamp-pcb-enclosure/cad/ossm-assembly.FCStd).

The actuator uses three multibody models, each retaining separate solids:

- 57AIM30 motor (10 solids): [FreeCAD](57aim30-motor.FCStd) · [STEP](57aim30-motor.step).
- MGN12H carriage (9 solids): [FreeCAD](mgn12h-carriage.FCStd) · [STEP](mgn12h-carriage.step).
- GT2 9 mm belt (2 solids): [FreeCAD](gt2-9mm-belt.FCStd) · [STEP](gt2-9mm-belt.step).

The rail remains a separate part.

The [curved one-piece front](curved-front/) by Lucy Chapar replaces
`body-cover.step` and `body-middle.step`. Its native FreeCAD source and STEP
are included. Omit the two cover-to-middle joining screws and side-loaded nuts.
The separate stock cover exports remain available for other configurations.

The motor clamp uses the source's one-piece overcenter lever and integral
pivot loop. The upper jaw, dogbones and motor adapter remain separate parts.
The optional mod's matched clamp STEP files are in [community mods](https://github.com/researchanddesire/community-mods/tree/main/mods/ossm/pitclamp-pcb-enclosure/cad/actuator-pitclamp).
The optional mod assembly uses an integrated enclosure lower with a 6 mm
hinge passage and an M6 × 25 screw. That lower is separate from the
recommended Mini lower and PCB case in the [hardware BOM](../../bom.csv).

[source.json](source.json) maps the Onshape exports to local files, records
which existing components were retained, and identifies omitted duplicate
motor bolts. STEP files use millimetres. `24mm-thread.step` is the male end
adapter; `24mm-jam-nut.step` is a separate part.

The source closed-clamp pose contains small rigid-body overlaps, including
118.239 mm³ between the motor adapter and upper jaw. They are retained from
Onshape; clamp clearance and physical fit remain open checks.

The original lower and middle body STEP files retain source import defects.
The preserved mod assembly uses a geometry-preserving 0.001 mm tolerance
repair for the lower body and the curved front replacement. Details are in
the manifest.

Hardware source follows [CERN-OHL-S-2.0](../../../LICENSES/CERN-OHL-S-2.0.txt).
