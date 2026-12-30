# PitClamp upper and handle

The BOM's “PitClamp v1.1 Upper + Handle” entry is the upper and its handle
printed in place as one part:

- [Upper v1.1 + handle, print in place](pitclamp-upper-handle-print-in-place-v1.1.step)

The PitClamp Mini and every lower PitClamp use it. It needs no pivot screw.
The separate [upper v1.1](pitclamp-upper-v1.1.step) and
[handle](pitclamp-handle.step) remain available; joining them takes an
M4 screw and nut that the kit does not include.

## Motor ring

[57AIM ring v1.1](57aim-ring-v1.1.step) · [print file](57aim-ring-v1.1.stl)

The four pockets in its back hold the M5 nuts of the motor screws. They are
8.2 mm across flats since December 2026 (8.0 mm before), so that the nuts go in
by hand. Every wall of a pocket moved 0.1 mm out and nothing else changed, so
rings with either pocket fit the same clamp and motor. Print the ring as it lies
in the file, pockets facing up.

The new fit still needs a test print. The [nut pocket test](57aim-ring-nut-pocket-test.stl)
is one corner of the ring five times, with pockets of 8.0, 8.1, 8.2, 8.3 and
8.4 mm. The [dots in front](57aim-ring-nut-pocket-test.png) of each pocket count
them from 1 to 5.

## Current actuator clamp

The [actuator-source variant](actuator-pitclamp/README.md) includes the refreshed
upper, motor adapter, dogbones and one-piece lever with integral pivot loop.
It is used by the editable actuator assembly; the Mini/BOM references above
remain available as their matched earlier set.

## Pivot-plate stand

This is Stand 1.0, the stand the OSSM ships with. Its printed parts:

- [Pivot plate 1](pivot-plate-1.step) (right) and [pivot plate 2](pivot-plate-2.step) (left)
- [Handle spacer](handle-spacer.step), eight per stand
- [Foot](foot.step), four, and [end cap](end-cap.step), six
- The PitClamp Mini on the arm: [lower v1.1](pitclamp-lower-v1.1.step), the upper
  and handle above, and the [hex](pitclamp-dogbone-hex.step) and
  [round](pitclamp-dogbone-round.step) dogbones

It also takes two M6 × 25 adjustable handles and two 38 mm rubber washers. All
its parts are in the [parts list](../../bom.csv), and its build guide is Stand
1.0 on
[ohai.researchanddesire.com/ossm/build-guides](https://ohai.researchanddesire.com/ossm/build-guides).
Stand 0.0 there is the same stand with the earlier PitClamp Mini, whose
[handle](pitclamp-handle.step) is a separate part.

## Lower pivot

[Lower Pitclamp pivot](lower-pivot/) includes the active lower clamp, the
passive pivot, the reinforced print project and both stand assemblies.

The two stands built with it are not released yet. Every hinge has one active
lower PitClamp on one side of the arm and one passive pivot on the other:

- **1-arm stand:** the single hinge.
- **2-arm stand:** the double hinge, two arms in series, so two active lower
  PitClamps and two passive pivots.

The parts of one hinge are in [its own notes](lower-pivot/README.md#how-a-hinge-is-built),
not in the parts list. The stands use only fastener sizes the OSSM already ships.

## Multicolor PCB cover

[FreeCAD](pcb-mount-lid-multicolor.FCStd) ·
[STEP](pcb-mount-lid-multicolor.step) ·
[3MF](../../print-files/3mf/pcb-mount-lid-multicolor.3mf) ·
[Printing notes](../../print-files/3mf/README.md)
