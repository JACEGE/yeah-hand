# Six-servo version

**Unofficial modification, based on the Yeah Hand by Vittorio Lumare. Not yet
printed or tested.**

The original hand moves the ring and little finger with one shared servo. This
version adds a sixth servo, so that every finger has its own. The thumb keeps
its two servos for flexion and rotation.

![Back of the skeleton with four servos at the wrist](assembly.png)

*Red: ring finger. Yellow: little finger (new). Blue: index and middle finger.*

## Parts

| File in `stl/` | Replaces | Size (mm) |
|---|---|---|
| `test-piece-servo-bays.stl` | nothing, print this first | 60 x 38 x 54 |
| `skeleton-6-servo.stl` | skeleton | 83 x 72 x 218 |
| `lower-cover-back-6-servo.stl` | lower back cover | 90 x 44 x 140 |
| `lower-cover-front-6-servo.stl` | lower front cover | 90 x 44 x 140 |

You also need a sixth servo, a second set of the two-part spool, and longer
Bowden tubes for the index and middle finger. All other parts stay the same.

## Changes to the original

Changed on 2026-12-27:

- The skeleton is 27 mm longer at the wrist. The width is unchanged.
- The new servo bay is a copy of the ring finger bay and sits directly below it.
  The index and middle bays and the base plate move down unchanged.
- The holders for the Bowden tubes are joined to the skeleton. In the source
  file they are separate objects. The lowest holder also moves 2 mm inwards,
  because it cut into the back cover.
- Both lower covers are 27 mm longer. The board holder is unchanged.

## Before you print

- Print the test piece first. Check that two servos fit, that the screw holes
  line up, and that the two spools turn freely. In the model the spools are
  0.9 mm apart.
- The base is Rebelia V2, which is Yeah Hand v1.0. The fit with parts from later
  releases has not been checked.
- The tubes of the ring and little finger end side by side above the ring spool.
  Put the little finger tube into the holder hole further from that spool, so
  that the two tendons do not cross.
- The source file does not contain the tubes for the extension tendons. Their
  routing to the new spool still has to be worked out.
- The firmware does not support the sixth servo yet.

## Build the files yourself

Download `hardware/CAD/Rebelia - Hierarchic.blend` from the
[V2 branch of opsobot/rebelia](https://github.com/opsobot/rebelia/tree/V2/hardware/CAD).
Then run, with Python 3.13:

```sh
pip install -r src/requirements.txt
python src/export_source.py "Rebelia - Hierarchic.blend" source
python src/build.py source stl
python src/check.py source stl
```

All dimensions of the change are in `src/dimensions.py`.

## Licence

Original design: Copyright Vittorio Lumare,
[opsobot/yeah-hand](https://github.com/opsobot/yeah-hand) and
[opsobot/rebelia](https://github.com/opsobot/rebelia). The original and this
modification are licensed under [CERN-OHL-S-2.0](../LICENSE.txt), without any
warranty. Source location of this version:
<https://github.com/JACEGE/yeah-hand/tree/main/hardware/six-servo>
