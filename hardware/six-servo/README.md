# Six-servo version

**Unofficial modification, based on the Yeah Hand by Vittorio Lumare. Not yet
printed or tested.**

The original hand moves the ring and little finger with one shared servo. This
version adds a sixth servo, so that every finger has its own. The thumb keeps
its two servos for flexion and rotation.

![Back of the right-hand skeleton with four servos at the wrist](assembly.png)

*Right hand, seen from the back. Red: little finger. Yellow: ring finger with the new servo. Blue: index and middle
finger. The tubes shown are the flexion tubes of the little and ring finger.*

## Parts

There is a set for each hand, in `stl/right` and `stl/left`. The file names end in
`-right` or `-left`.

| File | Replaces | Size (mm) |
|---|---|---|
| `test-piece-servo-bays` | nothing, print this first | 60 x 38 x 54 |
| `skeleton-6-servo` | skeleton | 83 x 72 x 218 |
| `lower-cover-back-6-servo` | lower back cover | 90 x 44 x 140 |
| `lower-cover-front-6-servo` | lower front cover | 90 x 44 x 140 |

You also need a sixth servo, a second set of the two-part spool, and longer
Bowden tubes for the ring, index and middle finger. The holders fit tubes with an
outer diameter of 4 mm, not the 3 mm tubes in the current parts list. All other
parts stay the same.

The palm, the thumb base and the upper cover also differ between the hands. Use the
original parts for the hand you build. The fingers, the spools and the flange are
the same for both.

## Changes to the original

Changed on 2026-12-27:

- The skeleton is 27 mm longer at the wrist. The width is unchanged.
- The ring and little finger were joined only at their shared spool. The little
  finger keeps that spool, and the ring finger gets the new one below it.
- The flexion tube of the ring finger runs past the little finger spool to its
  own holder. In the original it ended next to the tube of the little finger.
- The new servo bay is a copy of the shared bay and sits directly below it.
  The index and middle bays and the base plate move down unchanged.
- The holders for the Bowden tubes are joined to the skeleton. In the source
  file they are separate objects. The lowest holder also moves 2 mm inwards,
  because it cut into the back cover.
- Both lower covers are 27 mm longer. The board holder is unchanged.
- The source file is a left hand. The right hand is its mirror image. The servos
  are not mirrored but turned around, as in the index and middle bays of the
  original.

## Before you print

- Print the test piece first. Check that two servos fit, that the screw holes
  line up, and that the two spools turn freely. In the model the spools are
  0.9 mm apart.
- The base is Rebelia V2, which is Yeah Hand v1.0. The fit with parts from later
  releases has not been checked.
- The source file does not contain the tubes for the extension tendons, for any
  finger, so the skeleton has no holders for them. For the ring and little finger
  there is room to lead each tube down on the side of the index finger and to
  bring the tendon over the top of the narrow part of its spool. It then winds
  against the flexion tendon.
- The firmware does not support the sixth servo yet. It has a setting for the left
  or right hand.

## Simulation

`src/simulate.py` moves the little and ring finger in
[MuJoCo](https://mujoco.org), each through its own spool. In the simulation both
fingers close and open independently and do not touch. The spools turn by about
110 to 120 degrees.

It does not show friction in the tubes, stretch of the tendons, stiffness of the
printed joints, print tolerances or the strength of the servos. The path of the
extension tendons along the fingers is assumed.

## Build the files yourself

Download `hardware/CAD/Rebelia - Hierarchic.blend` from the
[V2 branch of opsobot/rebelia](https://github.com/opsobot/rebelia/tree/V2/hardware/CAD).
Then run, with Python 3.13:

```sh
pip install -r src/requirements.txt
python src/export_source.py "Rebelia - Hierarchic.blend" source
python src/build.py source stl
python src/check.py source stl
python src/simulate.py source stl right video.mp4
```

The video is optional and needs `ffmpeg`. All dimensions of the change are in `src/dimensions.py`.

## Licence

Original design: Copyright Vittorio Lumare,
[opsobot/yeah-hand](https://github.com/opsobot/yeah-hand) and
[opsobot/rebelia](https://github.com/opsobot/rebelia). The original and this
modification are licensed under [CERN-OHL-S-2.0](../LICENSE.txt), without any
warranty. Source location of this version:
<https://github.com/JACEGE/yeah-hand/tree/main/hardware/six-servo>
