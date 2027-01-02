# Six-servo version

**Unofficial modification, based on the Yeah Hand by Vittorio Lumare. Not yet
printed. The fit was checked in the model only.**

The original hand moves the ring and little finger with one shared servo. This
version adds a sixth servo, so that every finger has its own. The thumb keeps
its two servos for flexion and rotation.

![Back of the right-hand skeleton with four servos at the wrist](assembly.png)

*Right hand, seen from the back. Red: little finger. Yellow: ring finger with the
new servo. Blue: middle finger. Green: index finger. Every finger has one tube for
the flexion tendon and one for the extension tendon.*

## Parts

There is a set for each hand, in `stl/right` and `stl/left`. The file names end in
`-right` or `-left`.

| File | Replaces | Size (mm) |
|---|---|---|
| `test-piece-servo-bays` | nothing, optional fit test | 60 x 38 x 54 |
| `skeleton-6-servo` | skeleton | 83 x 72 x 218 |
| `tube-holder-little` | nothing, new part | 15 x 12 x 9 |
| `lower-cover-back-6-servo` | lower back cover | 90 x 44 x 140 |
| `lower-cover-front-6-servo` | lower front cover | 90 x 44 x 140 |
| `upper-cover-back-6-servo` | upper back cover | 89 x 49 x 102 |
| `thumb-connector-cylinder-head` | thumb connector, optional | 20 x 21 x 12 |
| `thumb-base-cylinder-head` | thumb base, optional | 66 x 33 x 49 |

You also need a sixth servo and a second set of the two-part spool. All other parts
stay the same.

The two optional thumb parts have pockets for M3 screws with a cylinder head: four M3x6
for the connector and one M3x8 through the base. The original needs countersunk screws.
Use both parts together. At the fingers (M3x12) and the thumb (two M3x16) cylinder heads
fit without a change.

The palm and the thumb base also differ between the hands. Use the
original parts for the hand you build. The fingers, the spools and the flange are
the same for both.

## Changes to the original

Changed on 2026-12-27:

- The skeleton is 27 mm longer at the wrist. The width is unchanged.
- The ring and little finger were joined only at their shared spool. The little
  finger keeps that spool, and the ring finger gets the new one below it.
- The flexion tube of the ring finger runs past the little finger spool to its
  own holder. In the original it ended next to the tube of the little finger.
- The new servo bay is a copy of the shared bay and sits 26.6 mm below it.
  The index and middle bays and the base plate move down unchanged.
- The back plate has a shallow round pocket around each of the four flange
  openings. Without it, the rim of the spool would rub on the plate.
- The holders for the Bowden tubes are joined to the skeleton. In the source
  file they are separate objects.
- The lowest holder, for the middle finger, is replaced by a guide and a slimmer
  holder, because it cut into the back cover.
- Each finger gets two holders for the tube of its extension tendon. The original
  file has none.
- Both lower covers are 27 mm longer. The board holder is unchanged.
- Both back covers have grooves on the inside for the tubes. In the original file
  the flexion tubes already cut into the upper one.
- The passages for the flexion tendons below the finger seats are cut out, with a stop
  for the tube at the back and a hole in the plate in front of each finger. The source
  file does not have them. Changed on 2027-01-02, older skeletons have to be drilled.
- The holes for the M3 finger screws are 3.3 mm wide instead of 2.9 mm, and the holes
  for the palm screws are 7 mm deep instead of marks. Changed on 2027-01-02.
- The source file is a left hand. The right hand is its mirror image. The servos
  are not mirrored but turned around, as in the index and middle bays of the
  original.

## Tubes and tendons

Use PTFE tube with an **outer diameter of 4 mm** and an inner diameter of 2 mm for all
eight tubes, as sold for 3D printers. The holders of the original file are made for 4 mm. The
3 mm tube in the current parts list is probably for a later release. It would be loose
here and would slip through the stops.

| Finger | Extension tube |
|---|---|
| Little | 60 mm |
| Ring | 57 mm |
| Middle | 101 mm |
| Index | 119 mm |

Cut the tubes a little longer and shorten them to fit. The order matters where they
cross:

1. Put in the four flexion tubes first.
2. Then push each extension tube into both of its holders until it rests on the stops.
3. Lead the extension tendon from the small hole in the back of the finger seat
   into the tube.
4. At the wrist, lead it over the top of the narrow part of the spool, so that it winds
   against the flexion tendon. The tendon of the ring finger passes next to the narrow part of
   the little finger spool, and the tendon of the middle finger passes the index
   finger spool in the same way.

`src/check.py` checks these paths against the skeleton, the covers, the spools and each
other. The tubes are modelled as fixed curves. Real tubes will lie a little
differently, and neighbours may touch.

## Servo fit

`src/check_servo.py` places the official
[3D model from Waveshare](https://files.waveshare.com/upload/5/59/ST3215-3D.zip)
in all four wrist bays of both hands. Waveshare gives the same outer dimensions for the
[ST3215](https://www.waveshare.com/wiki/ST3215_Servo) and the
[ST3215-HS](https://www.waveshare.com/wiki/ST3215-HS_Servo_Motor), so the result
holds for both.

| Check | Result |
|---|---|
| Servo body in its bay | no overlap |
| Screw holes (M2) | all 16 line up and can be reached with a 4 mm screwdriver |
| Screw heads | sunk by 1.2 mm at five servos, so that M2x5 reaches 2.5 mm into the servo |
| Flange in its opening | at least 0.4 mm of clearance all around |
| Spool rim to back plate | 0.5 mm |
| Servo to servo | at least 0.5 mm |
| Spools to back cover | at least 0.6 mm |
| Servos to front cover | at least 1.4 mm |

The way in was checked as well:

1. Start with the lowest servo, while the bay above it is empty. Take its flange
   off and plug in both cables first. The rim of the base is in the way, so tilt
   the servo by about 17 degrees. Then screw the flange back on through the
   opening in the back plate.
2. The other three servos go straight in from the front, with the flange mounted.
3. The servo for the thumb flexion goes in from the back, with its output side to the
   front. Then screw on `tube-holder-little` with one M2x8. This holder sits behind the
   servo. In versions before 2026-12-31 it was part of the skeleton and blocked the
   servo, so it has to be cut off there.
4. The servo for the thumb rotation goes in from the front, without its flange. Lift it
   by 2 mm over the rim of the floor.
5. Only the flange on the output side is needed.
6. Measure the depth of the screw holes in the servo first. They are 1.6 mm deep in the
   Waveshare model. If M2x5 is too long, put thin washers under the heads. The wall at the
   thumb rotation servo is only 1.4 mm thick and needs M2x3.

The driver board comes closest to the ring finger servo, with only 0.2 mm in the
assembly model. If they touch, put thin washers under the board.

The model does not show print tolerances or how stiff the cables are.

## Before you print

- The test piece holds the two bays of the ring and little finger. It shows
  within a small print whether your printer keeps the clearances above.
- The base is Rebelia V2, which is Yeah Hand v1.0. The fit with parts from later
  releases has not been checked.
- The little finger servo needs ID 6 and a firmware build with `HAND_SERVO_COUNT 6`
  ([pull request 2](https://github.com/JACEGE/yeah-hand/pull/2)). That firmware has
  not run on a real hand yet. It has a setting for the left or right hand.

## Simulation

`src/simulate.py` moves the whole hand in [MuJoCo](https://mujoco.org) with all six
servos: each finger alone, the thumb, its rotation, and a grasp with everything at once.
It includes the friction in every bend of the tendon paths, the springy TPU joints and
the torque limits of the firmware (33 % for the fingers, 30 % for the thumb).

With the expected values (friction 0.10 in the tubes, 26 MPa for the TPU):

| Digit | Force left after the path, flexion / extension | Joints when closed |
|---|---|---|
| Little | 66 % / 87 % | 75, 39, 30 degrees |
| Ring | 71 % / 83 % | 80, 42, 33 degrees |
| Middle | 71 % / 82 % | 85, 43, 34 degrees |
| Index | 77 % / 82 % | 82, 44, 33 degrees |
| Thumb | 85 % / 90 % | 37, 59 degrees |

- Every finger follows only its own servo and opens fully again.
- The spools turn by up to about 205 degrees. That fits into one turn of the servo.
- With twice the friction the fingers still close. If the TPU is also twice as stiff,
  the fingers and the thumb stop earlier. Use TPU 95A or softer.
- Turning the thumb also bends it by about 10 degrees, because its tendons pass beside
  the rotation axis, as in the original.

Friction and joint stiffness are assumed. The simulation does not show print
tolerances, the strength of the holders and tube ends, how the real tubes lie, wear, or
the grip on an object.

## Rigid fingers without TPU

`stl/right/rigid` and `stl/left/rigid` hold fingers, a thumb and a palm that are printed
from one rigid material such as PETG. They are an alternative to the original TPU parts
and need no multi-material printer.

- Each finger has four parts, numbered from the seat to the tip. The thumb has three.
- The joints turn on 14 screws M2x12. Tighten them only until the joint still moves freely.
- The parts lie on the bed as they are printed. The fingers need only small supports from the bed,
  under the seat and the thumb; the palm needs tree supports.
- The seat in the skeleton is the same as for the TPU fingers, so they can be exchanged later.
- The palm has four holes for screws M2x10, which cut their thread in the skeleton.
- Each seat has a canal for the extension tendon. The flexion tendon passes in front of it.
- In V1 the tab of the little finger ends 1.1 mm higher than the screw hole of the V2
  skeleton, so the rigid part has a longer tab. The TPU finger from V1 would need the same.
- `rigid-*-1` from before 2027-01-02 lack these canals, and the two screw holes of
  `rigid-thumb-1` were nearly closed. The parts 2 to 4 have not changed.
- The rigid joints have no spring. The extension tendon alone opens the finger.
- One tendon runs up the middle canal, through the hole in the tip to the back, and
  down again. Fix it at the tip so that it cannot slip.

In the model the joints bend freely by 80, 80 and 60 degrees, and the thumb by 60 and
65 degrees. The shapes come from the V1 files of Rebelia. A first
right hand has been printed, but it has not moved yet.

## Build the files yourself

Download `hardware/CAD/Rebelia - Hierarchic.blend` from the
[V2 branch of opsobot/rebelia](https://github.com/opsobot/rebelia/tree/V2/hardware/CAD).
Then run, with Python 3.13:

```sh
pip install -r src/requirements.txt
python src/export_source.py "Rebelia - Hierarchic.blend" source
python src/build.py source stl
python src/check.py source stl
python src/check_servo.py ST3215.step source stl
python src/simulate.py source stl right video.mp4
python src/rigid_digits.py source V1_STL_DIR stl/left/skeleton-6-servo-left.stl stl/right/rigid right
```

`V1_STL_DIR` is `hardware/CAD/STL` in the V1 branch of opsobot/rebelia.

`ST3215.step` is in the Waveshare download linked above. The video is optional and
needs `ffmpeg`. All dimensions of the change are in `src/dimensions.py`.

## Licence

Original design: Copyright Vittorio Lumare,
[opsobot/yeah-hand](https://github.com/opsobot/yeah-hand) and
[opsobot/rebelia](https://github.com/opsobot/rebelia). The original and this
modification are licensed under [CERN-OHL-S-2.0](../LICENSE.txt), without any
warranty. Source location of this version:
<https://github.com/JACEGE/yeah-hand/tree/main/hardware/six-servo>
