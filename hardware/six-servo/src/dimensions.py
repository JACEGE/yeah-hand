"""Dimensions of the change, in millimetres and in model coordinates.

They describe the left hand, like the original model.

z points to the fingers and -y to the back of the hand. All values were
measured on the skeleton of the original model.
"""

# The original drives the ring and little finger from one "shared" servo bay. Here
# the little finger keeps that bay, and the ring finger gets the new one below.

# Bay centres in the original, halfway between the two screw rows of a servo.
SHARED_BAY_Z = -172.22
UPPER_BAY_Z = -197.09

# Distance from the shared bay to the new bay. The little and ring spools sit in
# one column, so this must be larger than the outer diameter of a spool (24.9 mm,
# or 25.8 mm in the assembly model).
NEW_BAY_DISTANCE = 26.6

# Added length of the hand. The bays below move down by this much. It is larger
# than the distance above, because the original leaves only 0.15 mm between the
# servos of the shared bay and the bay below it.
ADDED_LENGTH = 27.0

# Border between the shared bay and the bay below it, halfway between the screw
# rows of the two servos. The skeleton is cut here.
SKELETON_CUT_Z = -184.65

# The opening of the thumb servo starts just above this height, so the shared
# bay is copied only up to here.
SHARED_BAY_TOP_Z = -160.0

# The cover is cut above the board holder and below its upper pins, so that the
# holder and all four pin pairs keep their shape.
COVER_CUT_Z = -159.0

# Overlap between joined pieces, so that they fuse into one solid.
OVERLAP = 0.01

# Test print: the shared bay and the new bay.
TEST_TOP_Z = -158.0
TEST_BOTTOM_Z = SKELETON_CUT_Z - ADDED_LENGTH

# The original holder of the middle finger tube is below this height. It is replaced,
# because it cuts into the back cover.
OLD_MIDDLE_HOLDER_TOP_Z = -160.0

# Flexion tube of the middle finger: a guide at the old position of the holder and
# a new holder further down. Between them and the ring finger there is room for
# the free flexion tendon of the index finger, which ends its tube higher up.
MIDDLE_GUIDE_TOP = (26.6, -17.65, -165.0)
MIDDLE_GUIDE_BOTTOM = (27.0, -17.65, -172.0)
MIDDLE_HOLDER_TOP = (27.0, -17.65, -192.0)
MIDDLE_HOLDER_STOP = (26.7, -17.65, -198.0)
MIDDLE_HOLDER_BOTTOM = (26.6, -17.65, -204.0)
MIDDLE_HOLDER_DIAMETER = 6.0
MIDDLE_HOLDER_FOOT = 3.0  # towards the back plate

# Flexion tube of the ring finger, as (x, y, z) points on its axis. It passes a
# guide next to the holder of the little finger, runs past the little spool and
# ends in a holder of its own, which aims the tendon at the ring spool.
RING_GUIDE_TOP = (12.2, -17.65, -144.0)
RING_GUIDE_BOTTOM = (10.76, -17.65, -153.0)
RING_HOLDER_TOP = (7.56, -17.65, -173.0)
RING_HOLDER_STOP = (4.85, -17.65, -179.0)
RING_HOLDER_BOTTOM = (3.5, -17.65, -182.0)

# Axes of the servo flanges, from the screw holes and the Waveshare drawing.
SHARED_FLANGE_X = -13.4
TURNED_FLANGE_X = 13.8

# Recess around each flange opening. The lower rim of a spool reaches 0.6 mm into
# the back plate and is slightly larger than the opening.
SPOOL_RIM_RADIUS = 10.44
SPOOL_RECESS_RADIUS = 11.0
SPOOL_RECESS_Y = (-16.0, -14.4)

# Any point inside the original ring tube, and inside its original passage. Both
# are left out, because the tube no longer ends there.
OLD_RING_TUBE_POINT = (-5.0, -20.0, -60.0)
OLD_RING_PASSAGE_POINT = (10.67, -17.91, -149.0)

TUBE_DIAMETER = 3.9  # press fit for a 4 mm tube, as in the original
GUIDE_DIAMETER = 4.3  # the tube slides through
TENDON_HOLE_DIAMETER = 3.4  # smaller than the tube, so that it stops here
HOLDER_WIDTH = 6.4
HOLDER_Y = (-20.8, -15.5)  # reaches 0.1 mm into the back plate

# Largest deviation allowed when reducing the triangles of the covers.
COVER_TOLERANCE = 0.01

# The flexion tubes get room in the upper back cover by cutting them out shifted by
# these distances in y.
FLEXION_GROOVE_SHIFTS = (-0.4, 0.0, 1.5, 3.0)

# Servo body (Waveshare ST3215) and the centre of the pocket.
SERVO_LENGTH = 45.22
SERVO_WIDTH = 24.72
POCKET_X = 0.05

# Centre of the lowest servo bay in the original.
LOWER_BAY_Z = -222.52

# Flexion tendons between the end of their tube and their spool.
INDEX_TENDON_START = (20.4, -20.7, -131.3)
LITTLE_TENDON_START = (2.7, -17.65, -156.76)
SPOOL_X = -13.4
FLEXION_GROOVE_RADIUS = 9.35
TENDON_DIAMETER = 1.0

# Servo screws in the back plate of the shared bay. The tendons pass the first
# column. A bay with a turned servo has its columns at the shift minus x.
SCREW_COLUMNS_X = (-5.08, 15.57)
TURNED_SCREW_SHIFT_X = 0.39
SCREW_HOLE_RADIUS = 1.5
BACK_PLATE_Y = -14.0
SCREW_ROW_OFFSET = 10.25
SCREW_HEAD_DIAMETER = 5.0
SCREW_HOLE_LOOSE_DIAMETER = 2.3  # an M2 screw turns freely
SCREW_HEAD_LOOSE_DIAMETER = 4.2
SCREW_HOLE_THREAD_DIAMETER = 1.7  # an M2 screw cuts its thread
SCREW_HEAD_Y = (-18.1, -15.6)
# The heads of the servo screws are sunk, so that M2x5 screws reach 2.5 mm into the
# servo. Wall: bearing surface of the original, and the side where the head is.
SCREW_POCKET_RADIUS = 2.7
SCREW_POCKET_DEPTH = 1.22
BACK_WALL = (-15.58, -1)
THUMB_WALL = (19.31, 1)
THUMB_SCREW_COLUMNS_X = (-21.4, -0.9)
THUMB_BAY_Z = -130.6

# The servo for the thumb flexion goes in from the back. The holders of the extension
# tubes must stay out of its way: x and z range of the servo, plus 0.5 mm.
THUMB_SERVO_X = (-24.0, 1.7)
THUMB_SERVO_Z = (-159.9, -113.6)

# M3 screws that hold the fingers in their seats: x, z.
SEAT_SCREWS = {
    "index": (31.8, -54.58),
    "middle": (12.16, -54.57),
    "ring": (-9.1, -58.61),
    "little": (-31.5, -68.71),
}
SEAT_SCREW_HOLE_DIAMETER = 3.3
SEAT_SCREW_Y = (-9.0, 0.5)
# In V1 the tab of the little finger ends higher than its screw hole in V2.
SEAT_TAB_EXTENSION = {"little": 1.7}

# Passages for the flexion tendons below the finger seats, relative to the seat screw:
# y and height at the back and at the front, where the height is the same for all.
FLEXION_BACK_Y = -8.0
FLEXION_BACK_DROP = 13.0
FLEXION_FRONT_Y = {"index": 3.0, "middle": 3.0, "ring": 3.5, "little": 3.5}
FLEXION_FRONT_DROP = 8.0
FLEXION_SEAT_DEPTH = 8.0  # the tube goes in from the back up to here
FLEXION_TUBE_DIAMETER = 4.2
FLEXION_TENDON_DIAMETER = 2.5
FLEXION_PLATE_Y = 8.3  # hole in the plate in front of the finger
FLEXION_PLATE_Z = (1.0, 12.0)

# Screws of the rigid palm: mark in the skeleton, and the direction of the screw head.
PALM_SCREWS = (
    ((-37.0, 6.9, -69.9), "y"), ((-27.4, 18.3, -131.0), "y"),
    ((28.6, 3.4, -132.4), "x"), ((41.0, 1.7, -56.6), "x"),
)  # fmt: skip
PALM_PILOT_DIAMETER = 1.6
PALM_PILOT_DEPTH = 7.0
