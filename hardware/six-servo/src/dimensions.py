"""Dimensions of the change, in millimetres and in model coordinates.

z points to the fingers and -y to the back of the hand. All values were
measured on the skeleton of the original model.
"""

# Bay centres in the original, halfway between the two screw rows of a servo.
RING_BAY_Z = -172.22
UPPER_BAY_Z = -197.09

# Distance from the ring bay to the new bay, and so the added length of the hand.
# The ring and little spools sit in one column, so this must be larger than the
# outer diameter of a spool (24.9 mm, or 25.8 mm in the assembly model).
ADDED_LENGTH = 27.0

# Border between the ring bay and the bay below it, halfway between the screw
# rows of the two servos. The skeleton is cut here.
SKELETON_CUT_Z = -184.65

# The opening of the thumb servo starts just above this height, so the ring bay
# is copied only up to here.
RING_BAY_TOP_Z = -160.0

# The cover is cut above the board holder and below its upper pins, so that the
# holder and all four pin pairs keep their shape.
COVER_CUT_Z = -159.0

# Overlap between joined pieces, so that they fuse into one solid.
OVERLAP = 0.01

# Test print: the ring bay and the new bay.
TEST_TOP_Z = -158.0
TEST_BOTTOM_Z = SKELETON_CUT_Z - ADDED_LENGTH

# The tube holder of the index/middle spool sits below this height and right of
# this x. It moves down together with its spool.
MOVED_TUBE_HOLDER_TOP_Z = -160.0

# In the original this holder cuts into the back cover, so it moves inwards.
MOVED_TUBE_HOLDER_X = -2.0

# Largest deviation allowed when reducing the triangles of the covers.
COVER_TOLERANCE = 0.01

# Servo body (Waveshare ST3215) and the centre of the pocket.
SERVO_LENGTH = 45.2
SERVO_WIDTH = 24.7
POCKET_X = 0.05

# Centre of the lowest servo bay in the original.
LOWER_BAY_Z = -222.52
