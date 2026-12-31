"""Paths, holders and cover grooves of the tubes for the extension tendons.

The original model has none of these. Like dimensions.py, this file describes the
left hand in millimetres: z points to the fingers and -y to the back of the hand.

An extension tendon leaves its finger through a small hole in the back of the
finger seat. It runs free to its tube, through the tube to the wrist, and then
over the narrow part of its spool. There it winds against the flexion tendon.
"""
import math
from dataclasses import dataclass

from manifold3d import Manifold

import dimensions as dim
from geometry import rod, union

TUBE_OUTER_DIAMETER = 4.0
STOP_LENGTH = 1.5  # at both ends the tube rests against a wall with a small hole
STOP_HOLE_DIAMETER = 2.4
HOLDER_LENGTH = 7.0
WALL = 1.3
FOOT_HEIGHT = 0.2

# Middle of the narrow part of a spool on its flange, and its radius.
SPOOL_NECK_Y = -24.6
SPOOL_NECK_RADIUS = 4.05

# This lower holder sits behind the thumb flexion servo, so it is a separate part.
# Position of its M2x8 screw, bearing surface of the head, and the face of the skeleton.
LOOSE_HOLDER = "little"
LOOSE_HOLDER_SCREW = (-27.2, -154.0)  # x, z
LOOSE_HOLDER_HEAD_Y = -18.0
LOOSE_HOLDER_FACE_Y = -15.6

GROOVE_CLEARANCE = 0.3
GROOVE_DEPTH = 12.0  # towards the skeleton, so that the cover can be put on


@dataclass(frozen=True)
class Path:
    """Extension tendon and tube of one finger."""

    seat: tuple  # where the tendon leaves the finger seat
    tube: tuple  # points on the axis, from the finger to the wrist
    spool: tuple  # x and z of the spool axis
    upper_foot_y: float  # inside the wall that carries the upper holder
    lower_foot: tuple  # x range and y of the foot of the lower holder
    upper_top_y: float = -math.inf  # the holder is open above this height

    @property
    def tendon_end(self):
        """Point where the tendon touches its spool, coming over the top."""
        x, z = self.spool
        dx, dz = self.tube[-1][0] - x, self.tube[-1][2] - z
        radius = SPOOL_NECK_RADIUS + dim.TENDON_DIAMETER / 2
        angle = math.atan2(dz, dx) + math.acos(radius / math.hypot(dx, dz))
        return (
            x + radius * math.cos(angle),
            self.tube[-1][1],
            z + radius * math.sin(angle),
        )

    @property
    def length(self):
        return sum(math.dist(a, b) for a, b in zip(self.tube, self.tube[1:]))

    def tube_body(self):
        """The tube itself, from stop to stop."""
        radius = TUBE_OUTER_DIAMETER / 2
        first = towards(self.tube[0], self.tube[1], radius)
        last = towards(self.tube[-1], self.tube[-2], radius)
        return polyline((first, *self.tube[1:-1], last), TUBE_OUTER_DIAMETER)


RING_SPOOL_Z = dim.SHARED_BAY_Z - dim.NEW_BAY_DISTANCE
PATHS = {
    "little": Path(
        seat=(-30.9, -10.2, -66),
        tube=(
            (-27.2, -20.8, -99), (-26.4, -20.6, -110), (-23.6, -20.4, -125),
            (-19.6, -20.6, -139), (-17.95, SPOOL_NECK_Y, -150),
            (-17.95, SPOOL_NECK_Y, -157.5),
        ),
        spool=(dim.SHARED_FLANGE_X, dim.SHARED_BAY_Z),
        upper_foot_y=-14.4,
        lower_foot=(-29.5, -25.0, -15.0),
        upper_top_y=-21.8,
    ),
    "ring": Path(
        seat=(-8.8, -10.2, -55.5),
        tube=(
            (-1.2, -19.0, -100), (2.3, -21.0, -107), (5.4, -23.8, -113),
            (8.8, -25.2, -120), (9.0, -25.2, -128), (6.5, -25.0, -140),
            (5.2, SPOOL_NECK_Y, -146), (4.2, SPOOL_NECK_Y, -153),
        ),
        spool=(dim.SHARED_FLANGE_X, RING_SPOOL_Z),
        upper_foot_y=-14.4,
        # On top of the holder for the flexion tubes.
        lower_foot=(3.0, 7.0, -20.2),
    ),
    "middle": Path(
        seat=(12.2, -10.2, -51.5),
        tube=(
            (5.9, -18.7, -100), (7.1, -20.6, -107), (10.5, -24.2, -114),
            (13.6, -25.2, -120), (13.3, -25.0, -130), (11.3, -24.9, -142),
            (4.9, SPOOL_NECK_Y, -187), (4.9, SPOOL_NECK_Y, -198),
        ),
        spool=(dim.TURNED_FLANGE_X, dim.LOWER_BAY_Z - dim.ADDED_LENGTH),
        upper_foot_y=-14.4,
        lower_foot=(1.6, 8.0, -15.0),
    ),
    "index": Path(
        seat=(31.8, -10.2, -51.5),
        tube=(
            (36.0, -14.5, -84), (35.0, -15.2, -90), (30.8, -18.9, -103),
            (27.4, -20.9, -112), (25.7, -20.8, -126), (23.3, -21.2, -138),
            (21.6, -23.6, -145), (17.5, SPOOL_NECK_Y, -156),
            (9.25, SPOOL_NECK_Y, -187), (9.25, SPOOL_NECK_Y, -198),
        ),
        spool=(dim.TURNED_FLANGE_X, dim.UPPER_BAY_Z - dim.ADDED_LENGTH),
        upper_foot_y=-7.0,
        lower_foot=(6.0, 12.5, -15.0),
        upper_top_y=-15.8,
    ),
}  # fmt: skip


def polyline(points, diameter):
    return union([rod(a, b, diameter) for a, b in zip(points, points[1:])])


def towards(start, end, distance):
    """Point at a distance from start in the direction of end."""
    share = distance / math.dist(start, end)
    return tuple(a + (b - a) * share for a, b in zip(start, end))


def holder_ends(end, inner, before):
    """Outer and inner end of a holder at one end of a tube."""
    return towards(end, before, STOP_LENGTH), towards(end, inner, HOLDER_LENGTH)


def disc(point, diameter):
    """Thin round disc across the direction of the fingers."""
    body = Manifold.cylinder(dim.OVERLAP, diameter / 2, quality=48, center=True)
    return body.translate(point)


def foot(x_min, x_max, y, z):
    size = (x_max - x_min, FOOT_HEIGHT, dim.OVERLAP)
    return Manifold.cube(size).translate((x_min, y - FOOT_HEIGHT, z))


def thumb_servo_way():
    """Space behind the thumb flexion servo, which is put in from the back."""
    (x_min, x_max), (z_min, z_max) = dim.THUMB_SERVO_X, dim.THUMB_SERVO_Z
    box = Manifold.cube((x_max - x_min, 60, z_max - z_min))
    return box.translate((x_min, -60, z_min))


def build_holder_pair(path):
    """Solid upper and lower holder of one tube, before drilling."""
    width = TUBE_OUTER_DIAMETER + 2 * WALL
    ends = holder_ends(path.tube[0], path.tube[1], path.seat)
    upper = Manifold.batch_hull(
        [disc(point, width) for point in ends]
        + [
            foot(x - width / 2, x + width / 2, path.upper_foot_y, z)
            for x, _, z in ends
        ]
    )
    if path.upper_top_y > -math.inf:
        upper = upper.trim_by_plane((0, 1, 0), path.upper_top_y)
    ends = holder_ends(path.tube[-1], path.tube[-2], path.tendon_end)
    lower = Manifold.batch_hull(
        [disc(point, width) for point in ends]
        + [foot(*path.lower_foot, z) for _, _, z in ends]
    )
    return upper, lower


def build_fixed_holders():
    """All holders that are part of the skeleton, before drilling."""
    pairs = {name: build_holder_pair(path) for name, path in PATHS.items()}
    holders = [
        holder
        for name, (upper, lower) in pairs.items()
        for holder in ((upper,) if name == LOOSE_HOLDER else (upper, lower))
    ]
    return union(holders) - thumb_servo_way()


def build_loose_holder():
    """Lower holder that is screwed on after the thumb flexion servo is in."""
    _, lower = build_holder_pair(PATHS[LOOSE_HOLDER])
    lower = lower.trim_by_plane((0, -1, 0), -LOOSE_HOLDER_FACE_Y)
    return lower - build_drills() - loose_holder_screw(dim.SCREW_HOLE_LOOSE_DIAMETER)


def loose_holder_screw(diameter):
    """Hole for the M2x8 screw of the loose holder, with room for its head."""
    x, z = LOOSE_HOLDER_SCREW
    hole = rod((x, LOOSE_HOLDER_HEAD_Y, z), (x, LOOSE_HOLDER_HEAD_Y + 9, z), diameter)
    head = Manifold.cylinder(20, dim.SCREW_HEAD_LOOSE_DIAMETER / 2, quality=48)
    return hole + head.rotate((90, 0, 0)).translate((x, LOOSE_HOLDER_HEAD_Y, z))


def build_holders():
    """All holders, before drilling."""
    _, loose = build_holder_pair(PATHS[LOOSE_HOLDER])
    return build_fixed_holders() + loose


def build_drills():
    """Tubes and tendon holes that are cut out of the holders."""
    drills = []
    for path in PATHS.values():
        drills.append(polyline(path.tube[1:-1], dim.GUIDE_DIAMETER))
        for end, inner, beyond in (
            (path.tube[0], path.tube[1], path.seat),
            (path.tube[-1], path.tube[-2], path.tendon_end),
        ):
            seat = towards(end, inner, dim.TUBE_DIAMETER / 2)
            drills.append(rod(seat, inner, dim.TUBE_DIAMETER))
            # Flat bottom, so that the cut end of the tube rests on it.
            bottom = [disc(point, dim.TUBE_DIAMETER) for point in (end, seat)]
            drills.append(Manifold.batch_hull(bottom))
            drills.append(rod(end, towards(end, beyond, 5), STOP_HOLE_DIAMETER))
    return union(drills)


def groove(start, end, diameter):
    """Room for a rod, open towards the skeleton."""
    body = rod(start, end, diameter)
    return Manifold.batch_hull([body, body.translate((0, GROOVE_DEPTH, 0))])


def build_grooves():
    """Room for the tendons, their tubes and the holders in the back covers."""
    holders = build_holders()
    grooves = [holders.translate((0, y, 0)) for y in (-GROOVE_CLEARANCE, 0, 2, 4)]
    for path in PATHS.values():
        grooves.append(groove(path.seat, path.tube[0], STOP_HOLE_DIAMETER))
        diameter = TUBE_OUTER_DIAMETER + 2 * GROOVE_CLEARANCE
        grooves += [groove(a, b, diameter) for a, b in zip(path.tube, path.tube[1:])]
    return union(grooves)
