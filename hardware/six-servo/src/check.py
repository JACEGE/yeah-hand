"""Check the built parts for fit.

Usage: python check.py SOURCE_DIR STL_DIR

Prints the clearances and exits with an error if a part collides, is not one
closed solid, has less clearance than MIN_GAP, or if the right hand is
not the mirror image of the left hand. The clearances are measured on the left.
"""
import math
import sys
from pathlib import Path

from manifold3d import Manifold

import dimensions as dim
from geometry import between, down, load, mirror_side, rod, union

MIN_GAP = 0.5  # mm
SEARCH_LENGTH = 20.0  # mm, gaps above this are reported as this value
MAX_BAY_DIFFERENCE = 1.0  # mm3
MAX_MIRROR_DIFFERENCE = 1.0  # mm3
# The original assembly model has a few small overlaps, for example between the
# spools and the back plate. The new parts must not add to them.
MAX_ADDED_OVERLAP = 0.1  # mm3
SERVO_BODY_Y = (-6.0, 7.0)

failures = []


def report(name, value, unit, passed):
    print(f"{'ok  ' if passed else 'FAIL'} {name}: {value:.2f} {unit}")
    if not passed:
        failures.append(name)


def volume_difference(a, b):
    return abs((a - b).volume()) + abs((b - a).volume())


def check_servo_fits_both_ways(original):
    """Check that a servo can be mounted in a mirrored bay.

    A servo cannot be mirrored, only turned around. The original already has
    turned servos: the screw holes of its upper index/middle bay must be the
    mirror image of those in the shared bay.
    """
    hole = Manifold.cylinder(1.0, dim.SCREW_HOLE_RADIUS - 0.1).rotate((90, 0, 0))
    blocked = 0.0
    for x in dim.SCREW_COLUMNS_X:
        for offset in (-dim.SCREW_ROW_OFFSET, dim.SCREW_ROW_OFFSET):
            shared = hole.translate((x, dim.BACK_PLATE_Y, dim.SHARED_BAY_Z + offset))
            turned_x = dim.TURNED_SCREW_SHIFT_X - x
            turned = hole.translate(
                (turned_x, dim.BACK_PLATE_Y, dim.UPPER_BAY_Z + offset)
            )
            blocked += ((shared + turned) ^ original).volume()
    report("screw holes of a turned servo, blocked", blocked, "mm3", blocked == 0)


def check_gap(name, a, b):
    overlap = (a ^ b).volume()
    if overlap > 0:
        report(f"{name}, overlap", overlap, "mm3", False)
        return
    gap = a.min_gap(b, SEARCH_LENGTH)
    report(f"{name}, gap", gap, "mm", gap >= MIN_GAP)


def check_no_added_overlap(name, new_pair, original_pair):
    added = (new_pair[0] ^ new_pair[1]).volume()
    added -= (original_pair[0] ^ original_pair[1]).volume()
    report(f"{name}, added overlap", added, "mm3", added <= MAX_ADDED_OVERLAP)


def servo_bodies():
    """Plain boxes for the servo bodies in the four bays at the wrist."""
    step = dim.ADDED_LENGTH
    y_min, y_max = SERVO_BODY_Y
    box = Manifold.cube((dim.SERVO_LENGTH, y_max - y_min, dim.SERVO_WIDTH))
    centres = {
        "little servo": dim.SHARED_BAY_Z,
        "ring servo": dim.SHARED_BAY_Z - dim.NEW_BAY_DISTANCE,
        "upper index/middle servo": dim.UPPER_BAY_Z - step,
        "lower index/middle servo": dim.LOWER_BAY_Z - step,
    }
    x_min = dim.POCKET_X - dim.SERVO_LENGTH / 2
    return {
        name: box.translate((x_min, y_min, z - dim.SERVO_WIDTH / 2))
        for name, z in centres.items()
    }


def spool_assemblies(source):
    """Two-part spools at their new positions; the ring spool is a copy."""
    step = dim.ADDED_LENGTH
    # The same mesh also holds the spool of the thumb servo, on the front.
    large = load(source / "flexion_spools.stl").trim_by_plane((0, -1, 0), 0)
    little = load(source / "spool_ring.stl") + between(large, -186.0, -159.0)
    little = little.trim_by_plane((-1, 0, 0), 0)
    index_middle = (
        load(source / "spool_upper.stl")
        + load(source / "spool_lower.stl")
        + large.trim_by_plane((1, 0, 0), 0)
    )
    return {
        "little spool": little,
        "ring spool": down(little, dim.NEW_BAY_DISTANCE),
        "index/middle spools": down(index_middle, step),
    }


def flexion_tendon(start, spool_z):
    """Straight tendon from the end of its tube to its spool.

    It touches the flexion groove on the side of the index finger.
    """
    x, y, z = start
    dx, dz = x - dim.SPOOL_X, z - spool_z
    radius = dim.FLEXION_GROOVE_RADIUS + dim.TENDON_DIAMETER / 2
    angle = math.atan2(dz, dx) - math.acos(radius / math.hypot(dx, dz))
    end = (dim.SPOOL_X + radius * math.cos(angle), y, spool_z + radius * math.sin(angle))
    return rod(start, end, dim.TENDON_DIAMETER)


def screw_heads():
    """Heads of the servo screws next to the little and ring spools."""
    y_min, y_max = dim.SCREW_HEAD_Y
    head = Manifold.cylinder(y_max - y_min, dim.SCREW_HEAD_DIAMETER / 2)
    head = head.rotate((90, 0, 0)).translate((dim.SCREW_COLUMNS_X[0], y_max, 0))
    return union(
        [
            head.translate((0, 0, bay + offset))
            for bay in (dim.SHARED_BAY_Z, dim.SHARED_BAY_Z - dim.NEW_BAY_DISTANCE)
            for offset in (-dim.SCREW_ROW_OFFSET, dim.SCREW_ROW_OFFSET)
        ]
    )


def check_tendons(skeleton, spools):
    """Check that the little and ring finger run fully apart."""
    ring_z = dim.SHARED_BAY_Z - dim.NEW_BAY_DISTANCE
    little = flexion_tendon(dim.LITTLE_TENDON_START, dim.SHARED_BAY_Z)
    ring = flexion_tendon(dim.RING_HOLDER_BOTTOM, ring_z)
    ring_tube = rod(dim.RING_GUIDE_BOTTOM, dim.RING_HOLDER_TOP, dim.TUBE_DIAMETER)
    check_gap("ring tendon to little spool", ring, spools["little spool"])
    check_gap("ring tube to little spool", ring_tube, spools["little spool"])
    check_gap("ring tube to little tendon", ring_tube, little)
    check_gap("ring tendon to little tendon", ring, little)
    check_gap("ring tendon to index/middle spools", ring, spools["index/middle spools"])
    for name, tendon in (("little", little), ("ring", ring)):
        check_gap(f"{name} tendon to screw heads", tendon, screw_heads())
        check_gap(f"{name} tendon to skeleton", tendon, skeleton)


def main(source, stl_dir):
    source, stl_dir = Path(source), Path(stl_dir)
    parts = {}
    for path in sorted((stl_dir / "left").glob("*.stl")):
        name = path.stem.removesuffix("-left")
        solid = parts[name] = load(path)
        pieces = len(solid.decompose())
        report(f"{name}, separate pieces", pieces, "", pieces == 1)
        mirrored = mirror_side(load(stl_dir / "right" / f"{name}-right.stl"))
        difference = volume_difference(solid, mirrored)
        report(
            f"{name}, left against right, difference",
            difference,
            "mm3",
            difference < MAX_MIRROR_DIFFERENCE,
        )
    check_servo_fits_both_ways(load(source / "skeleton.stl"))

    skeleton = parts["skeleton-6-servo"]
    cover_back = parts["lower-cover-back-6-servo"]
    original = load(source / "skeleton.stl")
    bay = between(original, dim.SKELETON_CUT_Z + 0.1, dim.SHARED_BAY_TOP_Z - 0.1)
    bottom = bay.bounding_box()[2] - dim.NEW_BAY_DISTANCE
    top = bay.bounding_box()[5] - dim.NEW_BAY_DISTANCE
    # The tube holders and spool recesses are on the outside of the back plate, so
    # compare only the inside.
    inside = ((0, 1, 0), dim.SPOOL_RECESS_Y[1])
    copy = between(skeleton, bottom, top).trim_by_plane(*inside)
    bay = down(bay, dim.NEW_BAY_DISTANCE).trim_by_plane(*inside)
    difference = volume_difference(copy, bay)
    report(
        "new bay against shared bay, difference",
        difference,
        "mm3",
        difference < MAX_BAY_DIFFERENCE,
    )

    for name, servo in servo_bodies().items():
        overlap = (servo ^ skeleton).volume()
        report(f"{name} in skeleton, overlap", overlap, "mm3", overlap == 0)

    spools = spool_assemblies(source)
    names = list(spools)
    for i, first in enumerate(names):
        for second in names[i + 1 :]:
            check_gap(f"{first} to {second}", spools[first], spools[second])
        check_gap(f"{first} to back cover", spools[first], cover_back)

    little = spools["little spool"]
    check_no_added_overlap(
        "little spool in skeleton", (little, skeleton), (little, original)
    )
    check_tendons(skeleton, spools)
    for side in ("back", "front"):
        check_no_added_overlap(
            f"{side} cover in skeleton",
            (parts[f"lower-cover-{side}-6-servo"], skeleton),
            (load(source / f"cover_{side}.stl"), original),
        )
    if failures:
        sys.exit(f"{len(failures)} check(s) failed")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
