"""Check the built parts for fit.

Usage: python check.py SOURCE_DIR STL_DIR

Prints the clearances and exits with an error if a part collides, is not one
closed solid, or has less clearance than MIN_GAP.
"""
import sys
from pathlib import Path

from manifold3d import Manifold

import dimensions as dim
from geometry import between, down, load

MIN_GAP = 0.5  # mm
SEARCH_LENGTH = 20.0  # mm, gaps above this are reported as this value
MAX_BAY_DIFFERENCE = 1.0  # mm3
# The original assembly model has a few small overlaps, for example between the
# spools and the back plate. The new parts must not add to them.
MAX_ADDED_OVERLAP = 0.1  # mm3
SERVO_BODY_Y = (-6.0, 7.0)

failures = []


def report(name, value, unit, passed):
    print(f"{'ok  ' if passed else 'FAIL'} {name}: {value:.2f} {unit}")
    if not passed:
        failures.append(name)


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
        "ring servo": dim.RING_BAY_Z,
        "little servo": dim.RING_BAY_Z - step,
        "upper index/middle servo": dim.UPPER_BAY_Z - step,
        "lower index/middle servo": dim.LOWER_BAY_Z - step,
    }
    x_min = dim.POCKET_X - dim.SERVO_LENGTH / 2
    return {
        name: box.translate((x_min, y_min, z - dim.SERVO_WIDTH / 2))
        for name, z in centres.items()
    }


def spool_assemblies(source):
    """Two-part spools at their new positions; the little finger is a copy."""
    step = dim.ADDED_LENGTH
    # The same mesh also holds the spool of the thumb servo, on the front.
    large = load(source / "flexion_spools.stl").trim_by_plane((0, -1, 0), 0)
    ring = load(source / "spool_ring.stl") + between(large, -186.0, -159.0)
    ring = ring.trim_by_plane((-1, 0, 0), 0)
    index_middle = (
        load(source / "spool_upper.stl")
        + load(source / "spool_lower.stl")
        + large.trim_by_plane((1, 0, 0), 0)
    )
    return {
        "ring spool": ring,
        "little spool": down(ring, step),
        "index/middle spools": down(index_middle, step),
    }


def main(source, stl_dir):
    source, stl_dir = Path(source), Path(stl_dir)
    parts = {path.stem: load(path) for path in sorted(stl_dir.glob("*.stl"))}
    for name, solid in parts.items():
        pieces = len(solid.decompose())
        report(f"{name}, separate pieces", pieces, "", pieces == 1)

    skeleton = parts["skeleton-6-servo"]
    cover_back = parts["lower-cover-back-6-servo"]
    original = load(source / "skeleton.stl")
    bay = between(original, dim.SKELETON_CUT_Z + 0.1, dim.RING_BAY_TOP_Z - 0.1)
    bottom = bay.bounding_box()[2] - dim.ADDED_LENGTH
    top = bay.bounding_box()[5] - dim.ADDED_LENGTH
    # Tube holders stand behind the back plate, so compare the skeleton only.
    copy = between(skeleton, bottom, top).trim_by_plane((0, 1, 0), -15.0)
    bay = down(bay, dim.ADDED_LENGTH).trim_by_plane((0, 1, 0), -15.0)
    difference = ((copy - bay) + (bay - copy)).volume()
    report(
        "new bay against ring bay, difference",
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

    ring = spools["ring spool"]
    check_no_added_overlap("ring spool in skeleton", (ring, skeleton), (ring, original))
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
