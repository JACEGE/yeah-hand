"""Build the skeleton and the lower covers for six servos, for both hands.

Usage: python build.py SOURCE_DIR OUT_DIR

SOURCE_DIR holds the STL files written by export_source.py. The original model is a
left hand. The right hand is its mirror image.
"""
import sys
from pathlib import Path

from manifold3d import Manifold

import dimensions as dim
from geometry import (
    above,
    below,
    between,
    contains,
    down,
    extrude_section,
    load,
    load_shells,
    mirror_side,
    rod,
    save,
    union,
)


def ring_holder_block(top, bottom):
    """Solid block around a piece of the ring tube, standing on the back plate."""
    y_min, y_max = dim.HOLDER_Y
    slab = Manifold.cube((dim.HOLDER_WIDTH, y_max - y_min, dim.OVERLAP))
    return Manifold.batch_hull(
        [
            slab.translate((x - dim.HOLDER_WIDTH / 2, y_min, z))
            for x, _, z in (top, bottom)
        ]
    )


def build_tube_holders(source):
    """Holders for the flexion tubes, with their passages cut out.

    In the original file the modifier that joins them to the skeleton has lost
    its target, so they are added here.
    """
    old_ring_points = (dim.OLD_RING_TUBE_POINT, dim.OLD_RING_PASSAGE_POINT)
    drills = [
        shell
        for name, old_ring_point in zip(("tubes", "tube_passages"), old_ring_points)
        for shell in load_shells(source / f"{name}.stl")
        if not contains(shell, old_ring_point)
    ]
    ring_drills = [
        rod(dim.RING_GUIDE_TOP, dim.RING_HOLDER_TOP, dim.GUIDE_DIAMETER),
        rod(dim.RING_HOLDER_TOP, dim.RING_HOLDER_STOP, dim.TUBE_DIAMETER),
        rod(dim.RING_HOLDER_STOP, dim.RING_HOLDER_BOTTOM, dim.TENDON_HOLE_DIAMETER),
    ]
    original = load(source / "tube_holders.stl")
    fixed = union(
        [
            above(original, dim.MOVED_TUBE_HOLDER_TOP_Z),
            ring_holder_block(dim.RING_GUIDE_TOP, dim.RING_GUIDE_BOTTOM),
            ring_holder_block(dim.RING_HOLDER_TOP, dim.RING_HOLDER_BOTTOM),
        ]
    )
    moved = below(original, dim.MOVED_TUBE_HOLDER_TOP_Z) - union(drills)
    moved = moved.translate((dim.MOVED_TUBE_HOLDER_X, 0, 0))
    return fixed - union(drills + ring_drills) + down(moved, dim.ADDED_LENGTH)


def build_spool_recesses():
    """Round pockets that keep the spools clear of the back plate."""
    y_min, y_max = dim.SPOOL_RECESS_Y
    pocket = Manifold.cylinder(
        y_max - y_min, dim.SPOOL_RECESS_RADIUS, quality=96
    )
    pocket = pocket.rotate((90, 0, 0)).translate((0, y_max, 0))
    centres = (
        (dim.SHARED_FLANGE_X, dim.SHARED_BAY_Z),
        (dim.SHARED_FLANGE_X, dim.SHARED_BAY_Z - dim.NEW_BAY_DISTANCE),
        (dim.TURNED_FLANGE_X, dim.UPPER_BAY_Z - dim.ADDED_LENGTH),
        (dim.TURNED_FLANGE_X, dim.LOWER_BAY_Z - dim.ADDED_LENGTH),
    )
    return union([pocket.translate((x, 0, z)) for x, z in centres])


def build_skeleton(source):
    """Insert a copy of the shared bay below it."""
    original = load(source / "skeleton.stl")
    cut = dim.SKELETON_CUT_Z
    bay = between(original, cut - dim.OVERLAP, dim.SHARED_BAY_TOP_Z)
    # Fill the spaces above and below the copied bay.
    bridges = [
        extrude_section(original, cut + dim.OVERLAP, bottom, top)
        for bottom, top in (
            (
                dim.SHARED_BAY_TOP_Z - dim.NEW_BAY_DISTANCE - dim.OVERLAP,
                cut + dim.OVERLAP,
            ),
            (
                cut - dim.ADDED_LENGTH - dim.OVERLAP,
                cut - dim.NEW_BAY_DISTANCE + dim.OVERLAP,
            ),
        )
    ]
    solid = union(
        [
            above(original, cut),
            *bridges,
            down(bay, dim.NEW_BAY_DISTANCE),
            down(below(original, cut), dim.ADDED_LENGTH),
            build_tube_holders(source),
        ]
    )
    return solid - build_spool_recesses()


def stretch_cover(shell):
    """Lengthen a cover shell by the same amount as the skeleton."""
    cut = dim.COVER_CUT_Z
    middle = extrude_section(
        shell, cut, cut - dim.ADDED_LENGTH - dim.OVERLAP, cut + dim.OVERLAP
    )
    return union([above(shell, cut), middle, down(below(shell, cut), dim.ADDED_LENGTH)])


def build_cover_back(source):
    return stretch_cover(load(source / "cover_back.stl")).simplify(dim.COVER_TOLERANCE)


def build_cover_front(source):
    shell = stretch_cover(load(source / "cover_front.stl"))
    holders = load(source / "board_holder.stl") + load(source / "cable_holder.stl")
    cover = shell + down(holders, dim.ADDED_LENGTH)
    return cover.simplify(dim.COVER_TOLERANCE)


def main(source, out_dir):
    source, out_dir = Path(source), Path(out_dir)
    for side in ("left", "right"):
        (out_dir / side).mkdir(parents=True, exist_ok=True)
    skeleton = build_skeleton(source)
    parts = {
        "skeleton-6-servo": skeleton,
        "test-piece-servo-bays": between(
            skeleton, dim.TEST_BOTTOM_Z, dim.TEST_TOP_Z
        ),
        "lower-cover-back-6-servo": build_cover_back(source),
        "lower-cover-front-6-servo": build_cover_front(source),
    }
    for name, solid in parts.items():
        save(solid, out_dir / "left" / f"{name}-left.stl")
        save(mirror_side(solid), out_dir / "right" / f"{name}-right.stl")
        size = [b - a for a, b in zip(solid.bounding_box()[:3], solid.bounding_box()[3:])]
        print(f"{name}: {size[0]:.1f} x {size[1]:.1f} x {size[2]:.1f} mm")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
