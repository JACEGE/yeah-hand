"""Build the skeleton and the lower covers for six servos.

Usage: python build.py SOURCE_DIR OUT_DIR

SOURCE_DIR holds the STL files written by export_source.py.
"""
import sys
from pathlib import Path

import dimensions as dim
from geometry import (
    above,
    below,
    between,
    down,
    extrude_section,
    load,
    save,
    union,
)


def build_tube_holders(source):
    """Tube holders with their tendon passages cut out.

    In the original file the modifier that joins them to the skeleton has lost
    its target, so they are added here.
    """
    holders = load(source / "tube_holders.stl")
    drill = load(source / "tubes.stl") + load(source / "tube_passages.stl")
    drilled = holders - drill
    fixed = above(drilled, dim.MOVED_TUBE_HOLDER_TOP_Z)
    moved = below(drilled, dim.MOVED_TUBE_HOLDER_TOP_Z)
    moved = moved.translate((dim.MOVED_TUBE_HOLDER_X, 0, 0))
    return fixed + down(moved, dim.ADDED_LENGTH)


def build_skeleton(source):
    """Insert a copy of the ring bay below the ring bay."""
    original = load(source / "skeleton.stl")
    cut = dim.SKELETON_CUT_Z
    bay = between(original, cut - dim.OVERLAP, dim.RING_BAY_TOP_Z)
    # Fills the space between the copied bay and the ring bay.
    bridge = extrude_section(
        original,
        cut + dim.OVERLAP,
        dim.RING_BAY_TOP_Z - dim.ADDED_LENGTH - dim.OVERLAP,
        cut + dim.OVERLAP,
    )
    return union(
        [
            above(original, cut),
            bridge,
            down(bay, dim.ADDED_LENGTH),
            down(below(original, cut), dim.ADDED_LENGTH),
            build_tube_holders(source),
        ]
    )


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
    out_dir.mkdir(parents=True, exist_ok=True)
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
        save(solid, out_dir / f"{name}.stl")
        size = [b - a for a, b in zip(solid.bounding_box()[:3], solid.bounding_box()[3:])]
        print(f"{name}: {size[0]:.1f} x {size[1]:.1f} x {size[2]:.1f} mm")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
