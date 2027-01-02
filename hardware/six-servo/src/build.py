"""Build the skeleton and the covers for six servos, for both hands.

Usage: python build.py SOURCE_DIR OUT_DIR

SOURCE_DIR holds the STL files written by export_source.py. The original model is a
left hand. The right hand is its mirror image.
"""

import sys
from pathlib import Path

import numpy as np
from manifold3d import Manifold

import dimensions as dim
import extension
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


def middle_holder_block(top, bottom):
    """Rounded block around a piece of the middle finger tube.

    The rounded back keeps it clear of the back cover.
    """
    body = rod(top, bottom, dim.MIDDLE_HOLDER_DIAMETER)
    body = between(body, bottom[2], top[2])
    return Manifold.batch_hull([body, body.translate((0, dim.MIDDLE_HOLDER_FOOT, 0))])


def tube_drills(guide, holder_top, holder_stop, holder_bottom):
    """The tube slides through the guide and ends at the stop in the holder."""
    return [
        rod(guide, holder_top, dim.GUIDE_DIAMETER),
        rod(holder_top, holder_stop, dim.TUBE_DIAMETER),
        rod(holder_stop, holder_bottom, dim.TENDON_HOLE_DIAMETER),
    ]


def build_tube_holders(source):
    """Holders for the tubes, with their passages cut out.

    In the original file the modifier that joins the flexion tube holders to the
    skeleton has lost its target, so they are added here.
    """
    old_ring_points = (dim.OLD_RING_TUBE_POINT, dim.OLD_RING_PASSAGE_POINT)
    drills = [
        above(shell, dim.OLD_MIDDLE_HOLDER_TOP_Z)
        for name, old_ring_point in zip(("tubes", "tube_passages"), old_ring_points)
        for shell in load_shells(source / f"{name}.stl")
        if not contains(shell, old_ring_point)
    ]
    drills += tube_drills(
        dim.RING_GUIDE_TOP,
        dim.RING_HOLDER_TOP,
        dim.RING_HOLDER_STOP,
        dim.RING_HOLDER_BOTTOM,
    )
    drills += tube_drills(
        dim.MIDDLE_GUIDE_TOP,
        dim.MIDDLE_HOLDER_TOP,
        dim.MIDDLE_HOLDER_STOP,
        dim.MIDDLE_HOLDER_BOTTOM,
    )
    drills.append(extension.build_drills())
    original = load(source / "tube_holders.stl")
    blocks = [
        above(original, dim.OLD_MIDDLE_HOLDER_TOP_Z),
        ring_holder_block(dim.RING_GUIDE_TOP, dim.RING_GUIDE_BOTTOM),
        ring_holder_block(dim.RING_HOLDER_TOP, dim.RING_HOLDER_BOTTOM),
        middle_holder_block(dim.MIDDLE_GUIDE_TOP, dim.MIDDLE_GUIDE_BOTTOM),
        middle_holder_block(dim.MIDDLE_HOLDER_TOP, dim.MIDDLE_HOLDER_BOTTOM),
        extension.build_fixed_holders(),
    ]
    return union(blocks) - union(drills)


def build_spool_recesses():
    """Round pockets that keep the spools clear of the back plate."""
    y_min, y_max = dim.SPOOL_RECESS_Y
    pocket = Manifold.cylinder(y_max - y_min, dim.SPOOL_RECESS_RADIUS, quality=96)
    pocket = pocket.rotate((90, 0, 0)).translate((0, y_max, 0))
    centres = (
        (dim.SHARED_FLANGE_X, dim.SHARED_BAY_Z),
        (dim.SHARED_FLANGE_X, dim.SHARED_BAY_Z - dim.NEW_BAY_DISTANCE),
        (dim.TURNED_FLANGE_X, dim.UPPER_BAY_Z - dim.ADDED_LENGTH),
        (dim.TURNED_FLANGE_X, dim.LOWER_BAY_Z - dim.ADDED_LENGTH),
    )
    return union([pocket.translate((x, 0, z)) for x, z in centres])


def build_screw_pockets():
    """Sink the heads of the servo screws, except at the thumb rotation servo."""
    lower = dim.ADDED_LENGTH
    turned = tuple(dim.TURNED_SCREW_SHIFT_X - x for x in dim.SCREW_COLUMNS_X)
    bays = (
        (dim.SHARED_BAY_Z, dim.SCREW_COLUMNS_X, dim.BACK_WALL),
        (dim.SHARED_BAY_Z - dim.NEW_BAY_DISTANCE, dim.SCREW_COLUMNS_X, dim.BACK_WALL),
        (dim.UPPER_BAY_Z - lower, turned, dim.BACK_WALL),
        (dim.LOWER_BAY_Z - lower, turned, dim.BACK_WALL),
        (dim.THUMB_BAY_Z, dim.THUMB_SCREW_COLUMNS_X, dim.THUMB_WALL),
    )
    depth = 2 * dim.SCREW_POCKET_DEPTH
    pocket = Manifold.cylinder(depth, dim.SCREW_POCKET_RADIUS, quality=48, center=True)
    pocket = pocket.rotate((90, 0, 0))
    # Half of the pocket is outside of the wall. It must not cut the parts next to it.
    pocket = pocket.trim_by_plane((0, 1, 0), -0.1)
    return union(
        [
            (pocket if side < 0 else pocket.rotate((180, 0, 0))).translate(
                (x, wall, z + offset)
            )
            for z, columns, (wall, side) in bays
            for x in columns
            for offset in (-dim.SCREW_ROW_OFFSET, dim.SCREW_ROW_OFFSET)
        ]
    )


def build_flexion_passages():
    """Passages from the back of the skeleton to the front of each finger.

    The tube ends inside, only the tendon goes on to the front. The original file does
    not have these passages.
    """
    cuts = []
    for name, (x, z) in dim.SEAT_SCREWS.items():
        back = np.array((x, dim.FLEXION_BACK_Y, z - dim.FLEXION_BACK_DROP))
        front = np.array((x, dim.FLEXION_FRONT_Y[name], z - dim.FLEXION_FRONT_DROP))
        along = (front - back) / np.linalg.norm(front - back)
        outside = back - 10 * along
        end = back + (dim.FLEXION_SEAT_DEPTH - dim.FLEXION_TUBE_DIAMETER / 2) * along
        plate = [(x, dim.FLEXION_PLATE_Y, z + height) for height in dim.FLEXION_PLATE_Z]
        cuts += [
            rod(outside, front + 8 * along, dim.FLEXION_TENDON_DIAMETER),
            rod(outside, end, dim.FLEXION_TUBE_DIAMETER),
            rod(*plate, dim.FLEXION_TENDON_DIAMETER),
        ]
    return union(cuts)


def build_seat_screw_holes():
    """Widen the holes for the M3 finger screws, which were 2.9 mm in the original."""
    y_min, y_max = dim.SEAT_SCREW_Y
    return union(
        [
            rod((x, y_min, z), (x, y_max, z), dim.SEAT_SCREW_HOLE_DIAMETER)
            for x, z in dim.SEAT_SCREWS.values()
        ]
    )


def build_palm_pilots():
    """Pilot holes for the screws of the rigid palm, the original has only marks."""
    inwards = {"x": np.array((-1, 0, 0)), "y": np.array((0, -1, 0))}
    return union(
        [
            rod(start, start + dim.PALM_PILOT_DEPTH * inwards[axis], dim.PALM_PILOT_DIAMETER)
            for start, axis in dim.PALM_SCREWS
        ]
    )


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
    # Only the thread of the loose holder lies inside of the skeleton.
    thread = extension.loose_holder_screw(dim.SCREW_HOLE_THREAD_DIAMETER)
    thread = thread.trim_by_plane((0, 1, 0), extension.LOOSE_HOLDER_FACE_Y - 0.1)
    cuts = [
        build_spool_recesses(),
        build_screw_pockets(),
        build_flexion_passages(),
        build_seat_screw_holes(),
        build_palm_pilots(),
        thread,
    ]
    return solid - union(cuts)


def stretch_cover(shell):
    """Lengthen a cover shell by the same amount as the skeleton."""
    cut = dim.COVER_CUT_Z
    middle = extrude_section(
        shell, cut, cut - dim.ADDED_LENGTH - dim.OVERLAP, cut + dim.OVERLAP
    )
    return union([above(shell, cut), middle, down(below(shell, cut), dim.ADDED_LENGTH)])


def build_cover_back(source):
    cover = stretch_cover(load(source / "cover_back.stl"))
    return (cover - extension.build_grooves()).simplify(dim.COVER_TOLERANCE)


def build_upper_cover_back(source):
    """Original cover with grooves for all tubes and for the extension tendons.

    In the original the flexion tubes already cut into it.
    """
    cover = load(source / "cover_upper_back.stl")
    flexion_tubes = load(source / "tubes.stl")
    room = [flexion_tubes.translate((0, y, 0)) for y in dim.FLEXION_GROOVE_SHIFTS]
    return cover - union([extension.build_grooves(), *room])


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
        "tube-holder-little": extension.build_loose_holder(),
        "test-piece-servo-bays": between(skeleton, dim.TEST_BOTTOM_Z, dim.TEST_TOP_Z),
        "lower-cover-back-6-servo": build_cover_back(source),
        "lower-cover-front-6-servo": build_cover_front(source),
        "upper-cover-back-6-servo": build_upper_cover_back(source),
    }
    for name, solid in parts.items():
        save(solid, out_dir / "left" / f"{name}-left.stl")
        save(mirror_side(solid), out_dir / "right" / f"{name}-right.stl")
        size = [
            b - a for a, b in zip(solid.bounding_box()[:3], solid.bounding_box()[3:])
        ]
        print(f"{name}: {size[0]:.1f} x {size[1]:.1f} x {size[2]:.1f} mm")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
