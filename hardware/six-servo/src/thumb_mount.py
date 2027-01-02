"""Make room for M3 screws with a cylinder head at the mount of the thumb.

Usage: python thumb_mount.py SOURCE_DIR STL_DIR

The original connector and thumb base are made for countersunk screws. SOURCE_DIR is the
output of export_source.py. The parts are written to STL_DIR/left and STL_DIR/right.
"""

import math
import sys
from pathlib import Path

from manifold3d import Manifold

from geometry import load, mirror_side, save, union

HEAD_RADIUS = 2.95  # M3 cylinder heads are 5.5 mm wide and 3 mm high

# Four screws M3x6 hold the connector on the flange of the servo, from below.
FLANGE_AXIS = (18.2, 2.2)
FLANGE_FACE_Z = -114.14
FLANGE_SCREW_RADIUS = 7.0
FLANGE_PLATE = 2.0  # thickness left between the head and the flange
FLANGE_HEAD_ROOM = 3.25
SLOT_WIDTH = 4.0
SCREW_ANGLES = (45, 135, 225, 315)

# One screw M3x8 goes through the base into the connector, along y.
CROSS_AXIS = (15.1, -124.0)  # x, z
CROSS_SEAT_Y = -4.2
CROSS_THREAD_RADIUS = 1.3
CROSS_THREAD_Y = (-1.2, 4.2)

MAX_OVERLAP = 0.1  # mm3


def flange_head_room(open_at):
    """Pockets for the four heads. At the angles in open_at they are open to the
    outside, because only a thin rim would be left there.
    """
    pocket = Manifold.cylinder(FLANGE_HEAD_ROOM, HEAD_RADIUS, quality=48)
    slot = Manifold.cube((4, SLOT_WIDTH, FLANGE_HEAD_ROOM))
    slot = slot.translate((0, -SLOT_WIDTH / 2, 0))
    bottom = FLANGE_FACE_Z - FLANGE_PLATE - FLANGE_HEAD_ROOM
    return union(
        [
            (pocket + slot if angle in open_at else pocket)
            .translate((FLANGE_SCREW_RADIUS, 0, bottom))
            .rotate((0, 0, angle))
            .translate((*FLANGE_AXIS, 0))
            for angle in SCREW_ANGLES
        ]
    )


def along_y(radius, start, end):
    body = Manifold.cylinder(end - start, radius, quality=48).rotate((-90, 0, 0))
    return body.translate((CROSS_AXIS[0], start, CROSS_AXIS[1]))


def build_connector(source):
    thread = along_y(CROSS_THREAD_RADIUS, *CROSS_THREAD_Y)
    return (
        load(source / "thumb_connector.stl") - flange_head_room(SCREW_ANGLES) - thread
    )


def build_base(source):
    head = along_y(HEAD_RADIUS, CROSS_SEAT_Y - 10, CROSS_SEAT_Y)
    return load(source / "thumb_base.stl") - flange_head_room((135, 225)) - head


def cylinder_screws():
    """Bodies of the five screws, to check the room for them."""
    top = FLANGE_FACE_Z - FLANGE_PLATE
    heads = [
        Manifold.cylinder(3.0, 2.75, quality=48).translate(
            (
                FLANGE_AXIS[0] + FLANGE_SCREW_RADIUS * math.cos(math.radians(angle)),
                FLANGE_AXIS[1] + FLANGE_SCREW_RADIUS * math.sin(math.radians(angle)),
                top - 3.0,
            )
        )
        for angle in SCREW_ANGLES
    ]
    return union([*heads, along_y(2.75, CROSS_SEAT_Y - 3, CROSS_SEAT_Y)])


def main(source, stl_dir):
    source, stl_dir = Path(source), Path(stl_dir)
    parts = {
        "thumb-connector-cylinder-head": build_connector(source),
        "thumb-base-cylinder-head": build_base(source),
    }
    screws = cylinder_screws()
    for name, solid in parts.items():
        overlap = (solid ^ screws).volume()
        if overlap > MAX_OVERLAP:
            sys.exit(f"{name}: a screw head overlaps by {overlap:.2f} mm3")
        if len(solid.decompose()) != 1:
            sys.exit(f"{name}: falls apart")
        save(solid, stl_dir / "left" / f"{name}-left.stl")
        save(mirror_side(solid), stl_dir / "right" / f"{name}-right.stl")
        print(f"ok   {name}: heads fit, one solid")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
