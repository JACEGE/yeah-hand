"""Check the wrist bays against the official 3D model of the servo.

Usage: python check_servo.py SERVO.step SOURCE_DIR STL_DIR

Waveshare publishes the same model and drawing for the ST3215 and the ST3215-HS:
https://files.waveshare.com/upload/5/59/ST3215-3D.zip

The script places the servo in all four bays of both hands and checks the body,
the screws, the flange, the way in, and the spools of the little and ring finger.
It also checks the way in for the two servos of the thumb.
It exits with an error if something does not fit.
"""
import math
import sys
import tempfile
from pathlib import Path

import trimesh
from manifold3d import Manifold, Mesh
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.STEPControl import STEPControl_Reader
from OCP.StlAPI import StlAPI_Writer
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer

import dimensions as dim
from check import spool_assemblies
from geometry import load, mirror_side, rod, union

# Solids of the servo model, in file order. The second flange, on the side of
# the connectors, is not mounted.
BODY_SOLIDS = range(6)
FLANGE_SOLID = 6

# Servo coordinates: y along the axis of the flange, x along the body.
FLANGE_AXIS_X = -25.5
SCREWS_X = (-17.2, 3.5)
FLANGE_FACE_Y = 9.6

# Offset of the servo from the back plate, where its screw bosses touch it.
SEAT_Y = -5.4

# Thumb servos in the left hand: rotation, position, and the way in as a list of
# positions. The flexion servo goes in from the back. The rotation servo goes in from
# the front without its flange, and is lifted over the rim of its floor.
THUMB_SERVOS = {
    "thumb flexion": ((0, -90, 0), (-11.15, 9.05, -123.75), [(0, 0, 0), (0, -60, 0)]),
    "thumb rotation": (
        (-90, 0, 180), (-6.8, 2.1, -104.3),
        [(0, 0, 0), (0, 0, 1.7), (0, 60, 1.7)],
    ),
}  # fmt: skip

SCREW_DIAMETER = 2.0
SCREWDRIVER_DIAMETER = 4.0
MAX_OVERLAP = 0.05  # mm3, noise of the meshes
MIN_FLANGE_GAP = 0.3
MIN_SERVO_GAP = 0.3
MIN_COVER_GAP = 0.5

# Way in for a servo: (towards the front, towards the fingers, tilt in degrees).
STRAIGHT = [(0, 0, 0), (45, 0, 0)]
# The rim of the base is in the way of the lowest servo, so it is tilted. The bay
# above it must still be empty.
TILTED = [
    (0, 0, 0), (0.8, -0.4, -1.5), (2.4, 3.6, -9), (4.4, 6, -16.5),
    (4.8, 6.4, -15), (13.2, 6, 0), (45, 6, 0),
]  # fmt: skip
TILT_CENTRE_Y = 8.7

failures = []


def report(name, value, unit, passed):
    print(f"{'ok  ' if passed else 'FAIL'} {name}: {value:.2f} {unit}")
    if not passed:
        failures.append(name)


def load_servo(step_file):
    """Return the body and the flange of the servo."""
    reader = STEPControl_Reader()
    reader.ReadFile(str(step_file))
    reader.TransferRoots()
    shape = reader.OneShape()
    BRepMesh_IncrementalMesh(shape, 0.05, False, 0.3, True)
    solids = []
    explorer = TopExp_Explorer(shape, TopAbs_SOLID)
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "solid.stl"
        while explorer.More():
            StlAPI_Writer().Write(explorer.Current(), str(path))
            mesh = trimesh.load(path)
            mesh.merge_vertices(digits_vertex=3)
            mesh.update_faces(mesh.nondegenerate_faces())
            mesh.remove_unreferenced_vertices()
            solids.append(
                Manifold(Mesh(mesh.vertices.astype("f4"), mesh.faces.astype("u4")))
            )
            explorer.Next()
    return union([solids[i] for i in BODY_SOLIDS]), solids[FLANGE_SOLID]


class Bay:
    """Position of a servo in the left hand."""

    def __init__(self, name, z, turned, way_in=STRAIGHT):
        self.name, self.z, self.turned, self.way_in = name, z, turned, way_in
        columns = dim.SCREW_COLUMNS_X
        if turned:
            columns = tuple(dim.TURNED_SCREW_SHIFT_X - x for x in columns)
        self.screw_columns = columns
        sign = -1 if turned else 1
        self.shift_x = sum(c - sign * s for c, s in zip(columns, SCREWS_X)) / 2
        self.flange_x = sign * FLANGE_AXIS_X + self.shift_x

    def place(self, part, side):
        """Move a servo part into the bay. It is only turned, never mirrored."""
        sign = 1 if side == "left" else -1
        flange_left = self.turned != (side == "right")
        turn = (0, 0, 180) if flange_left else (180, 0, 0)
        return part.rotate(turn).translate((sign * self.shift_x, SEAT_Y, self.z))


def bays():
    lower = dim.ADDED_LENGTH
    return [
        Bay("little", dim.SHARED_BAY_Z, False),
        Bay("ring", dim.SHARED_BAY_Z - dim.NEW_BAY_DISTANCE, False),
        Bay("upper index/middle", dim.UPPER_BAY_Z - lower, True),
        Bay("lower index/middle", dim.LOWER_BAY_Z - lower, True, TILTED),
    ]


def largest_overlap(servo, skeleton, bay):
    """Largest overlap with the skeleton on the way into the bay."""
    centre = (0, TILT_CENTRE_Y, bay.z)
    servo = servo.simplify(0.03).translate([-c for c in centre])
    worst = 0.0
    for start, end in zip(bay.way_in, bay.way_in[1:]):
        change = [b - a for a, b in zip(start, end)]
        steps = int(max(abs(change[0]), abs(change[1]), abs(change[2]) / 3) * 2.5) + 1
        for i in range(steps + 1):
            y, z, tilt = (a + c * i / steps for a, c in zip(start, change))
            moved = servo.rotate((tilt, 0, 0)).translate((0, centre[1] + y, bay.z + z))
            worst = max(worst, (moved ^ skeleton).volume())
    return worst


def check_thumb_servos(side, body, skeleton):
    sign = 1 if side == "left" else -1
    for name, (turn, position, way_in) in THUMB_SERVOS.items():
        servo = body.rotate(turn)
        if name == "thumb rotation" and side == "right":
            servo = servo.rotate((0, 0, 180))
        servo = servo.translate((sign * position[0], *position[1:]))
        worst = 0.0
        for start, end in zip(way_in, way_in[1:]):
            steps = int(math.dist(start, end) * 2) + 1
            for i in range(steps + 1):
                shift = [a + (b - a) * i / steps for a, b in zip(start, end)]
                worst = max(worst, (servo.translate(shift) ^ skeleton).volume())
        report(f"{side}, {name}: way in, overlap", worst, "mm3", worst <= MAX_OVERLAP)


def check_side(side, body, flange, source, stl_dir):
    sign = 1 if side == "left" else -1
    skeleton = load(stl_dir / side / f"skeleton-6-servo-{side}.stl")
    covers = {
        kind: load(stl_dir / side / f"lower-cover-{kind}-6-servo-{side}.stl")
        for kind in ("back", "front")
    }
    servos = []
    for bay in bays():
        name = f"{side}, {bay.name}"
        servo = bay.place(body, side)
        servos.append((bay.name, servo))
        overlap = (servo ^ skeleton).volume()
        report(f"{name}: servo in skeleton, overlap", overlap, "mm3", overlap <= MAX_OVERLAP)
        gap = bay.place(flange, side).min_gap(skeleton, 10)
        report(f"{name}: flange in its opening, gap", gap, "mm", gap >= MIN_FLANGE_GAP)
        gap = servo.min_gap(covers["front"], 20)
        report(f"{name}: servo to front cover, gap", gap, "mm", gap >= MIN_COVER_GAP)
        screws, drivers = [], []
        for x in bay.screw_columns:
            for offset in (-dim.SCREW_ROW_OFFSET, dim.SCREW_ROW_OFFSET):
                at = (sign * x, bay.z + offset)
                screws.append(rod((at[0], -14, at[1]), (at[0], -16, at[1]), SCREW_DIAMETER))
                drivers.append(
                    rod((at[0], -18, at[1]), (at[0], -75, at[1]), SCREWDRIVER_DIAMETER)
                )
        blocked = (union(screws) ^ skeleton).volume()
        report(f"{name}: screws, blocked", blocked, "mm3", blocked <= MAX_OVERLAP)
        blocked = (union(drivers) ^ skeleton).volume()
        report(f"{name}: screwdriver, blocked", blocked, "mm3", blocked <= 1.0)
        overlap = largest_overlap(servo, skeleton, bay)
        report(f"{name}: way in, overlap", overlap, "mm3", overlap <= MAX_OVERLAP)
    for (first, a), (second, b) in zip(servos, servos[1:]):
        gap = a.min_gap(b, 10)
        report(f"{side}: {first} to {second} servo, gap", gap, "mm", gap >= MIN_SERVO_GAP)

    check_thumb_servos(side, body, skeleton)

    # The spool sits on the flange. The assembly model shows it further inside.
    flange_y = SEAT_Y - FLANGE_FACE_Y
    for name, spool in spool_assemblies(source).items():
        spool = spool.translate((0, flange_y - spool.bounding_box()[4], 0))
        if side == "right":
            spool = mirror_side(spool)
        gap = spool.min_gap(covers["back"], 20)
        report(f"{side}: {name} to back cover, gap", gap, "mm", gap >= MIN_COVER_GAP)
    for bay in bays():
        x = sign * bay.flange_x
        rim = Manifold.cylinder(1.0, dim.SPOOL_RIM_RADIUS).rotate((90, 0, 0))
        rim = rim.translate((x, flange_y, bay.z))
        gap = rim.min_gap(skeleton, 10)
        report(f"{side}, {bay.name}: spool rim to back plate, gap", gap, "mm", gap >= 0.2)


def main(step_file, source, stl_dir):
    body, flange = load_servo(step_file)
    for side in ("right", "left"):
        check_side(side, body, flange, Path(source), Path(stl_dir))
    if failures:
        sys.exit(f"{len(failures)} check(s) failed")


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    main(*sys.argv[1:])
