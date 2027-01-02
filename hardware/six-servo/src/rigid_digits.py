"""Build fingers, thumb and palm that are printed from one rigid material.

Usage: python rigid_digits.py SOURCE_DIR V1_STL_DIR SKELETON_LEFT.stl OUT_DIR left|right

The original fingers are printed from TPU around rigid bones. Here each finger is cut at
its joints into four rigid parts, which turn on M2x12 screws. The outer shape, the
tendon canals and the seat in the skeleton stay the same, so that a TPU finger can
replace a rigid one later.

SOURCE_DIR is the output of export_source.py. V1_STL_DIR is hardware/CAD/STL in the V1
branch of opsobot/rebelia. The parts are written in the position for printing.
"""

import itertools
import sys
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold, Mesh

import dimensions as dim
from extension import PATHS
from geometry import load, mirror_side

BARREL_RADIUS = 3.2
BARREL_GAP = 0.35
STOP_GAP = 0.1  # half of the gap between two parts of a straight finger
LAP_GAP = 0.1  # half of the gap between the two halves of a hinge
SEAT_GAP = 0.2
THREAD_RADIUS, FREE_RADIUS, HEAD_RADIUS = 0.85, 1.1, 2.15
HEAD_SEAT = 13.0  # from the side with the thread, for an M2x12 screw
TENDON_HOLE_RADIUS = 1.05
LUG_LENGTH = 5.0
SEAT_TAB_TOP = 2.9  # above the seat screw, inside the slot of the plate
SWEEP_STEP = 2  # degrees

# Fingers: part name in V1, expected heights of the joints, y of the hinge axis.
FINGERS = {
    "index": ("Index", (-40.4, 7.4, 34.3)),
    "middle": ("Middle", (-39.6, 12.6, 41.7)),
    "ring": ("Ring", (-44.6, 3.4, 30.3)),
    "little": ("Little", (-56.1, -16.6, 5.1)),
}
FINGER_AXIS_Y = -1.8
FINGER_LIMITS = (80, 80, 60)
FINGER_TRIM = 1.0  # removed at both sides, for a flat face on the print bed
FINGER_TIP_HOLE = 4.8  # above the last joint

# Thumb: z runs along the thumb and y towards flexion, from the joint at the base.
THUMB_ORIGIN = np.array((69.4, 14.4, -91.7))
THUMB_ALONG = np.array((0.869, 0.230, 0.440))
THUMB_FLEXION = np.array((-0.493, 0.301, 0.816))
THUMB_SHIFT_X = -1.6  # V1 thumb to the canals of the V2 base
THUMB_JOINTS = (3.6, 40.2)
THUMB_LIMITS = (60, 65)
THUMB_HALF_WIDTH = 9.0
THUMB_TIP_HOLE = 47.0
THUMB_SEAT_SCREWS = ((-6.9, -16.5), (6.9, -16.5))  # M3 through the base: x, z
THUMB_AXIS = np.array((18.2, 2.2, 0))  # rotation of the thumb base, parallel to z
THUMB_ROTATION = 80
PALM_GAP = 0.3
PALM_SCREW_RADIUS = 1.15  # M2 turns freely


def box(low, high):
    return Manifold.cube(tuple(np.subtract(high, low))).translate(tuple(low))


def cylinder_x(x_min, x_max, y, z, radius):
    body = Manifold.cylinder(x_max - x_min, radius, quality=64)
    return body.rotate((0, 90, 0)).translate((x_min, y, z))


def hole_y(x, z, radius=TENDON_HOLE_RADIUS):
    body = Manifold.cylinder(60, radius, quality=32, center=True)
    return body.rotate((90, 0, 0)).translate((x, 0, z))


def bend(solid, y, z, degrees):
    """Turn a part around a hinge axis, towards flexion."""
    return solid.translate((0, -y, -z)).rotate((-degrees, 0, 0)).translate((0, y, z))


def largest(solid):
    return max(solid.decompose(), key=lambda part: part.volume())


def outer_shell(path, transform=None):
    """Outer skin with all tendon canals, without the hollows for the bones."""
    shell = max(trimesh.load(path).split(only_watertight=False), key=lambda part: abs(part.volume))
    if transform is not None:
        shell.apply_transform(transform)
    if shell.volume < 0:
        shell.invert()
    return Manifold(Mesh(shell.vertices.astype(np.float32), shell.faces.astype(np.uint32)))


def close_back(solid, z, y_max, depth):
    """Extend both faces of a joint at the back, so that they stop the extension."""
    for side in (-1, 1):
        plate = solid.slice(z + side * depth).extrude(depth)
        plate = plate.translate((0, 0, z - (depth if side < 0 else 0)))
        solid += plate ^ box((-99, -40, z - depth), (99, y_max, z + depth))
    return solid


def add_hinge(parts, k, y, z, x_min, x_max, plate=None):
    """Half-lap hinge between part k and part k + 1.

    Odd parts have the half at low x with the thread, even parts the other half. So
    every part lies flat on one side of the bed, and needs no supports.
    """
    middle = (x_min + x_max) / 2
    halves = {1: (x_min, middle - LAP_GAP), 0: (middle + LAP_GAP, x_max)}
    screw = cylinder_x(x_min - 1, middle, y, z, THREAD_RADIUS)
    screw += cylinder_x(middle - 0.2, x_max + 1, y, z, FREE_RADIUS)
    screw += cylinder_x(x_min + HEAD_SEAT, x_max + 1, y, z, HEAD_RADIUS)
    for i, side in ((k, -1), (k + 1, 1)):
        own, other = halves[i % 2], halves[1 - i % 2]
        neck = plate if plate and i == k else BARREL_RADIUS
        ends = sorted((z, z + side * LUG_LENGTH))
        lug = cylinder_x(*own, y, z, BARREL_RADIUS)
        lug += box((own[0], y - neck, ends[0]), (own[1], y + neck, ends[1]))
        if neck == BARREL_RADIUS:
            free = (
                (other[0] - 1, other[1] + LAP_GAP)
                if i % 2 == 0
                else (other[0] - LAP_GAP, other[1] + 1)
            )
            parts[i] -= cylinder_x(*free, y, z, BARREL_RADIUS + BARREL_GAP)
        parts[i] = parts[i] + lug - screw


def make_room(fixed, moving, y, z, limit):
    """Cut from a part what the next part needs when it bends."""
    for angle in range(0, limit + SWEEP_STEP + 1, SWEEP_STEP):
        fixed -= bend(moving, y, z, angle)
    return fixed


def with_gap(solid, neighbour, gap=SEAT_GAP):
    for shift in itertools.product((-gap, 0, gap), repeat=3):
        solid -= neighbour.translate(shift)
    return solid


def joint_height(solid, expected):
    """Height of the thinnest cross-section near the expected joint."""
    heights = np.arange(expected - 2, expected + 2, 0.05)
    areas = np.array([solid.slice(z).area() for z in heights])
    return float(heights[areas < areas.min() * 1.05].mean())


def fit_seat(seat, name):
    """Line up the screw hole with the skeleton and add the extension canal."""
    x, z = dim.SEAT_SCREWS[name]
    extension = dim.SEAT_TAB_EXTENSION.get(name, 0)
    if extension:
        # Only the tab is below the plate, so the plate itself stays as it is.
        tab = seat ^ box((-99, -40, -99), (99, 40, z + SEAT_TAB_TOP))
        seat += Manifold.batch_hull([tab, tab.translate((0, 0, -extension))])
        seat -= hole_y(x, z, dim.SEAT_SCREW_HOLE_DIAMETER / 2)
    x, y, z = PATHS[name].seat
    canal = Manifold.cylinder(60, TENDON_HOLE_RADIUS, quality=32, center=True)
    return seat - canal.translate((x, y, z))


def build_finger(name, v1_dir, skeleton):
    file, expected = FINGERS[name]
    solid = outer_shell(v1_dir / f"{file} Flex.stl")
    x_low, _, z_low, x_high, _, z_high = solid.bounding_box()
    x_min, x_max = x_low + FINGER_TRIM, x_high - FINGER_TRIM
    joints = [joint_height(solid, z) for z in expected]
    for z in joints:
        solid = close_back(solid, z, FINGER_AXIS_Y - 0.8, 1.0)
    solid ^= box((x_min, -40, z_low - 1), (x_max, 40, z_high + 1))
    ends = [(z_low - 1, joints[0]), *zip(joints, joints[1:]), (joints[-1], z_high + 1)]
    parts = [
        solid ^ box((-99, -40, low + STOP_GAP), (99, 40, high - STOP_GAP)) for low, high in ends
    ]
    for k, z in enumerate(joints):
        add_hinge(parts, k, FINGER_AXIS_Y, z, x_min, x_max)
    parts[3] -= hole_y((x_min + x_max) / 2, joints[2] + FINGER_TIP_HOLE)
    for k, z in enumerate(joints):
        parts[k] = make_room(parts[k], parts[k + 1], FINGER_AXIS_Y, z, FINGER_LIMITS[k])
    near = skeleton ^ box((x_low - 3, -40, z_low - 3), (x_high + 3, 40, joints[0]))
    parts[0] = fit_seat(with_gap(parts[0], near), name)
    return [largest(part) for part in parts], joints


def thumb_frame():
    along = THUMB_ALONG / np.linalg.norm(THUMB_ALONG)
    flexion = THUMB_FLEXION - THUMB_FLEXION @ along * along
    flexion /= np.linalg.norm(flexion)
    frame = np.eye(4)
    frame[:3, :3] = np.cross(flexion, along), flexion, along
    frame[:3, 3] = -frame[:3, :3] @ THUMB_ORIGIN
    return frame


def build_thumb(source, v1_dir):
    """Tongue in the thumb base, lower part and tip, in the frame of the thumb."""
    frame = thumb_frame()
    shift = np.eye(4)
    shift[0, 3] = THUMB_SHIFT_X
    solid = outer_shell(v1_dir / "Thumb Flex.stl", shift @ frame)
    base, tongue = (
        load(source / f"{name}.stl").transform(frame[:3]) for name in ("thumb_base", "thumb_flex")
    )
    bones = load(source / "thumb_bones.stl").transform(frame[:3])
    for shift in itertools.product((-0.02, 0.02), repeat=3):  # overlap, not only touch
        tongue += bones.translate(shift)
    half, (lower, upper) = THUMB_HALF_WIDTH, THUMB_JOINTS
    solid = close_back(solid, upper, -1.2, 4.5) ^ box((-half, -40, -40), (half, 40, 90))
    tongue ^= box((-half, -5, -30), (half, 5, -1))
    tongue += tongue.translate((0, 0, 1.4))
    # The shifted copies close most of the two screw holes, so cut them again.
    for x, z in THUMB_SEAT_SCREWS:
        tongue -= hole_y(x, z, dim.SEAT_SCREW_HOLE_DIAMETER / 2)
    parts = [
        tongue,
        solid ^ box((-99, -40, 0.4), (99, 40, upper - STOP_GAP)),
        solid ^ box((-99, -40, upper + STOP_GAP), (99, 40, 99)),
    ]
    add_hinge(parts, 0, 0, lower, -half, half, plate=1.5)
    add_hinge(parts, 1, 0, upper, -half, half)
    fixed = parts[0] + base
    # The base stays as it is, so the moving part gives way here.
    parts[1] = make_room_moving(parts[1], fixed + fixed.translate((0, 0, 0.25)), lower)
    parts[1] = make_room(parts[1], parts[2], 0, upper, THUMB_LIMITS[1])
    parts[2] -= hole_y(0, THUMB_TIP_HOLE)
    return [largest(part) for part in parts], base


def palm_screw_holes():
    """The soft original is pierced by the screws, a rigid palm needs holes."""
    turns = {"x": (0, 90, 0), "y": (-90, 0, 0)}
    hole = Manifold.cylinder(15, PALM_SCREW_RADIUS, quality=32)
    return sum(
        (hole.rotate(turns[axis]).translate(start) for start, axis in dim.PALM_SCREWS),
        Manifold(),
    )


def build_palm(source, skeleton):
    """Palm with a gap to the skeleton and with room for the thumb base to turn.

    The soft original gives way where the thumb base meets it.
    """
    palm = with_gap(load(source / "palm.stl"), skeleton)
    low, high = np.reshape(palm.bounding_box(), (2, 3))
    base = load(source / "thumb_base.stl").translate(-THUMB_AXIS)
    swept = Manifold()
    for angle in range(0, THUMB_ROTATION + SWEEP_STEP + 1, SWEEP_STEP):
        swept += base.rotate((0, 0, angle)).translate(THUMB_AXIS) ^ box(low - 1, high + 1)
    palm = largest(with_gap(palm, swept, PALM_GAP)) - palm_screw_holes()
    for angle in range(0, THUMB_ROTATION + 1, 10):
        overlap = (base.rotate((0, 0, angle)).translate(THUMB_AXIS) ^ palm).volume()
        if overlap > 0.1:
            sys.exit(f"palm: blocks the thumb at {angle} deg by {overlap:.2f} mm3")
    print(f"ok   palm: the thumb base turns freely up to {THUMB_ROTATION} deg")
    return palm


def make_room_moving(moving, fixed, z):
    for angle in range(0, THUMB_LIMITS[0] + SWEEP_STEP + 1, SWEEP_STEP):
        moving -= bend(fixed, 0, z, -angle)
    return moving


def check(name, parts, joints, y, limits, fixed=None):
    """Exit if two neighbouring parts touch anywhere in their range."""
    for k, (z, limit) in enumerate(zip(joints, limits)):
        other = parts[k] + fixed if fixed and k == 0 else parts[k]
        for angle in range(0, limit + 1, 10):
            overlap = (bend(parts[k + 1], y, z, angle) ^ other).volume()
            if overlap > 0.1:
                sys.exit(f"{name}: joint {k} blocked at {angle} deg by {overlap:.2f} mm3")
    print(f"ok   {name}: joints turn freely up to {limits} deg")


def write(solid, path, side, turn):
    """Save a part as it lies on the bed; turn is the angle around y."""
    solid = mirror_side(solid) if side == "right" else solid
    solid = solid.rotate((0, turn if side == "right" else -turn, 0))
    x_min, y_min, z_min, x_max, y_max, _ = solid.bounding_box()
    solid = solid.translate((-(x_min + x_max) / 2, -(y_min + y_max) / 2, -z_min))
    mesh = solid.simplify(0.002).to_mesh()
    trimesh.Trimesh(mesh.vert_properties[:, :3], mesh.tri_verts).export(path)


def main(source, v1_dir, skeleton, out_dir, side):
    source, v1_dir, out_dir = Path(source), Path(v1_dir), Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    skeleton = load(skeleton)
    digits = {}
    for name in FINGERS:
        digits[name], joints = build_finger(name, v1_dir, skeleton)
        check(name, digits[name], joints, FINGER_AXIS_Y, FINGER_LIMITS)
    digits["thumb"], base = build_thumb(source, v1_dir)
    check("thumb", digits["thumb"], THUMB_JOINTS, 0, THUMB_LIMITS, base)
    for name, parts in digits.items():
        for i, part in enumerate(parts):
            path = out_dir / f"rigid-{name}-{i + 1}-{side}.stl"
            write(part, path, side, 90 if i % 2 else -90)
    write(build_palm(source, skeleton), out_dir / f"rigid-palm-{side}.stl", side, 0)


if __name__ == "__main__":
    if len(sys.argv) != 6 or sys.argv[5] not in ("left", "right"):
        sys.exit(__doc__)
    main(*sys.argv[1:])
