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
import extension
from build import build_flexion_passages, build_screw_pockets
from geometry import above, between, down, load, mirror_side, rod, union

MIN_GAP = 0.5  # mm
SEARCH_LENGTH = 20.0  # mm, gaps above this are reported as this value
MAX_BAY_DIFFERENCE = 1.0  # mm3
MAX_MIRROR_DIFFERENCE = 1.0  # mm3
# The original assembly model has a few small overlaps, for example between the
# spools and the back plate. The new parts must not add to them.
MAX_ADDED_OVERLAP = 0.1  # mm3
SERVO_BODY_Y = (-6.0, 7.0)
# Tubes are soft: they may touch, and the bores in the holders are a press fit.
MAX_TUBE_CONTACT = 1.0  # mm3
MAX_TUBE_PRESS_FIT = 10.0  # mm3
SPOOL_SHIFT_Y = -0.68
MIN_WALL = 0.8
MAX_THIN_WALL = 4.0  # mm3, small spots at the corners of the holders
WALL_SLAB_HEIGHT = 5
OWN_NECK_RADIUS = 7.4  # an extension tendon lies on its own spool within this radius
# Halfway between the spools of the index and the middle finger.
INDEX_SPOOL_BOTTOM_Z = (dim.UPPER_BAY_Z + dim.LOWER_BAY_Z) / 2 - dim.ADDED_LENGTH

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


def check_gap(name, a, b, min_gap=MIN_GAP):
    overlap = (a ^ b).volume()
    if overlap > 0:
        report(f"{name}, overlap", overlap, "mm3", False)
        return
    gap = a.min_gap(b, SEARCH_LENGTH)
    report(f"{name}, gap", gap, "mm", gap >= min_gap)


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


def flexion_tendon(start, spool_z, spool_x=dim.SPOOL_X):
    """Straight tendon from the end of its tube to its spool.

    It touches the flexion groove on the side of higher x.
    """
    x, y, z = start
    dx, dz = x - spool_x, z - spool_z
    radius = dim.FLEXION_GROOVE_RADIUS + dim.TENDON_DIAMETER / 2
    angle = math.atan2(dz, dx) - math.acos(radius / math.hypot(dx, dz))
    end = (spool_x + radius * math.cos(angle), y, spool_z + radius * math.sin(angle))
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


def flexion_tubes(source):
    """All flexion tubes, with the rerouted ends of the ring and middle finger."""
    tubes = load(source / "tubes.stl")
    # The original ring and middle tubes end elsewhere from these heights on.
    ring_end = rod(dim.RING_GUIDE_TOP, dim.RING_HOLDER_STOP, dim.TUBE_DIAMETER)
    middle_end = rod(dim.MIDDLE_GUIDE_BOTTOM, dim.MIDDLE_HOLDER_STOP, dim.TUBE_DIAMETER)
    return above(tubes, dim.MIDDLE_GUIDE_BOTTOM[2]) + ring_end + middle_end


def check_index_and_middle(skeleton, spools):
    """Check that the flexion tendons of the index and middle finger run freely."""
    spool = spools["index/middle spools"]
    lower = dim.ADDED_LENGTH
    index = flexion_tendon(
        dim.INDEX_TENDON_START, dim.UPPER_BAY_Z - lower, dim.TURNED_FLANGE_X
    )
    middle = flexion_tendon(
        dim.MIDDLE_HOLDER_BOTTOM, dim.LOWER_BAY_Z - lower, dim.TURNED_FLANGE_X
    )
    check_gap("index tendon to skeleton", index, skeleton)
    check_gap("middle tendon to skeleton", middle, skeleton)
    check_gap("middle tendon to index tendon", middle, index)
    check_gap(
        "middle tendon to index spool", middle, above(spool, INDEX_SPOOL_BOTTOM_Z)
    )


def check_extension(source, skeleton, covers, spools):
    """Check the extension tendons and their tubes."""
    # On its flange a spool sits a little further out than in the assembly model.
    seated = {name: s.translate((0, SPOOL_SHIFT_Y, 0)) for name, s in spools.items()}
    tubes = flexion_tubes(source)
    for name, spool in seated.items():
        check_gap(f"extension holders to {name}", extension.build_holders(), spool)
    placed = {}
    for name, path in extension.PATHS.items():
        tube = path.tube_body()
        upper = rod(path.seat, path.tube[0], dim.TENDON_DIAMETER)
        lower = rod(path.tube[-1], path.tendon_end, dim.TENDON_DIAMETER)
        placed[name] = (tube, upper, lower)
        # A tube may touch its neighbours and is pressed into its holders.
        for other, solid in (("skeleton", skeleton), ("flexion tubes", tubes)):
            overlap = (tube ^ solid).volume()
            limit = MAX_TUBE_PRESS_FIT if other == "skeleton" else MAX_TUBE_CONTACT
            report(
                f"{name} extension tube in {other}", overlap, "mm3", overlap <= limit
            )
        for side, cover in covers.items():
            check_gap(f"{name} extension tube to {side} cover", tube, cover, 0.1)
        x, z = path.spool
        own_neck = Manifold.cylinder(100, OWN_NECK_RADIUS, center=True)
        own_neck = own_neck.rotate((90, 0, 0)).translate((x, 0, z))
        for part, tendon in (("upper", upper), ("lower", lower)):
            label = f"{name} extension tendon, {part} end"
            check_gap(f"{label}, to skeleton", tendon, skeleton, 0.2)
            check_gap(f"{label}, to flexion tubes", tendon, tubes, 0.1)
            for spool_name, spool in seated.items():
                spool = spool - own_neck
                check_gap(f"{label}, to {spool_name}", tendon, spool)
    names = list(placed)
    for i, first in enumerate(names):
        for second in names[i + 1 :]:
            overlap = (union(placed[first]) ^ union(placed[second])).volume()
            report(
                f"{first} to {second} extension, contact",
                overlap,
                "mm3",
                overlap <= MAX_TUBE_CONTACT,
            )


def check_groove_walls(name, original):
    """Check that the grooves leave a wall on the outside of a back cover."""
    # The grooves also reach far towards the skeleton. Only their back matters here.
    diameter = extension.TUBE_OUTER_DIAMETER + 2 * extension.GROOVE_CLEARANCE
    tubes = [
        extension.polyline(path.tube, diameter) for path in extension.PATHS.values()
    ]
    holders = extension.build_holders().translate((0, -extension.GROOVE_CLEARANCE, 0))
    grooves = union([*tubes, holders])
    _, _, bottom, _, _, top = original.bounding_box()
    top -= 0.5  # the rounded rim
    thin = 0.0
    # The covers are curved outwards, so the hull of a thin slab is its outside.
    for z in range(math.ceil(bottom), int(top), WALL_SLAB_HEIGHT):
        z_max = min(z + WALL_SLAB_HEIGHT, top)
        slab, cut = between(original, z, z_max), between(grooves, z, z_max)
        if cut.is_empty():
            continue
        outside = slab.hull()
        thin += sum(
            (cut.translate((x * MIN_WALL, y * MIN_WALL, 0)) - outside).volume()
            for x, y in ((0, -1), (0.7, -0.7), (-0.7, -0.7))
        )
    report(f"{name}, wall under {MIN_WALL} mm", thin, "mm3", thin <= MAX_THIN_WALL)


def check_finger_holes(skeleton):
    """Check in the built mesh that tendons, tubes and screws of the fingers pass."""
    passages = build_flexion_passages()
    for name, (x, z) in dim.SEAT_SCREWS.items():
        near = between(passages, z - 30, z + 20).trim_by_plane((1, 0, 0), x - 3)
        near = near.trim_by_plane((-1, 0, 0), -x - 3)
        seat = extension.PATHS[name].seat
        probes = {
            "flexion passage": near,
            "seat screw": rod((x, -9, z), (x, 2, z), 3.1),
            "extension hole": rod((*seat[:2], z), (*seat[:2], z + 12), 1.5 * dim.TENDON_DIAMETER),
        }
        for label, probe in probes.items():
            blocked = (probe ^ skeleton).volume()
            report(f"{name} {label}, blocked", blocked, "mm3", blocked < MAX_ADDED_OVERLAP)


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
    # The screw pockets are cut after the bay is copied.
    difference = volume_difference(copy, bay - build_screw_pockets())
    report(
        "new bay against shared bay, difference",
        difference,
        "mm3",
        difference < MAX_BAY_DIFFERENCE,
    )

    check_finger_holes(skeleton)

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
    check_index_and_middle(skeleton, spools)
    covers = {side: parts[f"{side}-cover-back-6-servo"] for side in ("upper", "lower")}
    check_extension(source, skeleton, covers, spools)
    check_groove_walls("upper back cover", load(source / "cover_upper_back.stl"))
    check_groove_walls("lower back cover", load(source / "cover_back.stl"))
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
