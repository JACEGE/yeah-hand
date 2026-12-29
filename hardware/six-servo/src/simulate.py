"""Simulate the whole hand with its six servos in MuJoCo.

Usage: python simulate.py SOURCE_DIR STL_DIR left|right [VIDEO.mp4]

Each finger has three hinges, a flexion and an extension tendon, and its own
servo. The thumb has two hinges and a servo for its rotation. A tendon can only
pull. It loses force in every bend of its path (capstan friction), and a servo
stops pulling at the torque limit of the firmware. The joints are springs,
because they are printed from TPU.

The script moves each finger alone, then the thumb, then everything together, and
repeats this for several values of friction and of extension tendon slack. It
exits with an error if a finger does not close and open in the expected setup,
or if it moves with another servo.

Not simulated: print tolerances, tubes that slip out of their holders, wear, and
the contact with an object. Friction and joint stiffness are assumed ranges.
"""

import math
import subprocess
import sys
from dataclasses import dataclass
from multiprocessing import Pool
from pathlib import Path

import mujoco
import numpy as np
import trimesh

import dimensions as dim
from check import spool_assemblies
from extension import PATHS, RING_SPOOL_Z, SPOOL_NECK_RADIUS
from geometry import above, below, load, save

MM = 0.001
JOINT_LIMIT_DEG = 90

# Finger cross-section, measured on the flexible part of the index finger. Heights
# are measured from the hinge below or above, y is the centre of the tendon when it
# is pulled against the wall of its canal.
JOINT_Y = (-3.1, -1.0, -0.8)  # centre of the printed joint: knuckle, middle, tip
# Body, hinge to measure from, height, y. Body -1 is the finger base. The flexion
# tendon starts at the end of its tube.
FLEXION_SITES = (
    (0, 0, 9.0, 5.2), (0, 1, -8.0, 5.2),
    (1, 1, 6.5, 5.2), (1, 2, -3.5, 5.2), (2, 2, 3.0, 5.9), (2, 2, 8.4, 7.0),
)  # fmt: skip
EXTENSION_SITES = (
    (-1, 0, -4.0, -9.4), (0, 0, 2.2, -7.6), (0, 1, -3.5, -6.2),
    (1, 1, 2.2, -6.8), (1, 2, -2.2, -6.8), (2, 2, 2.5, -6.9), (2, 2, 6.0, -6.9),
)  # fmt: skip
# Width and thickness of the joints, and the length that bends.
JOINT_SECTIONS = ((18.0, 1.5, 3.5), (18.0, 3.0, 3.5), (18.0, 3.0, 3.5))
FINGER_RADIUS = 9.0

# Thumb, read from its bones and canals: hinges, direction to the tip and direction
# of flexion. The tendon anchor points are distances along these from a hinge.
THUMB_AXIS = (18.2, 2.2, -120.0)  # rotation, parallel to z
THUMB_ENTRY = (15.9, 1.5, -141.0)  # where both tendons enter the thumb base
THUMB_JOINTS = ((69.4, 14.4, -91.7), (104.9, 24.0, -74.1))
THUMB_ALONG = np.array((0.869, 0.230, 0.440))
THUMB_FLEXION = np.array((-0.493, 0.301, 0.816))
THUMB_SECTIONS = ((20.0, 2.0, 3.5), (18.7, 2.7, 3.5))
#        (body, hinge, along, towards flexion)
THUMB_FLEXION_SITES = (
    (-1, 0, -2.5, 9.0), (0, 0, 3.5, 8.0), (0, 1, -3.0, 7.0), (1, 1, 5.0, 6.0),
)  # fmt: skip
THUMB_EXTENSION_SITES = (
    (-1, 0, -2.5, -7.3), (0, 0, 2.5, -7.0), (0, 1, -2.5, -5.3), (1, 1, 2.5, -5.3),
)  # fmt: skip
THUMB_SPOOL = (-11.3, 21.0, -149.2)
THUMB_SPOOL_RADIUS = 8.9  # one groove for both tendons
THUMB_ROTATION_DEG = 80

FLEXION_RADIUS = dim.FLEXION_GROOVE_RADIUS + dim.TENDON_DIAMETER / 2
EXTENSION_RADIUS = SPOOL_NECK_RADIUS + dim.TENDON_DIAMETER / 2

# ST3215-HS: 20 kg cm at 12 V. The firmware allows 33 % for fingers and 30 % for
# the thumb, and 20 % for its rotation.
STALL_TORQUE = 20 * 9.81 / 100
FINGER_TORQUE = 0.33 * STALL_TORQUE
THUMB_TORQUE = 0.30 * STALL_TORQUE
ROTATION_TORQUE = 0.20 * STALL_TORQUE

TENDON_STIFFNESS = 50e3  # N/m, braided 0.75 mm line of 0.35 m

# Tubes for the flexion tendons, from the finger to the spool.
FLEXION_TUBES = {
    "little": (
        (-31.5, 7.9, -62), (-31.5, 6.1, -76), (-31.6, -8.4, -82),
        (-29.9, -15.5, -91), (-25, -17.2, -97), (-9.6, -21, -108),
        (-0.5, -21.3, -120), (5.8, -20.8, -132), (8.3, -19.7, -138),
        (7.6, -17.5, -144), dim.LITTLE_TENDON_START,
    ),
    "ring": (
        (-9.1, 7.9, -52), (-9.2, 1.9, -67), (-9.2, -11.8, -73),
        (-9.2, -15.4, -85), (-7.6, -18.3, -97), (-1.5, -20.2, -108),
        (5.3, -21, -120), (11.3, -20.5, -132), dim.RING_GUIDE_TOP,
        dim.RING_HOLDER_TOP, dim.RING_HOLDER_BOTTOM,
    ),
    "middle": (
        (11.6, 8.0, -48.8), (11.7, 4.1, -64.2), (12.2, -4.9, -66.5),
        (12.1, -13.6, -73.6), (13.1, -21.9, -108.6), (14.5, -21.6, -125.5),
        (17.6, -19.1, -137.7), (20.9, -17.5, -151.6), dim.MIDDLE_GUIDE_TOP,
        dim.MIDDLE_HOLDER_TOP, dim.MIDDLE_HOLDER_BOTTOM,
    ),
    "index": (
        (31.2, 8.2, -48.7), (31.4, 4.2, -64.3), (32.0, -4.8, -66.4),
        (31.9, -13.7, -73.6), (22.5, -19.6, -105.7), dim.INDEX_TENDON_START,
    ),
}  # fmt: skip
INDEX_SPOOL_Z = dim.UPPER_BAY_Z - dim.ADDED_LENGTH
MIDDLE_SPOOL_Z = dim.LOWER_BAY_Z - dim.ADDED_LENGTH
SPOOL_AXES = {
    "little": (dim.SHARED_FLANGE_X, dim.SHARED_BAY_Z),
    "ring": (dim.SHARED_FLANGE_X, RING_SPOOL_Z),
    "middle": (dim.TURNED_FLANGE_X, MIDDLE_SPOOL_Z),
    "index": (dim.TURNED_FLANGE_X, INDEX_SPOOL_Z),
}
FINGERS = tuple(SPOOL_AXES)
DIGITS = (*FINGERS, "thumb")
SERVOS = (*DIGITS, "rotation")
COLOURS = {
    "little": "0.9 0.2 0.15 1", "ring": "0.95 0.75 0.1 1",
    "middle": "0.15 0.4 0.9 1", "index": "0.15 0.65 0.3 1",
    "thumb": "0.6 0.3 0.75 1",
}  # fmt: skip


@dataclass(frozen=True)
class Setup:
    """The unknowns of the real hand."""

    friction: float  # tendon in the PTFE tube
    slack: float  # of the extension tendon with the finger straight, in mm
    tpu_modulus: float = 26.0  # MPa, 95A
    friction_plastic: float = 0.2  # tendon on printed edges

    def __str__(self):
        return f"friction {self.friction:.2f}, slack {self.slack:.0f} mm, TPU {self.tpu_modulus:.0f} MPa"


# The manual ties both tendons taut with the finger straight.
EXPECTED = Setup(friction=0.10, slack=0.0)
VARIANTS = (
    EXPECTED, Setup(0.05, 0.0), Setup(0.20, 0.0), Setup(0.10, 5.0),
    Setup(0.10, 0.0, tpu_modulus=10), Setup(0.10, 0.0, tpu_modulus=50),
    Setup(0.20, 0.0, tpu_modulus=50),
)  # fmt: skip

ALL_OPEN = dict.fromkeys(SERVOS, 0.0)
MOVE_SECONDS, HOLD_SECONDS = 0.9, 0.35
MOTION = (
    *((f"{digit} alone", {digit: 1.0}) for digit in DIGITS),
    ("thumb rotates", {"rotation": 1.0}),
    ("grasp with all six", dict.fromkeys(SERVOS, 1.0)),
    ("little finger stays", {"little": 1.0}),
)
# Sum of the joint angles that counts as closed, without an object in the hand.
MIN_CLOSED_DEG = {**dict.fromkeys(FINGERS, 120), "thumb": 80}
MAX_OPEN_DEG = 15.0
MAX_CROSS_MOTION_DEG = 2.0
FRAMES_PER_SECOND = 25


class Side:
    """Writes positions and meshes of the left hand for the chosen hand."""

    def __init__(self, name):
        self.name = name
        self.sign = {"left": 1, "right": -1}[name]
        self.mesh_scale = f"{self.sign * MM} {MM} {MM}"

    def text(self, point):
        x, y, z = point
        return " ".join(f"{value * MM:.5f}" for value in (self.sign * x, y, z))

    def axis(self, direction):
        """Rotation axis: a mirror image turns the other way round."""
        x, y, z = direction
        return f"{x:.4f} {self.sign * y:.4f} {self.sign * z:.4f}"


def total_bend(points):
    """Sum of the angles between the segments of a path, in radians."""
    steps = np.diff(np.array(points, dtype=float), axis=0)
    steps /= np.linalg.norm(steps, axis=1)[:, None]
    return float(np.arccos(np.clip((steps[1:] * steps[:-1]).sum(1), -1, 1)).sum())


def joint_stiffness(section, modulus):
    """Bending stiffness of a printed joint in N m/rad."""
    width, thickness, length = section
    return modulus * width * thickness**3 / 12 / length * MM


def bones(path, axis):
    """Bones sorted from the base to the tip."""
    shells = trimesh.load(path).split(only_watertight=False)
    shells = [shell for shell in shells if len(shell.faces) > 4]
    return sorted(shells, key=lambda shell: shell.bounds[0][axis])


class Digit:
    """Hinges, tendon anchors and bones of one finger or the thumb."""

    def __init__(self, name, source):
        self.name = name
        if name == "thumb":
            self.base, *self.bones = bones(source / "thumb_bones.stl", 0)
            self.joints = [np.array(joint) for joint in THUMB_JOINTS]
            self.axis = np.cross(THUMB_ALONG, THUMB_FLEXION)
            self.sections = THUMB_SECTIONS
            self.tips = [self.joints[1], self.joints[1] + 24 * THUMB_ALONG]
            place = lambda hinge, a, b: hinge + a * THUMB_ALONG + b * THUMB_FLEXION
            sites = THUMB_FLEXION_SITES, THUMB_EXTENSION_SITES
        else:
            self.base, *self.bones = bones(source / f"{name}_bones.stl", 2)
            x = float(self.base.bounds[:, 0].mean())
            edges = [self.base.bounds[1][2]]
            for bone in self.bones:
                edges += [bone.bounds[0][2], bone.bounds[1][2]]
            self.joints = [
                np.array((x, y, (edges[2 * i] + edges[2 * i + 1]) / 2))
                for i, y in enumerate(JOINT_Y)
            ]
            self.axis = np.array((-1.0, 0.0, 0.0))
            self.sections = JOINT_SECTIONS
            self.tips = [*self.joints[1:], np.array((x, 0, edges[-1]))]
            place = lambda hinge, z, y: np.array((x, y, hinge[2] + z))
            sites = FLEXION_SITES, EXTENSION_SITES
        self.sites = {
            kind: [(body, place(self.joints[hinge], a, b)) for body, hinge, a, b in table]
            for kind, table in zip(("flexion", "extension"), sites)
        }
        if name != "thumb":
            self.sites["flexion"].insert(0, (-1, np.array(FLEXION_TUBES[name][0], float)))

    def tube_bend(self, kind):
        """Bend of the tendon between the spool and the finger, in radians."""
        end = self.sites[kind][0][1]
        if self.name == "thumb":
            # Free to the entry, then a printed canal through the thumb base.
            spool = np.add(THUMB_SPOOL, (THUMB_SPOOL_RADIUS, 0, 0))
            after = self.sites[kind][1][1]
            return total_bend((spool, THUMB_ENTRY, end, after))
        if kind == "extension":
            path = PATHS[self.name]
            return total_bend((end, path.seat, *path.tube, path.tendon_end))
        x, z = SPOOL_AXES[self.name]
        tube = FLEXION_TUBES[self.name]
        side = 1 if tube[-1][0] > x else -1
        return total_bend((*tube, (x + side * FLEXION_RADIUS, tube[-1][1], z)))


def digit_xml(digit, side, setup, mesh_dir, offset=(0, 0, 0)):
    """Bodies of one digit and the tendons between its bones."""
    name, text = digit.name, side.text
    colour = COLOURS[name]
    # Neighbouring fingers may touch, the bones of one finger always do.
    contact = 'contype="1" conaffinity="1"' if name in FINGERS else 'contype="0" conaffinity="0"'
    hidden = 'contype="0" conaffinity="0"'
    site_xml, tendon_xml = {body: "" for body in range(-1, 3)}, ""
    for kind, sites in digit.sites.items():
        tendon_xml += f'<spatial name="{name}_{kind}" width="0.0005" rgba="{colour}">'
        for i, (body, point) in enumerate(sites):
            origin = digit.joints[body] if body >= 0 else np.array(offset)
            site = f"{name}_{kind}{i}"
            site_xml[body] += f'<site name="{site}" pos="{text(point - origin)}"/>'
            tendon_xml += f'<site site="{site}"/>'
        tendon_xml += "</spatial>"

    assets = body_xml = ""
    parent = np.array(offset)
    for i, (bone, joint, tip) in enumerate(zip(digit.bones, digit.joints, digit.tips)):
        part = f"{name}{i}"
        bone.export(mesh_dir / f"{part}.stl")
        assets += f'<mesh name="{part}" file="{part}.stl" scale="{side.mesh_scale}"/>'
        along = (tip - joint) / np.linalg.norm(tip - joint)
        start, end = 8 * along, tip - joint - 5 * along
        stiffness = joint_stiffness(digit.sections[i], setup.tpu_modulus)
        body_xml += f"""
        <body name="{part}" pos="{text(joint - parent)}">
          <joint name="{part}" axis="{side.axis(digit.axis)}" range="0 {JOINT_LIMIT_DEG}"
                 limited="true" stiffness="{stiffness:.5f}" damping="0.004"/>
          <geom type="mesh" mesh="{part}" pos="{text(-joint)}" rgba="{colour}"
                mass="0.005" {hidden}/>
          <geom type="capsule" size="{FINGER_RADIUS * MM}" mass="0.005" {contact}
                fromto="{text(start)} {text(end)}" rgba="0.9 0.9 0.9 0.25"/>{site_xml[i]}"""
        parent = joint
    body_xml += "</body>" * len(digit.bones)
    return assets, site_xml[-1] + body_xml, tendon_xml


def tube_xml(points, side, colour, radius=2.0):
    """The tube as it is drawn, without contact."""
    return "".join(
        f'<geom type="capsule" size="{radius * MM}" fromto="{side.text(a)} {side.text(b)}"'
        f' rgba="{colour}" contype="0" conaffinity="0" mass="0"/>'
        for a, b in zip(points, points[1:])
    )


def spool_xml(name, side, centre, torque):
    colour = COLOURS.get(name, "0.6 0.3 0.75 1")
    body = f"""
      <body name="{name}_spool" pos="{side.text(centre)}">
        <joint name="{name}_servo" axis="0 1 0" damping="0.02" armature="0.001"/>
        <geom type="mesh" mesh="{name}_spool" pos="{side.text(np.negative(centre))}"
              rgba="{colour}" mass="0.01" contype="0" conaffinity="0"/>
      </body>"""
    asset = f'<mesh name="{name}_spool" file="{name}_spool.stl" scale="{side.mesh_scale}"/>'
    return asset, body, servo_xml(name, torque)


def servo_xml(name, torque):
    return (
        f'<position name="{name}_servo" joint="{name}_servo" kp="12" kv="0.15"'
        f' forcelimited="true" forcerange="{-torque} {torque}"/>'
    )


def prepare_meshes(source, stl_dir, mesh_dir, side):
    mesh_dir.mkdir(parents=True, exist_ok=True)
    spools = spool_assemblies(source)
    middle_z = (INDEX_SPOOL_Z + MIDDLE_SPOOL_Z) / 2
    both = spools["index/middle spools"]
    thumb = load(source / "flexion_spools.stl").trim_by_plane((0, 1, 0), 0)
    meshes = {
        "little": spools["little spool"], "ring": spools["ring spool"],
        "index": above(both, middle_z), "middle": below(both, middle_z), "thumb": thumb,
    }  # fmt: skip
    for name, solid in meshes.items():
        save(solid, mesh_dir / f"{name}_spool.stl")
    # These are shown only. The skeleton is the part to be printed, not a mirror image.
    skeleton = f"skeleton-6-servo-{side.name}.stl"
    trimesh.load(stl_dir / side.name / skeleton).export(mesh_dir / "skeleton.stl")
    trimesh.load(source / "thumb_base.stl").export(mesh_dir / "thumb_base.stl")


def build_model(digits, side, setup, mesh_dir):
    assets = bodies = tendons = actuators = ""
    for name in FINGERS:
        parts = digit_xml(digits[name], side, setup, mesh_dir)
        assets, bodies, tendons = assets + parts[0], bodies + parts[1], tendons + parts[2]
        path, faint = PATHS[name], COLOURS[name].rsplit(" ", 1)[0] + " 0.45"
        bodies += tube_xml(FLEXION_TUBES[name], side, COLOURS[name])
        bodies += tube_xml(path.tube, side, faint)
        ends = (digits[name].sites["extension"][0][1], path.seat, path.tube[0])
        bodies += tube_xml(ends, side, COLOURS[name], 0.4)
        bodies += tube_xml((path.tube[-1], path.tendon_end), side, COLOURS[name], 0.4)
        x, z = SPOOL_AXES[name]
        parts = spool_xml(name, side, (x, -20, z), FINGER_TORQUE)
        assets, bodies, actuators = assets + parts[0], bodies + parts[1], actuators + parts[2]

    thumb = digit_xml(digits["thumb"], side, setup, mesh_dir, THUMB_AXIS)
    spool = spool_xml("thumb", side, THUMB_SPOOL, THUMB_TORQUE)
    assets += thumb[0] + spool[0]
    tendons += thumb[2]
    actuators += spool[2] + servo_xml("rotation", ROTATION_TORQUE)
    entry = side.text(np.subtract(THUMB_ENTRY, THUMB_AXIS))
    tangent = side.text(np.add(THUMB_SPOOL, (THUMB_SPOOL_RADIUS, 0, 0)))
    tendons += f"""<spatial name="thumb_entry" width="0.0005" rgba="{COLOURS['thumb']}">
        <site site="thumb_tangent"/><site site="thumb_entry"/></spatial>"""
    bodies += f"""{spool[1]}<site name="thumb_tangent" pos="{tangent}"/>
      <body name="thumb_base" pos="{side.text(THUMB_AXIS)}">
        <joint name="rotation_servo" axis="{side.axis((0, 0, 1))}" damping="0.02"
               armature="0.001"/>
        <geom type="mesh" mesh="thumb_base" pos="{side.text(np.negative(THUMB_AXIS))}"
              rgba="0.75 0.75 0.78 1" mass="0.025" contype="0" conaffinity="0"/>
        <site name="thumb_entry" pos="{entry}"/>{thumb[1]}
      </body>"""
    pulls = "".join(
        f'<motor name="{d}_{kind}" tendon="{d}_{kind}" gear="-1"/>'
        for d in DIGITS
        for kind in ("flexion", "extension")
    )
    return mujoco.MjModel.from_xml_string(f"""
    <mujoco>
      <compiler angle="degree" meshdir="{mesh_dir}" balanceinertia="true"/>
      <option timestep="0.00025" gravity="0 0 0" integrator="implicitfast"/>
      <default><joint armature="0.000003"/><site size="0.0003" rgba="0 0 0 0"/></default>
      <visual><global offwidth="960" offheight="960"/>
        <headlight ambient="0.45 0.45 0.45" diffuse="0.5 0.5 0.5"/></visual>
      <asset>{assets}
        <mesh name="skeleton" file="skeleton.stl" scale="{MM} {MM} {MM}"/>
        <mesh name="thumb_base" file="thumb_base.stl" scale="{side.mesh_scale}"/>
        <texture type="skybox" builtin="flat" rgb1="1 1 1" width="8" height="8"/>
      </asset>
      <worldbody>
        <light pos="0.2 -0.5 0.4" dir="-0.3 0.8 -0.5" diffuse="0.4 0.4 0.4"/>
        <geom type="mesh" mesh="skeleton" rgba="0.6 0.62 0.66 1" contype="0"
              conaffinity="0"/>{bodies}
      </worldbody>
      <tendon>{tendons}</tendon>
      <actuator>{actuators}{pulls}</actuator>
    </mujoco>""")


class Bowden:
    """Elastic tendon with capstan friction between the spool and the finger.

    One friction point splits the tendon into two springs. The tendon slips there
    when the ratio of the two forces exceeds exp(friction x bend).
    """

    def __init__(self, slack):
        self.slipped = slack * MM / 2
        self.slack = slack * MM

    def pull(self, finger, spool, friction):
        """Forces at the finger and at the spool.

        finger: how much longer the path in the finger is than in the open hand.
        spool: how much tendon the spool has let out.
        """
        available = spool + self.slack
        stiffness = 2 * TENDON_STIFFNESS
        loss = math.exp(-friction)
        if finger <= available:
            self.slipped = min(max(self.slipped, finger), available)
            return 0.0, 0.0
        at_finger = max(0.0, finger - self.slipped)
        at_spool = max(0.0, self.slipped - available)
        if at_finger * loss > at_spool:
            self.slipped = (finger * loss + available) / (loss + 1)
        elif at_spool * loss > at_finger:
            self.slipped = (finger + available * loss) / (1 + loss)
        return (
            stiffness * max(0.0, finger - self.slipped),
            stiffness * max(0.0, self.slipped - available),
        )


class Hand:
    def __init__(self, source, side, setup, mesh_dir):
        self.setup = setup
        self.digits = {name: Digit(name, source) for name in DIGITS}
        self.model = model = build_model(self.digits, side, setup, mesh_dir)
        self.data = mujoco.MjData(model)
        mujoco.mj_forward(model, self.data)
        self.open_length = self.data.ten_length.copy()
        self.tendon = {
            (d, k): model.tendon(f"{d}_{k}").id for d in DIGITS for k in ("flexion", "extension")
        }
        self.motor = {key: model.actuator(f"{key[0]}_{key[1]}").id for key in self.tendon}
        self.entry = model.tendon("thumb_entry").id
        self.servo = {s: model.actuator(f"{s}_servo").id for s in SERVOS}
        self.servo_dof = {s: model.joint(f"{s}_servo").id for s in SERVOS}
        self.dofs = {
            d: [model.joint(f"{d}{i}").id for i in range(len(self.digits[d].joints))]
            for d in DIGITS
        }
        self.radius = {
            (d, k): r
            for d in FINGERS
            for k, r in (("flexion", FLEXION_RADIUS), ("extension", EXTENSION_RADIUS))
        }
        half = dim.TENDON_DIAMETER / 2
        self.radius |= {("thumb", k): THUMB_SPOOL_RADIUS + half for k in ("flexion", "extension")}
        self.bowden = {key: Bowden(self.slack(*key)) for key in self.tendon}
        self.bend = {(d, k): self.digits[d].tube_bend(k) for d, k in self.tendon}
        self.closed_pose = {d: self.find_closed_pose(d) for d in DIGITS}
        self.closing_angle = {d: self.find_closing_angle(d) for d in DIGITS}
        self.opening_angle = {
            d: -self.slack(d, "extension") / self.radius[d, "extension"] for d in DIGITS
        }

    def slack(self, digit, kind):
        return self.setup.slack if kind == "extension" and digit in FINGERS else 0.0

    def path_change(self, digit, kind, pose):
        """Change of the path in the finger from the straight finger, in mm."""
        data = mujoco.MjData(self.model)
        data.qpos[self.dofs[digit]] = np.radians(pose)
        mujoco.mj_forward(self.model, data)
        tendon = self.tendon[digit, kind]
        return (data.ten_length[tendon] - self.open_length[tendon]) / MM

    def find_closed_pose(self, digit):
        """Joint angles at which the flexion tendon is at its shortest."""
        units = np.eye(len(self.dofs[digit]))
        angles = range(0, JOINT_LIMIT_DEG + 1, 2)
        return [min(angles, key=lambda a: self.path_change(digit, "flexion", a * u)) for u in units]

    def find_closing_angle(self, digit):
        travel = -self.path_change(digit, "flexion", self.closed_pose[digit])
        return travel / self.radius[digit, "flexion"]

    def target(self, servo, share):
        if servo == "rotation":
            return math.radians(THUMB_ROTATION_DEG) * share
        low, high = self.opening_angle[servo], self.closing_angle[servo]
        return low + (high - low) * share

    def finger_bend(self, digit):
        return float(np.degrees(self.data.qpos[self.dofs[digit]].sum()))

    def step(self):
        """One time step; returns the torque of each servo in N m."""
        data, setup = self.data, self.setup
        for digit in DIGITS:
            angle = data.qpos[self.servo_dof[digit]]
            joints = data.qpos[self.dofs[digit]].sum()
            torque = 0.0
            for kind, sign in (("flexion", -1), ("extension", 1)):
                key = digit, kind
                path = data.ten_length[self.tendon[key]] - self.open_length[self.tendon[key]]
                in_base = setup.friction
                if digit == "thumb":
                    path += data.ten_length[self.entry] - self.open_length[self.entry]
                    in_base = setup.friction_plastic
                friction = in_base * self.bend[key] + setup.friction_plastic * max(0.0, joints)
                radius = self.radius[key] * MM
                pull, at_spool = self.bowden[key].pull(path, sign * angle * radius, friction)
                data.ctrl[self.motor[key]] = pull
                torque += sign * at_spool * radius
            data.qfrc_applied[self.servo_dof[digit]] = torque
        mujoco.mj_step(self.model, data)
        return {s: abs(data.actuator_force[self.servo[s]]) for s in SERVOS}


def run(hand, on_frame=None):
    """Play the motion; return the results of each phase."""
    timestep = hand.model.opt.timestep
    per_frame = round(1 / FRAMES_PER_SECOND / timestep)
    results, count = [], 0
    current = {s: hand.target(s, 0.0) if s != "rotation" else 0.0 for s in SERVOS}
    for name, wanted in (
        ("start", {}),
        *((n + e, w if not e else {}) for n, w in MOTION for e in ("", ", open")),
    ):
        goals = {s: hand.target(s, wanted.get(s, 0.0)) for s in SERVOS}
        start, peak, contacts = dict(current), dict.fromkeys(SERVOS, 0.0), 0
        swing = {d: [math.inf, -math.inf] for d in DIGITS}
        for i in range(round((MOVE_SECONDS + HOLD_SECONDS) / timestep)):
            t = min(1.0, i * timestep / MOVE_SECONDS)
            blend = (1 - math.cos(math.pi * t)) / 2
            for s in SERVOS:
                hand.data.ctrl[hand.servo[s]] = start[s] + (goals[s] - start[s]) * blend
            torque = hand.step()
            contacts += hand.data.ncon
            for s in SERVOS:
                peak[s] = max(peak[s], torque[s])
            if count % 40 == 0:
                for d in DIGITS:
                    bend = hand.finger_bend(d)
                    swing[d] = [min(swing[d][0], bend), max(swing[d][1], bend)]
            if on_frame and count % per_frame == 0:
                on_frame(hand)
            count += 1
        # A servo that has reached its torque limit does not get to its goal.
        current = goals
        if name == "grasp with all six":
            grasp = {d: np.degrees(hand.data.qpos[hand.dofs[d]]) for d in DIGITS}
        results.append(
            (
                name,
                wanted,
                {d: hand.finger_bend(d) for d in DIGITS},
                swing,
                peak,
                contacts,
                float(np.degrees(hand.data.qpos[hand.servo_dof["rotation"]])),
            )
        )
    return results, grasp


def record(video, side):
    """Return a frame callback that pipes two camera views to ffmpeg."""
    cameras = []
    for azimuth, elevation in ((60, -8), (205, -12)):
        if side.sign < 0:
            azimuth = 180 - azimuth
        camera = mujoco.MjvCamera()
        camera.lookat[:] = (0.02 * side.sign, 0.005, -0.105)
        camera.distance, camera.azimuth, camera.elevation = 0.5, azimuth, elevation
        cameras.append(camera)
    state = {}

    def on_frame(hand):
        if not state:
            state["renderer"] = mujoco.Renderer(hand.model, 720, 600)
            state["ffmpeg"] = subprocess.Popen(
                ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo",
                 "-pix_fmt", "rgb24", "-s", "1200x720", "-r", str(FRAMES_PER_SECOND),
                 "-i", "-", "-pix_fmt", "yuv420p", str(video)],
                stdin=subprocess.PIPE,
            )  # fmt: skip
        views = []
        for camera in cameras:
            state["renderer"].update_scene(hand.data, camera)
            views.append(state["renderer"].render())
        state["ffmpeg"].stdin.write(np.hstack(views).tobytes())

    def close():
        state["ffmpeg"].stdin.close()
        state["ffmpeg"].wait()

    return on_frame, close


def simulate(job):
    """Run one setup; return its report and its failures."""
    source, side_name, setup, mesh_dir, video = job
    side = Side(side_name)
    hand = Hand(source, side, setup, mesh_dir)
    on_frame, close = record(video, side) if video else (None, None)
    results, grasp = run(hand, on_frame)
    if close:
        close()

    lines, failures = [f"== {setup}"], []
    for d in DIGITS:
        turn = math.degrees(hand.closing_angle[d] - hand.opening_angle[d])
        needed = hand.path_change(d, "extension", grasp[d])
        bends = [math.degrees(hand.bend[d, k]) for k in ("flexion", "extension")]
        left = [100 * math.exp(-setup.friction * hand.bend[d, k]) for k in ("flexion", "extension")]
        lines.append(
            f"{d}: joints closed "
            + "/".join(f"{angle:.0f}" for angle in grasp[d])
            + f" deg, servo turns up to {turn:.0f} deg, extension tendon moves {needed:.1f} mm,"
            f" path bends {bends[0]:.0f} and {bends[1]:.0f} deg,"
            f" {left[0]:.0f} and {left[1]:.0f} % of the force arrives (flexion, extension)"
        )
    limits = {
        **dict.fromkeys(FINGERS, FINGER_TORQUE),
        "thumb": THUMB_TORQUE,
        "rotation": ROTATION_TORQUE,
    }
    for name, wanted, end, swing, peak, contacts, rotation in results:
        lines.append(
            f"{name:28s} bend "
            + " ".join(f"{end[d]:4.0f}" for d in DIGITS)
            + f"  rotation {rotation:3.0f}  torque % of limit "
            + " ".join(f"{100 * peak[s] / limits[s]:3.0f}" for s in SERVOS)
            + f"  contacts {contacts}"
        )
        for d in DIGITS:
            if wanted.get(d) and end[d] < MIN_CLOSED_DEG[d]:
                failures.append(f"{name}: {d} closes only to {end[d]:.0f} deg")
            if not wanted.get(d) and end[d] > MAX_OPEN_DEG:
                failures.append(f"{name}: {d} stays bent by {end[d]:.0f} deg")
        if name.endswith("alone") or name == "thumb rotates":
            # The thumb tendons pass beside its rotation axis, as in the original,
            # so the rotation also bends the thumb a little.
            for d in FINGERS if name == "thumb rotates" else DIGITS:
                if d not in wanted and swing[d][1] - swing[d][0] > MAX_CROSS_MOTION_DEG:
                    failures.append(f"{name}: {d} moves by {swing[d][1] - swing[d][0]:.1f} deg")
    return "\n".join(lines), failures


def main(source, stl_dir, side_name, video=None):
    source, stl_dir = Path(source).resolve(), Path(stl_dir)
    mesh_dir = source / f"simulation-{side_name}"
    prepare_meshes(source, stl_dir, mesh_dir, Side(side_name))
    jobs = []
    for i, setup in enumerate(VARIANTS):
        own_dir = mesh_dir / str(i)
        own_dir.mkdir(exist_ok=True)
        for file in mesh_dir.glob("*.stl"):
            (own_dir / file.name).write_bytes(file.read_bytes())
        jobs.append((source, side_name, setup, own_dir, video if setup == EXPECTED else None))
    with Pool() as pool:
        outcomes = pool.map(simulate, jobs, chunksize=1)
    for setup, (report, failures) in zip(VARIANTS, outcomes):
        print(report)
        print("\n".join(f"  ! {failure}" for failure in failures) or "  ok")
    if outcomes[VARIANTS.index(EXPECTED)][1]:
        sys.exit("the expected setup fails")


if __name__ == "__main__":
    if len(sys.argv) not in (4, 5) or sys.argv[3] not in ("left", "right"):
        sys.exit(__doc__)
    main(*sys.argv[1:])
