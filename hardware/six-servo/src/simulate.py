"""Simulate the little and ring finger, each on its own servo, in MuJoCo.

Usage: python simulate.py SOURCE_DIR STL_DIR left|right [VIDEO.mp4]

Each finger has three hinges and two tendons. A tendon can only pull: its free
length follows the angle of its spool, and the finger moves by itself. The
script moves one finger after the other, then both, and exits with an error if
a finger does not follow its own servo, moves with the other one, or touches it.

Not simulated: friction in the tubes, stretch of the tendons, stiffness of the
printed joints, print tolerances, and the strength of the servos. The file of
the original has no extension tendons, so their path along the finger is assumed.
"""
import math
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np
import trimesh

import dimensions as dim
from check import spool_assemblies
from geometry import save

MM = 0.001

# Measured on the bones and on the canals of the finger model, in mm.
JOINT_Y = (-2.7, -0.5, -0.3)  # knuckle, middle, tip
FLEXION_Y = 6.0
JOINT_LIMIT_DEG = 90
# Ends of the tendon canals, measured from the lower and upper end of each bone.
CANAL_ENDS = ((2.2, -3.5), (2.5, 0.4), (7.0, None))
FINGER_RADIUS = 9.0
EXTENSION_SPOOL_RADIUS = 4.05

# Assumed: the extension tendon runs along the back of the bones.
EXTENSION_Y = -5.5

FINGERS = {
    "little": {
        "colour": "0.9 0.2 0.15 1",
        "spool_z": dim.SHARED_BAY_Z,
        # Tube from the knuckle to its holder, read from the original model.
        "tube": [
            (-31.5, 7.9, -62), (-31.5, 6.1, -76), (-31.6, -8.4, -82),
            (-29.9, -15.5, -91), (-25, -17.2, -97), (-9.6, -21, -108),
            (-0.5, -21.3, -120), (5.8, -20.8, -132), (8.3, -19.7, -138),
            (7.6, -17.5, -144), dim.LITTLE_TENDON_START,
        ],
    },
    "ring": {
        "colour": "0.95 0.75 0.1 1",
        "spool_z": dim.SHARED_BAY_Z - dim.NEW_BAY_DISTANCE,
        "tube": [
            (-9.1, 7.9, -52), (-9.2, 1.9, -67), (-9.2, -11.8, -73),
            (-9.2, -15.4, -85), (-7.6, -18.3, -97), (-1.5, -20.2, -108),
            (5.3, -21, -120), (11.3, -20.5, -132), dim.RING_GUIDE_TOP,
            dim.RING_HOLDER_TOP, dim.RING_HOLDER_BOTTOM,
        ],
    },
}  # fmt: skip

# Seconds and target of (little, ring): 0 is open, 1 is closed.
MOTION = [
    ("start", 0.5, (0, 0)),
    ("little finger alone", 2.0, (1, 0)),
    ("open", 2.0, (0, 0)),
    ("ring finger alone", 2.0, (0, 1)),
    ("open again", 2.0, (0, 0)),
    ("both", 2.0, (1, 1)),
    ("ring opens, little stays", 2.0, (1, 0)),
    ("end", 2.0, (0, 0)),
]
# The pull on the joints fades just before the tendon is at its shortest, so the
# spool stops a little earlier.
USED_TRAVEL = 0.97
MIN_CLOSED_SHARE = 0.8  # of the bend at which the tendon is at its shortest
MAX_CROSS_MOTION_DEG = 1.0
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


def bones(source, finger):
    """Bones of the finger from the knuckle to the tip, without its base."""
    shells = trimesh.load(source / f"{finger}_bones.stl").split(only_watertight=False)
    shells = [shell for shell in shells if len(shell.faces) > 4]
    return sorted(shells, key=lambda shell: shell.bounds[0][2])


def finger_xml(source, mesh_dir, finger, side):
    """Bodies, tendons and meshes of one finger."""
    text = side.text
    spec = FINGERS[finger]
    base, *moving = bones(source, finger)
    x = float(base.bounds[:, 0].mean())
    joints = []
    below_z = base.bounds[1][2]
    for bone, y in zip(moving, JOINT_Y):
        joints.append((x, y, (below_z + bone.bounds[0][2]) / 2))
        below_z = bone.bounds[1][2]

    bodies, assets, flexion, extension = "", "", [], []
    parent = (0, 0, 0)
    for i, (bone, joint, canal) in enumerate(zip(moving, joints, CANAL_ENDS)):
        name = f"{finger}{i}"
        bone.export(mesh_dir / f"{name}.stl")
        low, high = bone.bounds[0][2], bone.bounds[1][2]
        assets += f'<mesh name="{name}" file="{name}.stl" scale="{side.mesh_scale}"/>'
        # The tendon runs through two canals and is tied to the tip bone.
        heights = [low + canal[0]]
        if canal[1] is not None:
            heights.append(high + canal[1])
        sites = ""
        for k, z in enumerate(heights):
            for kind, y, path in (
                ("f", FLEXION_Y, flexion),
                ("e", EXTENSION_Y, extension),
            ):
                site = f"{name}{kind}{k}"
                position = np.subtract((x, y, z), joint)
                sites += f'<site name="{site}" pos="{text(position)}"/>'
                path.append(site)
        ends = [np.subtract((x, 0, z), joint) for z in (low + 6, high - 4)]
        bodies += f"""
        <body name="{name}" pos="{text(np.subtract(joint, parent))}">
          <joint name="{name}" axis="-1 0 0" range="0 {JOINT_LIMIT_DEG}"/>
          <geom type="mesh" mesh="{name}" pos="{text(np.negative(joint))}"
                rgba="{spec['colour']}" mass="0.005" contype="0" conaffinity="0"/>
          <geom name="{name}" type="capsule" size="{FINGER_RADIUS * MM}"
                fromto="{text(ends[0])} {text(ends[1])}" rgba="0.9 0.9 0.9 0.25"
                mass="0.005"/>{sites}"""
        parent = joint
    bodies += "</body>" * len(moving)

    knuckle_z = joints[0][2]
    fixed = {f"{finger}_e": (x, EXTENSION_Y, knuckle_z - 4)}
    fixed |= {f"{finger}_t{i}": point for i, point in enumerate(spec["tube"])}
    # Where the tendon meets its spool.
    spool = (dim.SPOOL_X + dim.FLEXION_GROOVE_RADIUS, dim.LITTLE_TENDON_START[1])
    fixed[f"{finger}_spool"] = (*spool, spec["spool_z"])
    sites = "".join(f'<site name="{n}" pos="{text(p)}"/>' for n, p in fixed.items())

    tube = [f"{finger}_t{i}" for i in range(len(spec["tube"]))]
    paths = {
        "flexion": [f"{finger}_spool", *reversed(tube), *flexion],
        "extension": [f"{finger}_e", *extension],
    }
    tendons = "".join(
        f'<spatial name="{finger}_{kind}" limited="true" range="0 1" width="0.0006"'
        f' rgba="{spec["colour"]}">'
        + "".join(f'<site site="{site}"/>' for site in path)
        + "</spatial>"
        for kind, path in paths.items()
    )
    spool_name = f"{finger}_spool"
    centre = (dim.SPOOL_X, 0, spec["spool_z"])
    assets += (
        f'<mesh name="{spool_name}" file="{spool_name}.stl" scale="{side.mesh_scale}"/>'
    )
    bodies += f"""
        <body name="{spool_name}" pos="{text(centre)}">
          <joint name="{spool_name}" axis="0 {side.sign} 0" range="-360 360"/>
          <geom type="mesh" mesh="{spool_name}" pos="{text(np.negative(centre))}"
                rgba="{spec['colour']}" mass="0.01" contype="0" conaffinity="0"/>
        </body>"""
    return assets, sites + bodies, tendons


def build_model(source, stl_dir, mesh_dir, side):
    mesh_dir.mkdir(parents=True, exist_ok=True)
    spools = spool_assemblies(source)
    parts = [finger_xml(source, mesh_dir, finger, side) for finger in FINGERS]
    for finger in FINGERS:
        save(spools[f"{finger} spool"], mesh_dir / f"{finger}_spool.stl")
    # The skeleton is the part to be printed, so it is not mirrored here.
    skeleton = trimesh.load(
        stl_dir / side.name / f"skeleton-6-servo-{side.name}.stl"
    )
    skeleton.export(mesh_dir / "skeleton.stl")
    assets, bodies, tendons = ("".join(group) for group in zip(*parts))
    xml = f"""
    <mujoco>
      <compiler angle="degree" meshdir="{mesh_dir}"/>
      <option timestep="0.001" gravity="0 0 0" integrator="implicitfast"/>
      <default>
        <joint limited="true" damping="0.002" armature="0.00001"/>
        <site size="0.0003" rgba="0 0 0 0"/>
        <tendon solreflimit="0.004 1"/>
      </default>
      <visual><global offwidth="960" offheight="960"/>
        <headlight ambient="0.45 0.45 0.45" diffuse="0.5 0.5 0.5"/></visual>
      <asset>{assets}
        <mesh name="skeleton" file="skeleton.stl" scale="{MM} {MM} {MM}"/>
        <texture type="skybox" builtin="flat" rgb1="1 1 1" width="8" height="8"/>
      </asset>
      <worldbody>
        <light pos="0.2 -0.5 0.4" dir="-0.3 0.8 -0.5" diffuse="0.4 0.4 0.4"/>
        <geom type="mesh" mesh="skeleton" rgba="0.6 0.62 0.66 1"
              contype="0" conaffinity="0"/>{bodies}
      </worldbody>
      <tendon>{tendons}</tendon>
    </mujoco>"""
    return mujoco.MjModel.from_xml_string(xml)


class Hand:
    """The two fingers with their spools, driven by the spool angles."""

    def __init__(self, model):
        self.model = model
        self.data = mujoco.MjData(model)
        mujoco.mj_forward(model, self.data)
        self.open_length = self.data.ten_length.copy()
        self.joints = {f: [model.joint(f"{f}{i}").id for i in range(3)] for f in FINGERS}
        self.closed_pose = {f: self.find_closed_pose(f) for f in FINGERS}
        self.closing_angle = {f: self.find_closing_angle(f) for f in FINGERS}

    def tendon_change(self, finger, kind, pose):
        """Change in tendon length from the open finger to a pose, in mm."""
        data = mujoco.MjData(self.model)
        data.qpos[self.joints[finger]] = np.radians(pose)
        mujoco.mj_forward(self.model, data)
        tendon = self.model.tendon(f"{finger}_{kind}").id
        return (data.ten_length[tendon] - self.open_length[tendon]) / MM

    def find_closed_pose(self, finger):
        """Joint angles at which the flexion tendon is at its shortest."""
        angles = range(JOINT_LIMIT_DEG + 1)
        return [
            min(angles, key=lambda a: self.tendon_change(finger, "flexion", a * unit))
            for unit in np.eye(3)
        ]

    def find_closing_angle(self, finger):
        """Spool angle that closes the finger."""
        pose = self.closed_pose[finger]
        travel = -self.tendon_change(finger, "flexion", pose) * USED_TRAVEL
        return travel / (dim.FLEXION_GROOVE_RADIUS + dim.TENDON_DIAMETER / 2)

    def extension_slack(self, finger):
        """Slack of the extension tendon when the finger is closed, in mm."""
        needed = self.tendon_change(finger, "extension", self.closed_pose[finger])
        radius = EXTENSION_SPOOL_RADIUS + dim.TENDON_DIAMETER / 2
        return radius * self.closing_angle[finger] - needed

    def set_spool(self, finger, share):
        angle = share * self.closing_angle[finger]
        half = dim.TENDON_DIAMETER / 2
        for kind, sign, radius in (
            ("flexion", -1, dim.FLEXION_GROOVE_RADIUS + half),
            ("extension", 1, EXTENSION_SPOOL_RADIUS + half),
        ):
            tendon = self.model.tendon(f"{finger}_{kind}").id
            length = self.open_length[tendon] + sign * angle * radius * MM
            self.model.tendon_range[tendon, 1] = length
        joint = self.model.joint(f"{finger}_spool").id
        self.data.qpos[joint] = angle
        self.data.qvel[joint] = 0

    def bend(self, finger):
        """Sum of the three joint angles in degrees."""
        return float(np.degrees(self.data.qpos[self.joints[finger]].sum()))


def run(hand, on_frame=None):
    """Play the motion and return the bend of both fingers after each step."""
    results, shares, contacts = [], np.zeros(2), 0
    steps_per_frame = round(1 / FRAMES_PER_SECOND / hand.model.opt.timestep)
    count = 0
    for name, duration, target in MOTION:
        steps = round(duration / hand.model.opt.timestep)
        start = shares.copy()
        swing = {finger: [math.inf, -math.inf] for finger in FINGERS}
        for step in range(steps):
            # Move for 70 % of the time, then hold.
            t = min(1.0, (step + 1) / (0.7 * steps))
            shares = start + (np.array(target) - start) * (1 - math.cos(math.pi * t)) / 2
            for finger, share in zip(FINGERS, shares):
                hand.set_spool(finger, share)
            mujoco.mj_step(hand.model, hand.data)
            contacts += hand.data.ncon
            for finger in FINGERS:
                low, high = swing[finger]
                bend = hand.bend(finger)
                swing[finger] = [min(low, bend), max(high, bend)]
            if on_frame and count % steps_per_frame == 0:
                on_frame(hand)
            count += 1
        results.append((name, tuple(start), target, swing, {f: hand.bend(f) for f in FINGERS}))
    return results, contacts


def record(video, side):
    """Return a frame callback that pipes two camera views to ffmpeg."""
    cameras = []
    for azimuth, elevation in ((60, -8), (205, -12)):
        if side.sign < 0:
            azimuth = 180 - azimuth
        camera = mujoco.MjvCamera()
        camera.lookat[:] = (-0.005 * side.sign, 0.005, -0.115)
        camera.distance, camera.azimuth, camera.elevation = 0.44, azimuth, elevation
        cameras.append(camera)
    state = {}

    def on_frame(hand):
        if not state:
            state["renderer"] = mujoco.Renderer(hand.model, 720, 540)
            state["ffmpeg"] = subprocess.Popen(
                ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo",
                 "-pix_fmt", "rgb24", "-s", "1080x720", "-r", str(FRAMES_PER_SECOND),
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


def main(source, stl_dir, side_name, video=None):
    source, stl_dir, side = Path(source), Path(stl_dir), Side(side_name)
    mesh_dir = source.resolve() / f"simulation-{side.name}"
    hand = Hand(build_model(source, stl_dir, mesh_dir, side))
    on_frame, close = record(video, side) if video else (None, None)
    results, contacts = run(hand, on_frame)
    if close:
        close()

    failures = []
    closed = {f: MIN_CLOSED_SHARE * sum(hand.closed_pose[f]) for f in FINGERS}
    for finger in FINGERS:
        angle = math.degrees(hand.closing_angle[finger])
        pose = ", ".join(str(a) for a in hand.closed_pose[finger])
        print(f"{finger}: tendon shortest at {pose} deg, spool turns {angle:.0f} deg,"
              f" extension slack {hand.extension_slack(finger):+.1f} mm")
    for name, start, target, swing, end in results:
        print(f"{name}: " + ", ".join(f"{f} {end[f]:.0f} deg" for f in FINGERS))
        for i, finger in enumerate(FINGERS):
            if target[i] == 1 and end[finger] < closed[finger]:
                failures.append(f"{name}: {finger} finger does not close")
            if target[i] == 0 and end[finger] > MAX_CROSS_MOTION_DEG:
                failures.append(f"{name}: {finger} finger does not open")
            low, high = swing[finger]
            if start[i] == target[i] and high - low > MAX_CROSS_MOTION_DEG:
                failures.append(f"{name}: {finger} finger moves by {high - low:.1f} deg")
    print(f"contacts between the fingers: {contacts}")
    if contacts:
        failures.append("the fingers touch each other")
    if failures:
        sys.exit("\n".join(failures))
    print("ok   each finger follows only its own servo")


if __name__ == "__main__":
    if len(sys.argv) not in (4, 5) or sys.argv[3] not in ("left", "right"):
        sys.exit(__doc__)
    main(*sys.argv[1:])
