"""Small helpers around manifold3d, shared by build.py and check.py."""
import numpy as np
import trimesh
from manifold3d import Manifold, Mesh, OpType

# The boolean modifiers of the original leave a few zero-volume shells behind.
MIN_SHELL_VOLUME = 0.01  # mm3


def load_shells(path):
    """Load an STL as a list of solids.

    Open shells are closed and empty ones are dropped.
    """
    shells = []
    for shell in trimesh.load(path).split(only_watertight=False):
        if not shell.is_watertight:
            caps = trimesh.repair.stitch(shell)
            shell = trimesh.Trimesh(shell.vertices, np.vstack([shell.faces, caps]))
        if abs(shell.volume) < MIN_SHELL_VOLUME:
            continue
        trimesh.repair.fix_normals(shell)
        solid = Manifold(
            Mesh(shell.vertices.astype(np.float32), shell.faces.astype(np.uint32))
        )
        shells.append(solid)
    return shells


def load(path):
    """Load an STL as one solid."""
    return union(load_shells(path))


def save(solid, path):
    mesh = solid.to_mesh()
    trimesh.Trimesh(mesh.vert_properties[:, :3], mesh.tri_verts).export(path)


def union(solids):
    return Manifold.batch_boolean(solids, OpType.Add)


def contains(solid, point):
    """Whether the bounding box of the solid contains the point."""
    box = solid.bounding_box()
    return all(box[i] <= point[i] <= box[i + 3] for i in range(3))


def rod(start, end, diameter):
    """Round rod between two points."""
    radius = diameter / 2
    ball = Manifold.sphere(radius, 48)
    return Manifold.batch_hull([ball.translate(start), ball.translate(end)])


def above(solid, z):
    return solid.trim_by_plane((0, 0, 1), z)


def below(solid, z):
    return solid.trim_by_plane((0, 0, -1), -z)


def between(solid, z_min, z_max):
    return below(above(solid, z_min), z_max)


def down(solid, distance):
    return solid.translate((0, 0, -distance))


def mirror_side(solid):
    """Turn a part of the left hand into one of the right hand, or back."""
    return solid.mirror((1, 0, 0))


def extrude_section(solid, z_section, z_min, z_max):
    """Extrude the cross-section at z_section from z_min to z_max."""
    section = solid.slice(z_section)
    return section.extrude(z_max - z_min).translate((0, 0, z_min))
