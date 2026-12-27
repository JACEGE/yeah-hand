"""Small helpers around manifold3d, shared by build.py and check.py."""
import numpy as np
import trimesh
from manifold3d import Manifold, Mesh, OpType

# The boolean modifiers of the original leave a few zero-volume shells behind.
MIN_SHELL_VOLUME = 0.01  # mm3


def load(path):
    """Load an STL as one solid, closing open shells and dropping empty ones."""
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
    return union(shells)


def save(solid, path):
    mesh = solid.to_mesh()
    trimesh.Trimesh(mesh.vert_properties[:, :3], mesh.tri_verts).export(path)


def union(solids):
    return Manifold.batch_boolean(solids, OpType.Add)


def above(solid, z):
    return solid.trim_by_plane((0, 0, 1), z)


def below(solid, z):
    return solid.trim_by_plane((0, 0, -1), -z)


def between(solid, z_min, z_max):
    return below(above(solid, z_min), z_max)


def down(solid, distance):
    return solid.translate((0, 0, -distance))


def extrude_section(solid, z_section, z_min, z_max):
    """Extrude the cross-section at z_section from z_min to z_max."""
    section = solid.slice(z_section)
    return section.extrude(z_max - z_min).translate((0, 0, z_min))
