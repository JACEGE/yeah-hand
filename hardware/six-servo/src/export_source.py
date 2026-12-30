"""Export the parts needed by the other scripts from the original Blender file.

Usage: python export_source.py "Rebelia - Hierarchic.blend" OUT_DIR

The STL files are written in millimetres, in the coordinates of the
original model (z points to the fingers, -y to the back of the hand).
"""
import sys
from pathlib import Path

import bpy
import numpy as np
import trimesh

MM_PER_M = 1000

# file name -> (Blender object, modifiers to switch off)
# The material divider only splits the cover for two-colour printing. The board
# and cable holders are exported separately, so that the shell stays a closed
# solid.
PARTS = {
    "skeleton": ("Skeleton", ()),
    "cover_back": ("Cover Down V2 - Back", ("Boolean - 3DP Material Divider",)),
    "cover_front": (
        "Cover Down V2 - Front",
        (
            "Boolean - PCB Holder",
            "Boolean - Cable Holder",
            "Boolean - 3DP Material Divider",
        ),
    ),
    "cover_upper_back": ("Hand Back Cover - Safety", ()),
    "board_holder": ("PCB Holder V2 - Cutted", ()),
    "cable_holder": ("Cable Holder", ()),
    "tube_holders": ("PTFE Pipe Holders", ()),
    "tube_passages": ("PTFE Pipe Holder Tendon Passages", ()),
    "tubes": ("Flexion Tendon PTFE pipes", ()),
    "spool_ring": ("Spool Works -nn", ()),
    "spool_upper": ("Spool Works -nn.001", ()),
    "spool_lower": ("Spool Works -nn.002", ()),
    "flexion_spools": ("Tendons", ()),
    "little_bones": ("Little Rigid V6.001", ()),
    "ring_bones": ("Ring Rigid V6.001", ()),
    "middle_bones": ("Middle Rigid V6.002", ()),
    "index_bones": ("02 Rigid V6", ()),
    "thumb_bones": ("ThumbUpper - RigidMods V3 - (3DP)", ()),
    "thumb_base": ("Separate - Base", ()),
    "thumb_connector": ("Separate - Connector", ()),
    "thumb_flex": ("ThumbUpper - FlexMods (3DP)", ()),
    "palm": ("Palm V2 - S1 - Safety", ()),
}


def to_trimesh(name, disabled_modifiers):
    obj = bpy.data.objects[name]
    for modifier in disabled_modifiers:
        obj.modifiers[modifier].show_viewport = False
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    mesh = evaluated.to_mesh()
    mesh.calc_loop_triangles()
    vertices = np.array([obj.matrix_world @ v.co for v in mesh.vertices])
    faces = np.array([t.vertices for t in mesh.loop_triangles])
    evaluated.to_mesh_clear()
    return trimesh.Trimesh(vertices * MM_PER_M, faces)


def main(blend_file, out_dir):
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.open_mainfile(filepath=blend_file, load_ui=False, use_scripts=False)
    for part, (name, disabled_modifiers) in PARTS.items():
        to_trimesh(name, disabled_modifiers).export(out_dir / f"{part}.stl")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
