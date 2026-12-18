"""
Load the Lhand meshes into Blender. All data is copied from the URDF; nothing is parsed.

Usage: Blender -> Scripting tab -> open this file -> set MESH_DIR -> Run Script.
"""

import os
import bpy
from mathutils import Euler, Matrix, Vector

MESH_DIR = "/home/stavros/SmolVLA/robot_simulations_envs/rewire_g1_ws/src/unitree_ros/robots/g1_description/meshes"   # folder containing left_base_link.STL etc.

# Optional joint angles in radians, keyed by CHILD link name. Unlisted = 0.
# Mimic links (thumb_3, thumb_4, *_2) follow their driver automatically.
JOINT_ANGLES = {
    # "left_index_1": 0.8,
    # "left_thumb_1": 0.6,
    # "left_thumb_2": 0.4,
}

# Colors from the URDF
BODY_COLOR = (0.792156862745098, 0.819607843137255, 0.933333333333333, 1.0)
SENSOR_COLOR = (0.411764705882353, 0.411764705882353, 0.411764705882353, 1.0)

# (child link, parent link, joint xyz, joint rpy, joint axis or None if fixed, mimic (driver link, multiplier) or None)
# Parents always come before their children.
LINKS = [
    ("left_base_link", "left_wrist_yaw_link", (0.0415, 0, 0), (3.1415926535, -1.5707963267, 0), None, None),
    ("left_palm_force_sensor", "left_base_link", (0.00036819, 0.012296, 0.1196), (1.5708, 0, 3.1416), None, None),

    # Thumb
    ("left_thumb_1", "left_base_link", (0.0269, 0.02101, 0.0689), (0, 0, 0), (0, 0, 1), None),
    ("left_thumb_2", "left_thumb_1", (0.0073431, 0.011232, 0.0052), (1.5708, 0, -2.8798), (0, 0, -1), None),
    ("left_thumb_force_sensor_1", "left_thumb_2", (-0.0087121, 0.026305, -0.0089605), (1.2213, -1.5708, -3.14), None, None),
    ("left_thumb_3", "left_thumb_2", (-0.031403, 0.021069, -0.001299), (0, 0, 0), (0, 0, -1), ("left_thumb_2", 0.8024)),
    ("left_thumb_force_sensor_2", "left_thumb_3", (-0.011771, 0.01699, -0.0077514), (-1.8405, -1.5705, 0), None, None),
    ("left_thumb_4", "left_thumb_3", (-0.021903, 0.012816, -0.0003), (0, 0, 0), (0, 0, -1), ("left_thumb_3", 0.9487)),
    ("left_thumb_force_sensor_3", "left_thumb_4", (-0.014598, 0.014721, -0.0073103), (0.18602, -1.5708, -2.2971), None, None),
    ("left_thumb_force_sensor_4", "left_thumb_4", (-0.028987, 0.017301, -0.0073513), (2.0775, 1.5708, -2.12), None, None),

    # Index
    ("left_index_1", "left_base_link", (0.038679, 0.00056467, 0.1564), (1.5359, 0, -1.5708), (0, 0, 1), None),
    ("left_index_force_sensor_1", "left_index_1", (-0.012046, 0.019649, 0.006651), (1.5708, -1.5351, -1.7829), None, None),
    ("left_index_2", "left_index_1", (-0.0034259, 0.032596, 0.00055), (0, 0, 0), (0, 0, 1), ("left_index_1", 1.0843)),
    ("left_index_force_sensor_2", "left_index_2", (-0.0081655, 0.037446, 0.0060795), (1.5708, -1.5337, -1.222), None, None),
    ("left_index_force_sensor_3", "left_index_2", (-0.0086237, 0.052572, 0.0060954), (1.5708, -1.5252, -2.2692), None, None),

    # Middle
    ("left_middle_1", "left_base_link", (0.0171, 0.00056467, 0.157), (1.5708, 0, -1.5708), (0, 0, 1), None),
    ("left_middle_force_sensor_1", "left_middle_1", (-0.012046, 0.019649, 0.006651), (0.73473, -1.5708, -0.94682), None, None),
    ("left_middle_2", "left_middle_1", (-0.0034259, 0.032596, 0.00055), (0, 0, 0), (0, 0, 1), ("left_middle_1", 1.0843)),
    ("left_middle_force_sensor_2", "left_middle_2", (-0.009086, 0.040962, 0.0061003), (1.8942, -1.5708, -1.5214), None, None),
    ("left_middle_force_sensor_3", "left_middle_2", (-0.0098294, 0.056051, 0.0061006), (0.84662, -1.5708, -1.521), None, None),

    # Ring
    ("left_ring_1", "left_base_link", (-0.0045302, 0.00056467, 0.15683), (1.6232, 0, -1.5708), (0, 0, 1), None),
    ("left_ring_force_sensor_1", "left_ring_1", (-0.012046, 0.019649, 0.006651), (-1.5708, -1.5172, 1.3587), None, None),
    ("left_ring_2", "left_ring_1", (-0.0034259, 0.032596, 0.00055), (0, 0, 0), (0, 0, 1), ("left_ring_1", 1.0843)),
    ("left_ring_force_sensor_2", "left_ring_2", (-0.0081655, 0.037446, 0.0060795), (-1.5708, -1.5151, 1.9196), None, None),
    ("left_ring_force_sensor_3", "left_ring_2", (-0.0086237, 0.052572, 0.0060954), (-1.5708, -1.5025, 0.87237), None, None),

    # Little
    ("left_little_1", "left_base_link", (-0.025916, 0.00056467, 0.15365), (1.6755, 0, -1.5708), (0, 0, 1), None),
    ("left_little_force_sensor_1", "left_little_1", (-0.012046, 0.019649, 0.006651), (-1.5708, -1.4637, 1.3587), None, None),
    ("left_little_2", "left_little_1", (-0.0034259, 0.032596, 0.00055), (0, 0, 0), (0, 0, 1), ("left_little_1", 1.0843)),
    ("left_little_force_sensor_2", "left_little_2", (-0.0064514, 0.027683, 0.0061172), (-1.5708, -1.4597, 1.9127), None, None),
    ("left_little_force_sensor_3", "left_little_2", (-0.0063973, 0.042707, 0.0061154), (-1.5708, -1.4336, 0.86551), None, None),
]


def import_stl(path):
    before = set(bpy.data.objects)
    try:
        bpy.ops.wm.stl_import(filepath=path)      # Blender 3.6+
    except (AttributeError, RuntimeError):
        bpy.ops.import_mesh.stl(filepath=path)    # older Blender
    new = [o for o in bpy.data.objects if o not in before]
    return new[0] if new else None


def get_material(name, rgba):
    mat = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    mat.diffuse_color = rgba
    if not mat.use_nodes:
        mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf:
        bsdf.inputs["Base Color"].default_value = rgba
    return mat


def angle_of(link, mimic):
    if mimic:
        driver, multiplier = mimic
        driver_mimic = next(row[5] for row in LINKS if row[0] == driver)
        return multiplier * angle_of(driver, driver_mimic)
    return JOINT_ANGLES.get(link, 0.0)


def main():
    collection = bpy.data.collections.new("Lhand")
    bpy.context.scene.collection.children.link(collection)

    body_mat = get_material("Lhand_body", BODY_COLOR)
    sensor_mat = get_material("Lhand_sensor", SENSOR_COLOR)

    # Root link has no mesh: use an Empty
    root = bpy.data.objects.new("left_wrist_yaw_link", None)
    root.empty_display_type = "ARROWS"
    root.empty_display_size = 0.02
    collection.objects.link(root)
    objects = {"left_wrist_yaw_link": root}

    for link, parent, xyz, rpy, axis, mimic in LINKS:
        path = os.path.join(MESH_DIR, link + ".STL")
        obj = import_stl(path)
        if obj is None:
            print("Could not import", path)
            continue

        for c in list(obj.users_collection):
            c.objects.unlink(obj)
        collection.objects.link(obj)
        obj.name = link

        obj.data.materials.clear()
        obj.data.materials.append(sensor_mat if "sensor" in link else body_mat)

        # Joint transform: origin (xyz, rpy) then rotation about the joint axis
        local = Matrix.Translation(Vector(xyz)) @ Euler(rpy, "XYZ").to_matrix().to_4x4()
        if axis:
            local = local @ Matrix.Rotation(angle_of(link, mimic), 4, Vector(axis))

        obj.parent = objects[parent]
        obj.matrix_parent_inverse = Matrix.Identity(4)
        obj.matrix_basis = local
        objects[link] = obj

    print("Loaded", len(objects) - 1, "meshes")


main()