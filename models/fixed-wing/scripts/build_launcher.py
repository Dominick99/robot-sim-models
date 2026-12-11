"""Parametric Blender script to generate the pneumatic catapult launcher for the fixed-wing UAV.

Builds matching black & dark-grey launcher components:
  - launcher_rail.obj    : Main pneumatic launch tube, guide track, rear foot, front bumper (rail_frame coords)
  - launcher_bipod.obj   : Carbon-fiber front A-frame tripod/bipod support legs (world coords)
  - launcher_shuttle.obj : Sliding launch carriage with V-cradle, pusher block, and wing outrigger arms (shuttle coords)
  - launcher_pads.obj    : Rubber/foam wing-support pads and front bumper cushion (shuttle coords)

Run headlessly with Blender 5.x:
    blender --background --python models/fixed-wing/scripts/build_launcher.py
"""

from __future__ import annotations

import math
import os
import sys
import bpy
from mathutils import Vector, Euler


# ---------------------------------------------------------------------------
# Paths
# ---------------------------------------------------------------------------
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
MODEL_DIR = os.path.dirname(SCRIPT_DIR)
ASSETS_DIR = os.path.join(MODEL_DIR, "assets")
BLEND_PATH = os.path.join(MODEL_DIR, "launcher.blend")

RENDER_DIR = None
if "--" in sys.argv:
    extra = sys.argv[sys.argv.index("--") + 1 :]
    if "--render-dir" in extra:
        idx = extra.index("--render-dir")
        if idx + 1 < len(extra):
            RENDER_DIR = extra[idx + 1]


# ---------------------------------------------------------------------------
# Launcher Geometry Constants (must match launch_scene.xml!)
# ---------------------------------------------------------------------------
RAIL_PITCH_DEG = 16.0
RAIL_ORIGIN_Z = 0.45        # World Z of rail_frame origin
RAIL_X_MIN = -1.50          # Rear end of rail in rail_frame (touches ground)
RAIL_X_MAX = 1.30           # Front end of rail in rail_frame
RAIL_RADIUS = 0.036         # Main pneumatic tube radius

BIPOD_RAIL_X = 0.78         # Where bipod clamps onto the rail (in rail_frame)
BIPOD_FOOT_SPREAD_Y = 0.38  # Half-width between left/right feet on ground
BIPOD_FOOT_OFFSET_X = 0.08  # Forward/back stagger

SHUTTLE_X_INIT = -0.75      # Cocked position in rail_frame (for preview alignment)
OUTRIGGER_HALF_Y = 0.42     # Lateral carbon wing-support arms half-span


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
def clear_scene() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)


def set_smooth(obj: bpy.types.Object) -> None:
    mesh = obj.data
    if len(mesh.polygons) > 0:
        mesh.polygons.foreach_set("use_smooth", [True] * len(mesh.polygons))
    mesh.update()


def make_material(name: str, rgba: tuple[float, float, float, float],
                  roughness: float = 0.5, metallic: float = 0.0) -> bpy.types.Material:
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf is not None:
        bsdf.inputs["Base Color"].default_value = rgba
        bsdf.inputs["Roughness"].default_value = roughness
        bsdf.inputs["Metallic"].default_value = metallic
    return mat


def assign_material(obj: bpy.types.Object, mat: bpy.types.Material) -> None:
    if len(obj.data.materials) == 0:
        obj.data.materials.append(mat)
    else:
        obj.data.materials[0] = mat


def join_objects(objs: list[bpy.types.Object], name: str) -> bpy.types.Object:
    bpy.ops.object.select_all(action="DESELECT")
    for o in objs:
        o.select_set(True)
    bpy.context.view_layer.objects.active = objs[0]
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    bpy.ops.object.join()
    objs[0].name = name
    return objs[0]


def add_cylinder_between(p0: Vector, p1: Vector, radius: float,
                         vertices: int = 20, name: str = "cyl") -> bpy.types.Object:
    diff = p1 - p0
    length = diff.length
    mid = 0.5 * (p0 + p1)
    bpy.ops.mesh.primitive_cylinder_add(
        vertices=vertices, radius=radius, depth=length, location=mid
    )
    obj = bpy.context.active_object
    obj.name = name
    obj.rotation_euler = diff.to_track_quat("Z", "Y").to_euler()
    set_smooth(obj)
    return obj


def add_box(center: tuple[float, float, float], size: tuple[float, float, float],
            rot_deg: tuple[float, float, float] = (0.0, 0.0, 0.0),
            name: str = "box") -> bpy.types.Object:
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=center)
    obj = bpy.context.active_object
    obj.name = name
    obj.scale = size
    obj.rotation_euler = Euler(tuple(math.radians(a) for a in rot_deg), "XYZ")
    bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)
    return obj


def rail_to_world(lx: float, ly: float, lz: float) -> Vector:
    th = math.radians(RAIL_PITCH_DEG)
    ct, st = math.cos(th), math.sin(th)
    wx = lx * ct - lz * st
    wz = RAIL_ORIGIN_Z + lx * st + lz * ct
    return Vector((wx, ly, wz))


# ---------------------------------------------------------------------------
# Part 1: Main Pneumatic Launch Rail (in rail_frame local coords)
# ---------------------------------------------------------------------------
def build_rail() -> bpy.types.Object:
    parts = []
    rail_len = RAIL_X_MAX - RAIL_X_MIN
    rail_mid_x = 0.5 * (RAIL_X_MIN + RAIL_X_MAX)

    # Main pneumatic cylinder tube
    bpy.ops.mesh.primitive_cylinder_add(
        vertices=32, radius=RAIL_RADIUS, depth=rail_len,
        location=(rail_mid_x, 0.0, 0.0),
        rotation=(0.0, math.radians(90.0), 0.0),
    )
    tube = bpy.context.active_object
    set_smooth(tube)
    parts.append(tube)

    # Top guide track / flat launch trough along the top of the tube
    parts.append(add_box(
        center=(rail_mid_x, 0.0, RAIL_RADIUS + 0.005),
        size=(rail_len - 0.04, 0.044, 0.014),
        name="rail_track",
    ))

    # Rear pressure cap & ground anchor foot
    bpy.ops.mesh.primitive_cylinder_add(
        vertices=28, radius=RAIL_RADIUS + 0.006, depth=0.055,
        location=(RAIL_X_MIN - 0.02, 0.0, 0.0),
        rotation=(0.0, math.radians(90.0), 0.0),
    )
    cap_rear = bpy.context.active_object
    set_smooth(cap_rear)
    parts.append(cap_rear)

    # Rear angled ground foot pad
    parts.append(add_box(
        center=(RAIL_X_MIN - 0.03, 0.0, -0.025),
        size=(0.11, 0.14, 0.018),
        rot_deg=(0.0, RAIL_PITCH_DEG, 0.0),
        name="rear_foot",
    ))

    # Front muzzle / bumper bracket + bungee pulley housing (as in image 2)
    parts.append(add_box(
        center=(RAIL_X_MAX + 0.015, 0.0, 0.008),
        size=(0.055, 0.088, 0.095),
        name="front_muzzle",
    ))
    # Front upright stop bumper plate
    parts.append(add_box(
        center=(RAIL_X_MAX - 0.02, 0.0, 0.062),
        size=(0.024, 0.075, 0.055),
        name="front_stop",
    ))

    # Clamp collar rings along the tube (visual detail matching reference)
    for cx in (-0.95, -0.25, 0.45, BIPOD_RAIL_X):
        bpy.ops.mesh.primitive_cylinder_add(
            vertices=28, radius=RAIL_RADIUS + 0.005, depth=0.038,
            location=(cx, 0.0, 0.0),
            rotation=(0.0, math.radians(90.0), 0.0),
        )
        collar = bpy.context.active_object
        set_smooth(collar)
        parts.append(collar)

    return join_objects(parts, "launcher_rail")


# ---------------------------------------------------------------------------
# Part 2: Front Carbon Bipod / Tripod Support (in world coords)
# ---------------------------------------------------------------------------
def build_bipod() -> bpy.types.Object:
    parts = []
    pivot = rail_to_world(BIPOD_RAIL_X, 0.0, -RAIL_RADIUS - 0.012)

    # Pivot yoke block under the rail
    parts.append(add_box(
        center=(pivot.x, 0.0, pivot.z),
        size=(0.085, 0.10, 0.055),
        name="bipod_yoke",
    ))

    # Left and right splayed carbon legs down to ground (z = 0)
    for side in (+1.0, -1.0):
        top_pt = Vector((pivot.x, side * 0.042, pivot.z - 0.015))
        bot_pt = Vector((pivot.x + BIPOD_FOOT_OFFSET_X, side * BIPOD_FOOT_SPREAD_Y, 0.012))
        mid_pt = top_pt.lerp(bot_pt, 0.68)

        # Upper thicker carbon tube + lower telescoping tube
        parts.append(add_cylinder_between(top_pt, mid_pt, radius=0.016, name=f"leg_up_{side}"))
        parts.append(add_cylinder_between(mid_pt, bot_pt, radius=0.012, name=f"leg_lo_{side}"))

        # Leg clamp lock collar
        parts.append(add_cylinder_between(
            top_pt.lerp(bot_pt, 0.64), top_pt.lerp(bot_pt, 0.72),
            radius=0.020, name=f"leg_collar_{side}",
        ))

        # Ground foot pad
        parts.append(add_box(
            center=(bot_pt.x, bot_pt.y, 0.010),
            size=(0.065, 0.055, 0.020),
            name=f"foot_{side}",
        ))

    # Cross-brace between the two legs for stiffness
    brace_l = Vector((pivot.x, 0.042, pivot.z - 0.015)).lerp(
        Vector((pivot.x + BIPOD_FOOT_OFFSET_X, BIPOD_FOOT_SPREAD_Y, 0.012)), 0.45
    )
    brace_r = Vector((pivot.x, -0.042, pivot.z - 0.015)).lerp(
        Vector((pivot.x + BIPOD_FOOT_OFFSET_X, -BIPOD_FOOT_SPREAD_Y, 0.012)), 0.45
    )
    parts.append(add_cylinder_between(brace_l, brace_r, radius=0.008, name="bipod_brace"))

    return join_objects(parts, "launcher_bipod")


# ---------------------------------------------------------------------------
# Part 3 & 4: Sliding Launch Shuttle + Wing Pads (in shuttle local coords)
# Origin (0, 0, 0) sits on the rail centerline; drone center is at (0, 0, +0.118).
# ---------------------------------------------------------------------------
def build_shuttle_and_pads() -> tuple[bpy.types.Object, bpy.types.Object]:
    shuttle_parts = []
    pad_parts = []

    # Sliding sleeve wrapping the main rail
    bpy.ops.mesh.primitive_cylinder_add(
        vertices=28, radius=RAIL_RADIUS + 0.009, depth=0.26,
        location=(0.0, 0.0, 0.0),
        rotation=(0.0, math.radians(90.0), 0.0),
    )
    sleeve = bpy.context.active_object
    set_smooth(sleeve)
    shuttle_parts.append(sleeve)

    # Top carriage deck under fuselage belly
    shuttle_parts.append(add_box(
        center=(-0.02, 0.0, RAIL_RADIUS + 0.016),
        size=(0.28, 0.095, 0.020),
        name="shuttle_deck",
    ))

    # Low-profile V-cradle side cheeks hugging fuselage belly
    for side in (+1.0, -1.0):
        shuttle_parts.append(add_box(
            center=(-0.02, side * 0.052, RAIL_RADIUS + 0.036),
            size=(0.24, 0.012, 0.032),
            rot_deg=(side * -24.0, 0.0, 0.0),
            name=f"cradle_side_{side}",
        ))

    # Rear pusher block engaging the drone's belly launch lug
    shuttle_parts.append(add_box(
        center=(-0.135, 0.0, RAIL_RADIUS + 0.036),
        size=(0.028, 0.068, 0.042),
        name="pusher_block",
    ))

    # Lateral carbon outrigger cross-bar (visible in both reference images!)
    outrigger_x = -0.02
    outrigger_z = RAIL_RADIUS + 0.016
    shuttle_parts.append(add_cylinder_between(
        Vector((outrigger_x, -OUTRIGGER_HALF_Y, outrigger_z)),
        Vector((outrigger_x, +OUTRIGGER_HALF_Y, outrigger_z)),
        radius=0.011, name="outrigger_bar",
    ))

    # Angled wing-support struts rising from outrigger tips to underside of main wing
    # Drone origin is at shuttle z=+0.118, wing root z=+0.036 -> wing underside ~ z=+0.146 at y=±0.42
    for side in (+1.0, -1.0):
        elbow = Vector((outrigger_x, side * OUTRIGGER_HALF_Y, outrigger_z))
        # Clamp knuckle at outrigger end
        shuttle_parts.append(add_box(
            center=(elbow.x, elbow.y, elbow.z),
            size=(0.034, 0.032, 0.034),
            name=f"outrigger_knuckle_{side}",
        ))
        # Upright angled strut up to wing underside
        top_strut = Vector((0.02, side * (OUTRIGGER_HALF_Y - 0.03), 0.142))
        shuttle_parts.append(add_cylinder_between(
            elbow, top_strut, radius=0.009, name=f"wing_strut_{side}"
        ))
        # Soft foam/rubber wing-support saddle pad (dark grey accent)
        pad_parts.append(add_box(
            center=(top_strut.x, top_strut.y, top_strut.z + 0.006),
            size=(0.095, 0.042, 0.016),
            name=f"wing_pad_{side}",
        ))

    # Front rubber cushion on pusher block
    pad_parts.append(add_box(
        center=(-0.118, 0.0, RAIL_RADIUS + 0.036),
        size=(0.008, 0.064, 0.038),
        name="pusher_pad",
    ))

    return join_objects(shuttle_parts, "launcher_shuttle"), join_objects(pad_parts, "launcher_pads")


# ---------------------------------------------------------------------------
# Export & Combined Preview Render
# ---------------------------------------------------------------------------
def export_obj(obj: bpy.types.Object, filepath: str) -> None:
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.wm.obj_export(
        filepath=filepath,
        export_selected_objects=True,
        export_materials=False,
        export_normals=True,
        export_uv=False,
        forward_axis="Y",
        up_axis="Z",
    )


def render_combined_preview(render_dir: str, rail: bpy.types.Object,
                            bipod: bpy.types.Object, shuttle: bpy.types.Object,
                            pads: bpy.types.Object) -> None:
    """Position launcher parts in world space, import the drone meshes, and render 2 preview angles."""
    os.makedirs(render_dir, exist_ok=True)

    # Place rail & shuttle in world space for the preview render only
    pitch_rad = math.radians(-RAIL_PITCH_DEG)
    rail.location = Vector((0.0, 0.0, RAIL_ORIGIN_Z))
    rail.rotation_euler = Euler((0.0, pitch_rad, 0.0), "XYZ")

    shuttle_world = rail_to_world(SHUTTLE_X_INIT, 0.0, 0.0)
    for o in (shuttle, pads):
        o.location = shuttle_world
        o.rotation_euler = Euler((0.0, pitch_rad, 0.0), "XYZ")

    # Import the drone visual meshes positioned on the cocked shuttle
    drone_world = rail_to_world(SHUTTLE_X_INIT, 0.0, 0.118)
    mat_black = make_material("DroneBlack", (0.008, 0.009, 0.011, 1.0), roughness=0.58, metallic=0.05)
    mat_dgrey = make_material("DroneGrey", (0.032, 0.035, 0.040, 1.0), roughness=0.44, metallic=0.15)

    for mesh_name, mat in (
        ("fuselage", mat_black),
        ("nose_cap", mat_dgrey),
        ("main_wing", mat_black),
        ("horizontal_tail", mat_black),
        ("vertical_tail", mat_black),
        ("control_accents", mat_dgrey),
        ("motor_hub", mat_dgrey),
        ("propeller", mat_dgrey),
    ):
        obj_path = os.path.join(ASSETS_DIR, f"{mesh_name}.obj")
        if os.path.isfile(obj_path):
            bpy.ops.wm.obj_import(filepath=obj_path, forward_axis="Y", up_axis="Z")
            imported = bpy.context.selected_objects[0]
            imported.location = drone_world
            imported.rotation_euler = Euler((0.0, pitch_rad, 0.0), "XYZ")
            assign_material(imported, mat)

    # Ground plane
    bpy.ops.mesh.primitive_plane_add(size=10.0, location=(0.0, 0.0, 0.0))
    ground = bpy.context.active_object
    assign_material(ground, make_material("Ground", (0.28, 0.30, 0.33, 1.0), roughness=0.85))

    scene = bpy.context.scene
    scene.render.engine = "BLENDER_EEVEE"
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 720
    scene.render.image_settings.file_format = "PNG"

    world = bpy.data.worlds.new("LauncherPreviewWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    if bg is not None:
        bg.inputs["Color"].default_value = (0.62, 0.66, 0.72, 1.0)
        bg.inputs["Strength"].default_value = 0.85

    def add_light(name: str, loc: tuple[float, float, float], energy: float, size: float = 3.0):
        ldata = bpy.data.lights.new(name=name, type="AREA")
        ldata.energy = energy
        ldata.size = size
        lobj = bpy.data.objects.new(name=name, object_data=ldata)
        bpy.context.collection.objects.link(lobj)
        lobj.location = Vector(loc)
        lobj.rotation_euler = (Vector((0.0, 0.0, 0.5)) - lobj.location).to_track_quat("-Z", "Y").to_euler()

    add_light("Key", (2.2, -2.8, 3.0), 320.0, 3.0)
    add_light("Fill", (-2.2, 2.5, 2.0), 140.0, 3.5)

    cam_data = bpy.data.cameras.new("Cam")
    cam_data.lens = 42.0
    cam_obj = bpy.data.objects.new("Cam", cam_data)
    bpy.context.collection.objects.link(cam_obj)
    scene.camera = cam_obj

    views = [
        ("launcher_side34.png", (1.6, -2.5, 1.05), (-0.15, 0.0, 0.45)),
        ("launcher_rear34.png", (-2.6, -1.35, 1.25), (-0.20, 0.0, 0.45)),
    ]
    for fname, loc, target in views:
        cam_obj.location = Vector(loc)
        cam_obj.rotation_euler = (Vector(target) - cam_obj.location).to_track_quat("-Z", "Y").to_euler()
        scene.render.filepath = os.path.join(render_dir, fname)
        bpy.ops.render.render(write_still=True)


def main() -> None:
    clear_scene()
    os.makedirs(ASSETS_DIR, exist_ok=True)

    mat_rail = make_material("RailDarkGrey", (0.045, 0.048, 0.055, 1.0), roughness=0.45, metallic=0.25)
    mat_carbon = make_material("CarbonBlack", (0.012, 0.013, 0.015, 1.0), roughness=0.38, metallic=0.15)
    mat_pad = make_material("FoamPad", (0.025, 0.027, 0.030, 1.0), roughness=0.82, metallic=0.0)

    rail = build_rail()
    bipod = build_bipod()
    shuttle, pads = build_shuttle_and_pads()

    assign_material(rail, mat_rail)
    assign_material(bipod, mat_carbon)
    assign_material(shuttle, mat_carbon)
    assign_material(pads, mat_pad)

    # Export each part in its own local frame for MuJoCo
    for obj in (rail, bipod, shuttle, pads):
        out_path = os.path.join(ASSETS_DIR, f"{obj.name}.obj")
        export_obj(obj, out_path)
        print(f"Exported {out_path}")

    bpy.ops.wm.save_as_mainfile(filepath=BLEND_PATH)
    print(f"Saved Blender file: {BLEND_PATH}")

    if RENDER_DIR:
        render_combined_preview(RENDER_DIR, rail, bipod, shuttle, pads)
        print(f"Rendered launcher previews to: {RENDER_DIR}")


if __name__ == "__main__":
    main()
