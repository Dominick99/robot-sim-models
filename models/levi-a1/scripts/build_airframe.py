"""Parametric Blender script to generate the LEVI-A1 fixed-wing UAV airframe and MuJoCo meshes.

Coordinate convention (matches MuJoCo directly):
    +X : Nose (forward)
    +Y : Left wing (port)
    +Z : Up

Run headlessly with Blender 5.x:
    blender --background --python models/levi-a1/scripts/build_airframe.py
"""

from __future__ import annotations

import math
import os
import sys
import bpy
import bmesh
import numpy as np
from mathutils import Vector, Matrix


# ---------------------------------------------------------------------------
# Paths
# ---------------------------------------------------------------------------
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
MODEL_DIR = os.path.dirname(SCRIPT_DIR)
ASSETS_DIR = os.path.join(MODEL_DIR, "assets")
BLEND_PATH = os.path.join(MODEL_DIR, "levi_a1.blend")

# Optional render output dir passed via `-- --render-dir <path>`
RENDER_DIR = None
if "--" in sys.argv:
    extra = sys.argv[sys.argv.index("--") + 1 :]
    if "--render-dir" in extra:
        idx = extra.index("--render-dir")
        if idx + 1 < len(extra):
            RENDER_DIR = extra[idx + 1]


# ---------------------------------------------------------------------------
# Airframe Dimensions (meters)
# Reference proportions: sleek pusher UAV (~1.60 m span, ~1.28 m length)
# Origin (0, 0, 0) is near the fuselage center / CG region.
# ---------------------------------------------------------------------------
FUSE_X_NOSE = 0.64          # Nose tip (+X)
FUSE_X_NOSE_CAP = 0.555     # Split between nose cap and main fuselage
FUSE_X_TAIL = -0.64         # Rear motor firewall (-X)

WING_SPAN = 1.64            # Total wingspan (tip to tip)
WING_HALF_SPAN = WING_SPAN / 2.0
WING_ROOT_X_LE = 0.14       # Leading edge at centerline
WING_ROOT_CHORD = 0.255     # Root chord
WING_TIP_CHORD = 0.105      # Tip chord (before rounded tip)
WING_SWEEP_LE = 0.105       # Leading-edge sweepback from root to tip
WING_Z_ROOT = 0.036         # Shoulder-mounted on upper fuselage
WING_DIHEDRAL_DEG = 1.5     # Subtle dihedral
WING_INCIDENCE_DEG = 1.5    # Slight positive angle of incidence

HTAIL_SPAN = 0.44
HTAIL_HALF_SPAN = HTAIL_SPAN / 2.0
HTAIL_ROOT_X_LE = -0.455
HTAIL_ROOT_CHORD = 0.145
HTAIL_TIP_CHORD = 0.085
HTAIL_SWEEP_LE = 0.050
HTAIL_Z = -0.008            # Low-mounted at tailcone

VTAIL_HEIGHT = 0.185
VTAIL_ROOT_X_LE = -0.425
VTAIL_ROOT_CHORD = 0.185
VTAIL_TIP_CHORD = 0.105
VTAIL_SWEEP_LE = 0.068
VTAIL_Z_ROOT = 0.012

PROP_X = -0.672             # Rear pusher prop plane
PROP_RADIUS = 0.125


# ---------------------------------------------------------------------------
# Utility helpers
# ---------------------------------------------------------------------------
def clear_scene() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)


def set_smooth(obj: bpy.types.Object, auto_angle_deg: float | None = None) -> None:
    mesh = obj.data
    n_polys = len(mesh.polygons)
    if n_polys > 0:
        mesh.polygons.foreach_set("use_smooth", [True] * n_polys)
    mesh.update()
    if auto_angle_deg is not None:
        mod = obj.modifiers.new(name="WeightedNormal", type="WEIGHTED_NORMAL")
        mod.keep_sharp = False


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


def generate_wood_texture(filepath: str, size: int = 512) -> bpy.types.Image:
    """Generate a light-brown varnished beech/birch wood grain texture for the RC propeller."""
    u = np.linspace(0.0, 1.0, size, endpoint=False)
    v = np.linspace(0.0, 1.0, size, endpoint=False)
    uu, vv = np.meshgrid(u, v)

    # Organic wavy wood-ring pattern running lengthwise along V (blade span)
    warp = (
        0.045 * np.sin(2.0 * np.pi * vv * 2.0 + 0.6)
        + 0.020 * np.sin(2.0 * np.pi * vv * 5.0 + 2.0 * np.pi * uu * 1.0)
        + 0.008 * np.cos(2.0 * np.pi * vv * 9.0 - 2.0 * np.pi * uu * 2.0)
    )
    rings_raw = np.sin(2.0 * np.pi * (uu * 9.0 + warp * 8.0))
    # Sharpen ring transitions slightly for authentic beech/birch wood grain
    rings = 0.5 + 0.5 * np.sign(rings_raw) * (np.abs(rings_raw) ** 0.72)

    # Fine longitudinal grain fibers along V
    rng = np.random.default_rng(42)
    fiber_cols = rng.normal(0.0, 1.0, size=(1, size))
    # Smooth slightly across U and modulate weakly along V
    kernel = np.array([0.2, 0.6, 0.2])
    fiber_cols = np.convolve(fiber_cols[0], kernel, mode="same")[None, :]
    fibers = np.clip(0.5 + 0.16 * fiber_cols + 0.06 * np.sin(2.0 * np.pi * vv * 14.0), 0.0, 1.0)

    # Subtle laminated tone variation typical of carved wooden RC props
    laminate = 0.5 + 0.5 * np.sin(2.0 * np.pi * (uu * 2.0 + 0.15))

    grain = np.clip(0.62 * rings + 0.28 * fibers + 0.10 * laminate, 0.0, 1.0)

    # Warm light-brown / honey-tan palette (sRGB)
    light_wood = np.array([0.78, 0.59, 0.37], dtype=np.float32)
    dark_wood = np.array([0.46, 0.29, 0.15], dtype=np.float32)
    rgb = dark_wood[None, None, :] * (1.0 - grain[:, :, None]) + light_wood[None, None, :] * grain[:, :, None]

    rgba = np.ones((size, size, 4), dtype=np.float32)
    rgba[:, :, :3] = np.clip(rgb, 0.0, 1.0)

    img = bpy.data.images.new("wood_prop_tex", width=size, height=size, alpha=False)
    img.colorspace_settings.name = "sRGB"
    img.pixels.foreach_set(rgba.ravel())
    img.filepath_raw = filepath
    img.file_format = "PNG"
    img.save()
    return img


def make_wood_material(name: str, image: bpy.types.Image) -> bpy.types.Material:
    """Create a varnished wooden RC propeller material driven by the generated wood texture."""
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    tex_node = nt.nodes.new("ShaderNodeTexImage")
    tex_node.image = image
    if bsdf is not None:
        nt.links.new(tex_node.outputs["Color"], bsdf.inputs["Base Color"])
        bsdf.inputs["Roughness"].default_value = 0.28
        bsdf.inputs["Metallic"].default_value = 0.0
        if "Coat Weight" in bsdf.inputs:
            bsdf.inputs["Coat Weight"].default_value = 0.35
            bsdf.inputs["Coat Roughness"].default_value = 0.18
    return mat


def assign_material(obj: bpy.types.Object, mat: bpy.types.Material) -> None:
    if len(obj.data.materials) == 0:
        obj.data.materials.append(mat)
    else:
        obj.data.materials[0] = mat


def naca4_points(m: float, p: float, t: float, n_per_side: int = 24) -> list[tuple[float, float]]:
    """Return closed 2D NACA 4-digit airfoil loop (x in [0, 1], z) starting at TE -> upper -> LE -> lower -> TE."""
    betas = [math.pi * i / n_per_side for i in range(n_per_side + 1)]
    xs = [0.5 * (1.0 - math.cos(b)) for b in betas]

    upper = []
    lower = []
    for x in xs:
        yt = 5.0 * t * (
            0.2969 * math.sqrt(max(x, 0.0))
            - 0.1260 * x
            - 0.3516 * x**2
            + 0.2843 * x**3
            - 0.1036 * x**4  # closed trailing edge
        )
        if m == 0.0 or p == 0.0:
            yc = 0.0
            dyc = 0.0
        elif x < p:
            yc = (m / p**2) * (2.0 * p * x - x**2)
            dyc = (2.0 * m / p**2) * (p - x)
        else:
            yc = (m / (1.0 - p) ** 2) * ((1.0 - 2.0 * p) + 2.0 * p * x - x**2)
            dyc = (2.0 * m / (1.0 - p) ** 2) * (p - x)
        theta = math.atan(dyc)
        xu = x - yt * math.sin(theta)
        zu = yc + yt * math.cos(theta)
        xl = x + yt * math.sin(theta)
        zl = yc - yt * math.cos(theta)
        upper.append((xu, zu))
        lower.append((xl, zl))

    # Loop: TE (x=1) -> upper -> LE (x=0) -> lower -> TE (excluding duplicate LE & TE)
    ring = list(reversed(upper)) + lower[1:-1]
    return ring


def loft_rings(name: str, rings: list[list[Vector]],
               cap_start: bool = True, cap_end: bool = True) -> bpy.types.Object:
    """Create a clean manifold lofted mesh from a list of equal-length vertex rings."""
    mesh = bpy.data.meshes.new(name)
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)

    bm = bmesh.new()
    bm_rings = []
    for ring in rings:
        bm_rings.append([bm.verts.new(v) for v in ring])

    n_ring = len(bm_rings[0])
    for r_idx in range(len(bm_rings) - 1):
        r0 = bm_rings[r_idx]
        r1 = bm_rings[r_idx + 1]
        for i in range(n_ring):
            j = (i + 1) % n_ring
            bm.faces.new((r0[i], r0[j], r1[j], r1[i]))

    if cap_start and len(bm_rings[0]) >= 3:
        center = sum((v.co for v in bm_rings[0]), Vector()) / len(bm_rings[0])
        c_vert = bm.verts.new(center)
        r0 = bm_rings[0]
        for i in range(n_ring):
            j = (i + 1) % n_ring
            bm.faces.new((r0[j], r0[i], c_vert))

    if cap_end and len(bm_rings[-1]) >= 3:
        center = sum((v.co for v in bm_rings[-1]), Vector()) / len(bm_rings[-1])
        c_vert = bm.verts.new(center)
        r1 = bm_rings[-1]
        for i in range(n_ring):
            j = (i + 1) % n_ring
            bm.faces.new((r1[i], r1[j], c_vert))

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh)
    bm.free()
    set_smooth(obj)
    return obj


# ---------------------------------------------------------------------------
# Fuselage profile functions
# ---------------------------------------------------------------------------
def fuselage_section_params(x: float) -> tuple[float, float, float, float]:
    """Return (half_width, z_top, z_bot, superellipse_exp) at longitudinal station x.

    Designed to match the sleek, slightly flattened-belly fuselage in the reference photos:
    - Rounded ogive nose (+0.64 -> +0.35)
    - Broad shoulder section around wing (+0.35 -> -0.10)
    - Smoothly tapering rear boom (-0.10 -> -0.64) ending in a circular motor mount.
    """
    # Normalized coordinate u in [0, 1] from tail (-0.64) to nose (+0.64)
    u = (x - FUSE_X_TAIL) / (FUSE_X_NOSE - FUSE_X_TAIL)
    u = max(0.0, min(1.0, u))

    # Smooth continuous analytic nose curve for u >= 0.86 so the nose cap is a clean ogive
    if u >= 0.86:
        s = (u - 0.86) / (1.0 - 0.86)  # 0 at u=0.86 -> 1 at nose tip
        # Rounded ogive profile: smooth C1 match at s=0, rounded bullet tip at s=1
        taper = math.sqrt(max(0.0, 1.0 - s**2.15))
        w = max(0.0018, 0.056 * taper)
        zt = max(0.0020, 0.049 * taper)
        zb = min(-0.0012, -0.039 * taper)
        e = 2.0 + 0.22 * taper
        return w, zt, zb, e

    # Key stations for main body (u in [0, 0.86]): (u, half_w, z_top, z_bot, n_exp)
    stations = [
        (0.000, 0.022,  0.022, -0.022, 2.00),  # Rear motor firewall
        (0.070, 0.027,  0.027, -0.025, 2.05),
        (0.180, 0.036,  0.035, -0.031, 2.15),
        (0.320, 0.050,  0.048, -0.041, 2.30),
        (0.460, 0.066,  0.062, -0.050, 2.40),  # Aft wing root
        (0.580, 0.074,  0.068, -0.054, 2.45),  # Mid wing root (max cross-section)
        (0.720, 0.070,  0.063, -0.050, 2.38),  # Forward of wing LE
        (0.860, 0.056,  0.049, -0.039, 2.22),  # Smooth handoff to analytic ogive nose
    ]

    # Catmull-Rom / smoothstep interpolation between stations
    for idx in range(len(stations) - 1):
        u0, w0, t0, b0, e0 = stations[idx]
        u1, w1, t1, b1, e1 = stations[idx + 1]
        if u0 <= u <= u1:
            s = (u - u0) / (u1 - u0) if u1 > u0 else 0.0
            # Smoothstep for C1 transitions
            s = s * s * (3.0 - 2.0 * s)
            w = w0 + (w1 - w0) * s
            zt = t0 + (t1 - t0) * s
            zb = b0 + (b1 - b0) * s
            e = e0 + (e1 - e0) * s
            return w, zt, zb, e

    _, w, zt, zb, e = stations[-1]
    return w, zt, zb, e


def make_fuselage_ring(x: float, n_pts: int = 36) -> list[Vector]:
    w, zt, zb, n_exp = fuselage_section_params(x)
    zc = 0.5 * (zt + zb)
    hz = 0.5 * (zt - zb)
    ring = []
    for i in range(n_pts):
        ang = 2.0 * math.pi * i / n_pts
        ca = math.cos(ang)
        sa = math.sin(ang)
        # Superellipse with slightly flatter bottom for authentic UAV look
        exp_local = n_exp + (0.25 if sa < 0 else -0.10)
        p = 2.0 / max(exp_local, 1.2)
        y = math.copysign(abs(ca) ** p, ca) * w
        z = zc + math.copysign(abs(sa) ** p, sa) * hz
        ring.append(Vector((x, y, z)))
    return ring


def build_fuselage_and_nose() -> tuple[bpy.types.Object, bpy.types.Object, bpy.types.Object]:
    # Main fuselage: from FUSE_X_TAIL to FUSE_X_NOSE_CAP
    n_main = 42
    xs_main = [
        FUSE_X_TAIL + (FUSE_X_NOSE_CAP - FUSE_X_TAIL) * i / n_main
        for i in range(n_main + 1)
    ]
    rings_main = [make_fuselage_ring(x) for x in xs_main]
    fuselage = loft_rings("fuselage", rings_main, cap_start=True, cap_end=True)

    # Nose cap: from FUSE_X_NOSE_CAP to FUSE_X_NOSE
    n_nose = 14
    xs_nose = [
        FUSE_X_NOSE_CAP + (FUSE_X_NOSE - FUSE_X_NOSE_CAP) * (1.0 - math.cos(0.5 * math.pi * i / n_nose))
        for i in range(n_nose + 1)
    ]
    # Add tiny overlap (-0.002) so no gap shows at seam
    xs_nose[0] = FUSE_X_NOSE_CAP - 0.002
    rings_nose = [make_fuselage_ring(x) for x in xs_nose]
    nose_cap = loft_rings("nose_cap", rings_nose, cap_start=True, cap_end=True)

    # Low-profile aft spine hatch (subtle detail seen behind the wing in photos)
    hatch_xs = [-0.26, -0.23, -0.14, -0.08, -0.05]
    hatch_rings = []
    for x in hatch_xs:
        w, zt, _, _ = fuselage_section_params(x)
        hw = 0.28 * w * (0.45 if x in (hatch_xs[0], hatch_xs[-1]) else 1.0)
        dz = 0.0015 if x in (hatch_xs[0], hatch_xs[-1]) else 0.0055
        ring = []
        n_h = 16
        for i in range(n_h):
            ang = 2.0 * math.pi * i / n_h
            y = hw * math.cos(ang)
            z_local = (zt - 0.003) + (dz + 0.003) * max(0.0, math.sin(ang))
            ring.append(Vector((x, y, z_local)))
        hatch_rings.append(ring)
    dorsal_hatch = loft_rings("dorsal_hatch", hatch_rings, cap_start=True, cap_end=True)

    # Small pitot tube on nose (subtle detail visible in image 1)
    bpy.ops.mesh.primitive_cylinder_add(
        vertices=12, radius=0.0025, depth=0.055,
        location=(FUSE_X_NOSE + 0.018, 0.0, 0.012),
        rotation=(0.0, math.radians(82.0), 0.0),
    )
    pitot = bpy.context.active_object
    pitot.name = "pitot_probe"
    set_smooth(pitot)

    # Join pitot into nose_cap so nose_cap is one dark-grey accent mesh
    bpy.ops.object.select_all(action="DESELECT")
    nose_cap.select_set(True)
    pitot.select_set(True)
    bpy.context.view_layer.objects.active = nose_cap
    bpy.ops.object.join()

    # Join dorsal_hatch into fuselage (or keep as dark grey accent? Let's keep dorsal_hatch separate
    # so we can give it dark-grey trim or merge with control surfaces!)
    return fuselage, nose_cap, dorsal_hatch


# ---------------------------------------------------------------------------
# Wing & Tail builders
# ---------------------------------------------------------------------------
def build_wing_half(name: str, side: float) -> bpy.types.Object:
    """Build one half of the main wing (+1 = left/+Y, -1 = right/-Y) with rounded elliptical tip."""
    airfoil = naca4_points(m=0.022, p=0.4, t=0.115, n_per_side=24)
    dihedral_rad = math.radians(WING_DIHEDRAL_DEG)
    inc_rad = math.radians(WING_INCIDENCE_DEG)

    # Spanwise stations from inside fuselage (y=0) to wingtip (y=WING_HALF_SPAN)
    fracs = [0.0, 0.06, 0.15, 0.30, 0.50, 0.70, 0.84, 0.91, 0.955, 0.985, 1.0]
    rings = []
    for f in fracs:
        y_abs = f * WING_HALF_SPAN
        # Linear taper up to f=0.84, then smooth elliptical rounding at the wingtip
        if f <= 0.84:
            t_lin = f / 0.84
            chord = WING_ROOT_CHORD + (WING_TIP_CHORD - WING_ROOT_CHORD) * t_lin
            x_le = WING_ROOT_X_LE - WING_SWEEP_LE * t_lin
            thick_scale = 1.0 - 0.12 * t_lin
        else:
            u_tip = (f - 0.84) / (1.0 - 0.84)
            # Elliptical tip chord falloff
            tip_factor = math.sqrt(max(0.0, 1.0 - u_tip**2))
            chord = max(0.014, WING_TIP_CHORD * tip_factor)
            # Sweep LE back cleanly into the rounded tip
            x_le_base = WING_ROOT_X_LE - WING_SWEEP_LE
            x_mid = x_le_base - 0.45 * WING_TIP_CHORD
            x_le = x_mid + 0.45 * chord - 0.015 * u_tip
            thick_scale = 0.88 * max(0.25, tip_factor)

        z_base = WING_Z_ROOT + y_abs * math.tan(dihedral_rad)
        y_val = side * y_abs

        ring = []
        for ax, az in airfoil:
            # Local airfoil coords: ax=0 is LE (+X), ax=1 is TE (-X)
            dx = -ax * chord
            dz = az * chord * thick_scale
            # Apply slight positive incidence (LE up, TE down around quarter-chord)
            dx_q = dx + 0.25 * chord
            rx = dx_q * math.cos(inc_rad) + dz * math.sin(inc_rad) - 0.25 * chord
            rz = -dx_q * math.sin(inc_rad) + dz * math.cos(inc_rad)
            ring.append(Vector((x_le + rx, y_val, z_base + rz)))

        if side < 0:
            ring.reverse()
        rings.append(ring)

    return loft_rings(name, rings, cap_start=True, cap_end=True)


def build_main_wing() -> bpy.types.Object:
    left = build_wing_half("wing_L", +1.0)
    right = build_wing_half("wing_R", -1.0)
    bpy.ops.object.select_all(action="DESELECT")
    left.select_set(True)
    right.select_set(True)
    bpy.context.view_layer.objects.active = left
    bpy.ops.object.join()
    left.name = "main_wing"
    return left


def build_htail() -> bpy.types.Object:
    airfoil = naca4_points(m=0.0, p=0.0, t=0.085, n_per_side=18)

    def make_half(name: str, side: float) -> bpy.types.Object:
        fracs = [0.0, 0.15, 0.45, 0.78, 0.92, 0.98, 1.0]
        rings = []
        for f in fracs:
            y_abs = f * HTAIL_HALF_SPAN
            if f <= 0.92:
                t_lin = f / 0.92
                chord = HTAIL_ROOT_CHORD + (HTAIL_TIP_CHORD - HTAIL_ROOT_CHORD) * t_lin
                x_le = HTAIL_ROOT_X_LE - HTAIL_SWEEP_LE * t_lin
                th = 1.0 - 0.15 * t_lin
            else:
                u = (f - 0.92) / 0.08
                tf = math.sqrt(max(0.0, 1.0 - u**2))
                chord = max(0.012, HTAIL_TIP_CHORD * tf)
                x_mid = (HTAIL_ROOT_X_LE - HTAIL_SWEEP_LE) - 0.5 * HTAIL_TIP_CHORD
                x_le = x_mid + 0.5 * chord
                th = 0.85 * max(0.3, tf)

            ring = [
                Vector((x_le - ax * chord, side * y_abs, HTAIL_Z + az * chord * th))
                for ax, az in airfoil
            ]
            if side < 0:
                ring.reverse()
            rings.append(ring)
        return loft_rings(name, rings, cap_start=True, cap_end=True)

    hl = make_half("htail_L", +1.0)
    hr = make_half("htail_R", -1.0)
    bpy.ops.object.select_all(action="DESELECT")
    hl.select_set(True)
    hr.select_set(True)
    bpy.context.view_layer.objects.active = hl
    bpy.ops.object.join()
    hl.name = "horizontal_tail"
    return hl


def build_vtail() -> bpy.types.Object:
    """Build crisp flat-topped trapezoidal swept vertical stabilizer matching reference photos."""
    airfoil = naca4_points(m=0.0, p=0.0, t=0.085, n_per_side=18)
    fracs = [0.0, 0.15, 0.50, 0.85, 0.985, 1.0]
    rings = []
    for f in fracs:
        z_val = VTAIL_Z_ROOT + f * VTAIL_HEIGHT
        chord = VTAIL_ROOT_CHORD + (VTAIL_TIP_CHORD - VTAIL_ROOT_CHORD) * f
        x_le = VTAIL_ROOT_X_LE - VTAIL_SWEEP_LE * f
        th = (1.0 - 0.15 * f) * (0.65 if f == 1.0 else 1.0)

        ring = [
            Vector((x_le - ax * chord, az * chord * th, z_val))
            for ax, az in airfoil
        ]
        rings.append(ring)

    return loft_rings("vertical_tail", rings, cap_start=True, cap_end=True)


def build_control_surface_accents() -> bpy.types.Object:
    """Subtle dark-grey rudder & aileron panel strips matching the reference contrast."""
    parts = []

    # Rudder dark-grey accent strip on trailing 32% of vertical tail
    rudder_rings = []
    for f in (0.04, 0.97):
        z_val = VTAIL_Z_ROOT + f * VTAIL_HEIGHT
        chord = VTAIL_ROOT_CHORD + (VTAIL_TIP_CHORD - VTAIL_ROOT_CHORD) * f
        x_le = VTAIL_ROOT_X_LE - VTAIL_SWEEP_LE * f
        x_hinge = x_le - 0.66 * chord
        x_te = x_le - 1.005 * chord
        th_half = 0.046 * chord * (1.0 - 0.15 * f) + 0.0010
        ring = [
            Vector((x_hinge,  th_half, z_val)),
            Vector((x_te,     0.0010,  z_val)),
            Vector((x_te,    -0.0010,  z_val)),
            Vector((x_hinge, -th_half, z_val)),
        ]
        rudder_rings.append(ring)
    parts.append(loft_rings("rudder_accent", rudder_rings, cap_start=True, cap_end=True))

    # Aileron dark-grey accent strips on outer trailing edge of both wings
    dihedral_rad = math.radians(WING_DIHEDRAL_DEG)
    inc_rad = math.radians(WING_INCIDENCE_DEG)
    for side, sname in ((+1.0, "L"), (-1.0, "R")):
        ail_rings = []
        for f in (0.42, 0.82):
            y_abs = f * WING_HALF_SPAN
            t_lin = f / 0.84
            chord = WING_ROOT_CHORD + (WING_TIP_CHORD - WING_ROOT_CHORD) * t_lin
            x_le = WING_ROOT_X_LE - WING_SWEEP_LE * t_lin
            z_base = WING_Z_ROOT + y_abs * math.tan(dihedral_rad)

            def to_world(ax: float, az: float) -> Vector:
                dx = -ax * chord
                dz = az * chord
                dx_q = dx + 0.25 * chord
                rx = dx_q * math.cos(inc_rad) + dz * math.sin(inc_rad) - 0.25 * chord
                rz = -dx_q * math.sin(inc_rad) + dz * math.cos(inc_rad)
                return Vector((x_le + rx, side * y_abs, z_base + rz))

            ring = [
                to_world(0.74,  0.036),
                to_world(1.005, 0.004),
                to_world(1.005, -0.004),
                to_world(0.74, -0.022),
            ]
            if side < 0:
                ring.reverse()
            ail_rings.append(ring)
        parts.append(loft_rings(f"aileron_accent_{sname}", ail_rings, cap_start=True, cap_end=True))

    bpy.ops.object.select_all(action="DESELECT")
    for p in parts:
        p.select_set(True)
    bpy.context.view_layer.objects.active = parts[0]
    bpy.ops.object.join()
    parts[0].name = "control_accents"
    return parts[0]


# ---------------------------------------------------------------------------
# Rear Pusher Motor & Propeller
# ---------------------------------------------------------------------------
def build_motor_and_prop() -> tuple[bpy.types.Object, bpy.types.Object]:
    # Brushless motor can at tailcone
    bpy.ops.mesh.primitive_cylinder_add(
        vertices=28, radius=0.021, depth=0.032,
        location=(FUSE_X_TAIL - 0.012, 0.0, 0.0),
        rotation=(0.0, math.radians(90.0), 0.0),
    )
    motor = bpy.context.active_object
    motor.name = "motor_hub"
    set_smooth(motor)

    # Rear spinner / prop hub
    bpy.ops.mesh.primitive_cone_add(
        vertices=24, radius1=0.016, radius2=0.003, depth=0.028,
        location=(PROP_X - 0.012, 0.0, 0.0),
        rotation=(0.0, math.radians(-90.0), 0.0),
    )
    spinner = bpy.context.active_object
    set_smooth(spinner)

    # 2-blade twisted pusher propeller
    blade_airfoil = naca4_points(m=0.02, p=0.4, t=0.12, n_per_side=12)
    blade_objs = [spinner]

    for blade_idx in range(2):
        angle_offset = blade_idx * math.pi + math.radians(28.0)  # Resting at a dynamic diagonal
        rings = []
        r_fracs = [0.12, 0.28, 0.50, 0.72, 0.90, 0.98, 1.0]
        for rf in r_fracs:
            r = rf * PROP_RADIUS
            # Paddle-tapered chord distribution
            chord = 0.026 * math.sin(math.pi * (0.15 + 0.80 * rf)) + 0.004
            if rf >= 0.98:
                chord *= 0.45
            pitch_rad = math.radians(34.0 - 20.0 * rf)  # Geometric twist

            ring = []
            for ax, az in blade_airfoil:
                # Center around 0.45 chord
                lx = (0.45 - ax) * chord
                lz = az * chord
                # Rotate by pitch around radial axis
                px = lx * math.sin(pitch_rad) + lz * math.cos(pitch_rad)
                pt = lx * math.cos(pitch_rad) - lz * math.sin(pitch_rad)
                # Place in Y-Z plane rotated by angle_offset
                y = pt * math.cos(angle_offset) - r * math.sin(angle_offset)
                z = pt * math.sin(angle_offset) + r * math.cos(angle_offset)
                ring.append(Vector((PROP_X + px, y, z)))
            rings.append(ring)

        blade_objs.append(loft_rings(f"prop_blade_{blade_idx}", rings, cap_start=True, cap_end=True))

    bpy.ops.object.select_all(action="DESELECT")
    for b in blade_objs:
        b.select_set(True)
    bpy.context.view_layer.objects.active = blade_objs[0]
    bpy.ops.object.join()
    prop_obj = blade_objs[0]
    prop_obj.name = "propeller"

    # Assign blade-aligned UVs so wood grain runs lengthwise along the propeller blades
    bm = bmesh.new()
    bm.from_mesh(prop_obj.data)
    uv_layer = bm.loops.layers.uv.verify()
    blade_angle = math.radians(28.0)
    ca = math.cos(blade_angle)
    sa = math.sin(blade_angle)
    for face in bm.faces:
        for loop in face.loops:
            co = loop.vert.co
            # Project into blade-span (along_blade) and chordwise (across_blade) axes
            along_blade = -co.y * sa + co.z * ca
            across_blade = co.y * ca + co.z * sa
            u = 0.5 + (across_blade / 0.05) + (co.x - PROP_X) * 6.0
            v = 0.5 + along_blade / (2.0 * PROP_RADIUS)
            loop[uv_layer].uv = (u, v)
    bm.to_mesh(prop_obj.data)
    bm.free()
    prop_obj.data.update()

    return motor, prop_obj


# ---------------------------------------------------------------------------
# Export & Preview Rendering
# ---------------------------------------------------------------------------
def export_obj(obj: bpy.types.Object, filepath: str, export_uv: bool = False) -> None:
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.wm.obj_export(
        filepath=filepath,
        export_selected_objects=True,
        export_materials=False,
        export_normals=True,
        export_uv=export_uv,
        forward_axis="Y",
        up_axis="Z",
    )


def render_previews(render_dir: str) -> None:
    os.makedirs(render_dir, exist_ok=True)
    scene = bpy.context.scene
    scene.render.engine = "BLENDER_EEVEE"
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 720
    scene.render.image_settings.file_format = "PNG"

    # Neutral light-grey studio world so black/dark-grey silhouettes pop clearly
    world = bpy.data.worlds.new("PreviewWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    if bg is not None:
        bg.inputs["Color"].default_value = (0.62, 0.65, 0.70, 1.0)
        bg.inputs["Strength"].default_value = 0.9

    # Studio 3-point lighting
    def add_light(name: str, loc: tuple[float, float, float], energy: float, size: float = 2.0):
        ldata = bpy.data.lights.new(name=name, type="AREA")
        ldata.energy = energy
        ldata.size = size
        lobj = bpy.data.objects.new(name=name, object_data=ldata)
        bpy.context.collection.objects.link(lobj)
        lobj.location = Vector(loc)
        direction = Vector((0.0, 0.0, 0.0)) - lobj.location
        lobj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()

    add_light("KeyLight", (1.6, -1.8, 2.2), 180.0, 2.5)
    add_light("FillLight", (-1.5, 2.0, 1.2), 95.0, 3.0)
    add_light("RimLight", (-1.8, -1.2, 1.0), 130.0, 1.5)

    cam_data = bpy.data.cameras.new("PreviewCam")
    cam_data.lens = 45.0
    cam_obj = bpy.data.objects.new("PreviewCam", cam_data)
    bpy.context.collection.objects.link(cam_obj)
    scene.camera = cam_obj

    views = [
        ("iso_front.png", (1.55, -1.45, 0.75), (0.0, 0.0, 0.02)),
        ("iso_rear.png",  (-1.55, -1.35, 0.75), (-0.02, 0.0, 0.02)),
        ("side.png",      (0.0, -2.15, 0.08), (0.0, 0.0, 0.04)),
        ("top.png",       (0.0, -0.01, 2.95), (0.0, 0.0, 0.0)),
    ]

    for fname, loc, target in views:
        cam_obj.location = Vector(loc)
        direction = Vector(target) - cam_obj.location
        cam_obj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
        scene.render.filepath = os.path.join(render_dir, fname)
        bpy.ops.render.render(write_still=True)


def main() -> None:
    clear_scene()
    os.makedirs(ASSETS_DIR, exist_ok=True)

    # Grey airframe, dark grey nose cone/trim, gunmetal motor, and wooden RC propeller
    wood_tex_path = os.path.join(ASSETS_DIR, "wood_prop.png")
    wood_img = generate_wood_texture(wood_tex_path)

    mat_airframe_grey = make_material("AirframeGrey", (0.18, 0.20, 0.23, 1.0), roughness=0.52, metallic=0.05)
    mat_dark_grey = make_material("DarkGrey", (0.032, 0.035, 0.042, 1.0), roughness=0.44, metallic=0.12)
    mat_gunmetal = make_material("Gunmetal", (0.065, 0.070, 0.078, 1.0), roughness=0.30, metallic=0.70)
    mat_wooden_prop = make_wood_material("WoodenProp", wood_img)

    fuselage, nose_cap, dorsal_hatch = build_fuselage_and_nose()
    main_wing = build_main_wing()
    htail = build_htail()
    vtail = build_vtail()
    control_accents = build_control_surface_accents()
    motor_hub, propeller = build_motor_and_prop()

    # Merge dorsal hatch into control_accents for clean dark-grey trim grouping
    bpy.ops.object.select_all(action="DESELECT")
    control_accents.select_set(True)
    dorsal_hatch.select_set(True)
    bpy.context.view_layer.objects.active = control_accents
    bpy.ops.object.join()

    # Assign materials
    for obj in (fuselage, main_wing, htail, vtail):
        assign_material(obj, mat_airframe_grey)
    for obj in (nose_cap, control_accents):
        assign_material(obj, mat_dark_grey)
    assign_material(motor_hub, mat_gunmetal)
    assign_material(propeller, mat_wooden_prop)

    # Export separate OBJ meshes for MuJoCo
    export_list = [
        fuselage,
        nose_cap,
        main_wing,
        htail,
        vtail,
        control_accents,
        motor_hub,
        propeller,
    ]
    for obj in export_list:
        out_path = os.path.join(ASSETS_DIR, f"{obj.name}.obj")
        export_obj(obj, out_path, export_uv=(obj.name == "propeller"))
        bbox = [obj.matrix_world @ Vector(c) for c in obj.bound_box]
        xs = [p.x for p in bbox]
        ys = [p.y for p in bbox]
        zs = [p.z for p in bbox]
        print(
            f"Exported {obj.name:16s} -> X[{min(xs):+.3f}, {max(xs):+.3f}] "
            f"Y[{min(ys):+.3f}, {max(ys):+.3f}] Z[{min(zs):+.3f}, {max(zs):+.3f}]"
        )

    # Save .blend file for manual inspection/editing in Blender
    bpy.ops.wm.save_as_mainfile(filepath=BLEND_PATH)
    print(f"Saved Blender file: {BLEND_PATH}")

    if RENDER_DIR:
        render_previews(RENDER_DIR)
        print(f"Rendered previews to: {RENDER_DIR}")


if __name__ == "__main__":
    main()
