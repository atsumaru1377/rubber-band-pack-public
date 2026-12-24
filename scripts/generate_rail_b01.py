"""RBP recessed rail B1 fit prototypes; Blender 4.0.2, millimeter coordinates.

Read-only reuse of A2 mesh helpers and the verified baseline thread generator.
Run: Blender --background --factory-startup --python-exit-code 1 --python this_file
"""
import hashlib
import importlib.util
import json
import math
from pathlib import Path

import bpy
import bmesh
from mathutils import Matrix, Vector

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "designs/rail_b01"
spec = importlib.util.spec_from_file_location("rail_helpers", HERE / "generate_rail_a02.py")
helpers = importlib.util.module_from_spec(spec)
spec.loader.exec_module(helpers)
base = helpers.base
base.OUT = OUT
GROOVE = [(29, 8), (31.4, 8), (31.4, 10.8), (33.4, 10.8), (33.4, 16.4), (29, 12)]
ENTRY_HALF_ANGLE = 13


def thread_alignment_report():
    # Axial length / pitch is not the final relative angle. Both thread
    # phases and the clearance flank contact must be considered.
    turns = base.MALE_HEIGHT / base.PITCH
    rotation_deg = turns * 360.0
    phase_return_deg = rotation_deg % 360.0
    assert abs(turns - 2.0) < 1e-9 and abs(phase_return_deg) < 1e-9
    return {
        "thread_type": "single-start right-hand helical thread",
        "phase_sign": "phase = s - P*theta/(2*pi)",
        "tightening_view": "upper module clockwise when viewed from above",
        "pitch_mm": base.PITCH,
        "male_effective_height_mm": base.MALE_HEIGHT,
        "male_axial_length_in_pitches": turns,
        "same_phase_pose_with_faces_touching_is_possible": True,
        "nominal_holes_align_after_full_tightening": False,
        "ideal_clockwise_flank_contact_angle_deg": -.3 / base.PITCH * 360,
        "actual_stop_angle_requires_measurement": True,
        "hard_rotational_index_present": False,
        "clearance_warning": "The two-turn length is not an orientation guarantee. The -45 degree flank limit ignores face friction and material deformation; it is not a measured stop angle.",
    }


def make_body(mat):
    rows = base.outer_rows(33, 21) + base.male_rows(21)
    rows += [(25.8, 27.6), (25.6, 27.4), (21, 27.4)]
    for z in reversed(base.samples(5.2, 21, (7.9, 8, 16, 16.8))):
        if z == 21:
            continue
        original = min(30.6, 29.3 + z - 5.2, 48.4 - z)
        backing = max(26.6, 34.5 - z) if z <= 16 else min(27.4, 26.6 + z - 16)
        rows.append((z, min(original, backing)))
    rows += base.socket_rows(.3)[1:]
    obj = base.surface("recessed_module_B1_D66_H21", rows, mat)
    cutter = base.surface("annular_groove", [(z, r) for r, z in GROOVE], mat)
    helpers.boolean(obj, cutter, "DIFFERENCE")
    # Only remove the lower retaining lip. Keep the sloping groove roof at
    # the entry too, instead of creating a horizontal unsupported ceiling.
    cutter = helpers.arc("entry_window", [(29, 8), (34, 8), (34, 10.9), (29, 10.9)],
                         -ENTRY_HALF_ANGLE, ENTRY_HALF_ANGLE, mat)
    helpers.boolean(obj, cutter, "DIFFERENCE")
    # Exact booleans can leave coincident float32 vertices on axis seams.
    # Weld only the edited middle band, never the baseline thread surfaces.
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.remove_doubles(bm, verts=[v for v in bm.verts if 6 < v.co.z < 20], dist=1e-5)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    bm.to_mesh(obj.data)
    bm.free()
    return obj


def shoe_profile(c):
    # Roof clearance is normal to the 45-degree face, not a vertical offset.
    return [(29 + c, 8 + c), (31.4 - c, 8 + c),
            (31.4 - c, 10.8 + c), (35.2, 10.8 + c),
            (35.2, 17.5), (33 + c, 17.5),
            (33 + c, 16 + c - c * math.sqrt(2)),
            (29 + c, 12 + c - c * math.sqrt(2))]


def make_hook(c, mat, dots):
    obj = helpers.sweep(f"recessed_hook_B1_C{c:.2f}", shoe_profile(c),
                        [-6 + 12 * i / 48 for i in range(49)],
                        lambda r, z, y: (math.sqrt(r * r - y * y), y, z), mat)
    profile = [(34.4, 17.5), (39.6, 17.5), (39.6, 8)]
    profile += [(43.6 + 4 * math.cos(math.radians(a)), 8 + 4 * math.sin(math.radians(a)))
                for a in range(185, 406, 5)]
    profile += [(43.6 + 7.2 * math.cos(math.radians(a)), 8 + 7.2 * math.sin(math.radians(a)))
                for a in range(45, -181, -5)]
    profile += [(34.4, 8)]
    helpers.boolean(obj, helpers.sweep("J", profile, [-6, 4], lambda x, z, y: (x, y, z), mat))
    for i in range(dots):
        circle = [(36.5 + i * 1.5 + .5 * math.cos(a * math.tau / 24),
                   15.7 + .5 * math.sin(a * math.tau / 24)) for a in range(24)]
        helpers.boolean(obj, helpers.sweep("size_dot", circle, [3.9, 4.5],
                                          lambda x, z, y: (x, y, z), mat))
    return obj


def make_coupon(body, mat):
    obj = body.copy()
    obj.data = body.data.copy()
    bpy.context.collection.objects.link(obj)
    obj.name = "recessed_entry_coupon_B1"
    helpers.boolean(obj, helpers.arc("crop", [(26.6, 0), (34, 0), (34, 21), (26.6, 21)],
                                     -58, 58, mat), "INTERSECT")
    return obj


def verify(body, hooks):
    bvh = helpers.tree(body)
    result = {"method": "Discrete triangle surface intersection tests; not a continuous proof or a strength rating.",
              "hook_variants": []}
    reference = base.module(66, 21, .3, body.data.materials[0])
    def threads(obj):
        return {tuple(round(x, 5) for x in v.co) for v in obj.data.vertices
                if v.co.z > 21.001 or (v.co.z < 5.201 and math.hypot(v.co.x, v.co.y) < 30.7)}
    assert threads(body) == threads(reference), "baseline thread geometry changed"
    result["baseline_thread_vertices_unchanged"] = True
    neighbors = [helpers.tree(o, Matrix.Translation((0, 0, dz)))
                 for o in (reference, body) for dz in (-21, 21)]
    installed = Matrix.Rotation(math.pi, 4, "Z")
    pivot = Vector((31, 0, 11))
    for hook in hooks:
        for i in range(61):
            assert not helpers.collide(bvh, hook, Matrix.Translation((i * .25, 0, 0))), ("entry", hook.name, i)
        for a in range(361):
            assert not helpers.collide(bvh, hook, Matrix.Rotation(math.radians(a), 4, "Z")), ("slide", hook.name, a)
        for n in neighbors:
            for a in range(0, 360, 15):
                assert not helpers.collide(n, hook, Matrix.Rotation(math.radians(a), 4, "Z")), "adjacent module"
        rays = []
        for dx, dz in [(math.cos(math.radians(a)), math.sin(math.radians(a))) for a in range(-90, 91, 10)]:
            blocked = None
            for i in range(1, 81):
                distance = .1 * i
                if helpers.collide(bvh, hook, installed @ Matrix.Translation((dx * distance, 0, dz * distance))):
                    blocked = round(distance, 2)
                    break
            assert blocked is not None, ("unblocked straight escape", hook.name, dx, dz)
            rays.append({"direction_x_z": [round(dx, 4), round(dz, 4)], "first_collision_distance_mm": blocked})
        rotations = []
        for sign in (-1, 1):
            blocked = None
            for a in range(1, 46):
                t = Matrix.Translation(pivot) @ Matrix.Rotation(math.radians(a * sign), 4, "Y") @ Matrix.Translation(-pivot)
                if helpers.collide(bvh, hook, installed @ t):
                    blocked = a * sign
                    break
            assert blocked is not None, ("unblocked pitch", hook.name, sign)
            rotations.append(blocked)
        combined = []
        for slope in (0, .5, 1, 2):
            for degrees_per_mm in (-30, -15, 15, 30):
                blocked = None
                for i in range(1, 61):
                    d = i * .1
                    tilt = Matrix.Translation(pivot) @ Matrix.Rotation(math.radians(d * degrees_per_mm), 4, "Y") @ Matrix.Translation(-pivot)
                    t = installed @ Matrix.Translation((d, 0, slope * d)) @ tilt
                    if helpers.collide(bvh, hook, t):
                        blocked = round(d, 2)
                        break
                assert blocked is not None, ("unblocked combined path", hook.name, slope, degrees_per_mm)
                combined.append({"rise_per_radial_mm": slope, "pitch_degrees_per_radial_mm": degrees_per_mm,
                                 "first_collision_radial_distance_mm": blocked})
        result["hook_variants"].append({"name": hook.name, "radial_entry_poses": 61,
                                        "circular_slide_poses": 361, "neighbor_poses": 96,
                                        "translation_retention_paths": rays,
                                        "pitch_first_collision_degrees": rotations,
                                        "combined_retention_paths": combined})
    bpy.data.objects.remove(reference, do_unlink=True)
    return result


def setup_render():
    scene = bpy.context.scene
    bpy.ops.object.camera_add()
    scene.camera = bpy.context.object
    scene.render.engine = "BLENDER_WORKBENCH"
    scene.display.shading.light = "STUDIO"
    scene.display.shading.color_type = "MATERIAL"
    scene.display.shading.show_shadows = True
    scene.display.shading.show_cavity = True
    scene.display.shading.cavity_type = "BOTH"
    scene.display.shading.background_type = "WORLD"
    scene.world.color = (.82, .82, .82)
    scene.view_settings.view_transform = "Standard"
    scene.render.resolution_x = 1500
    scene.render.resolution_y = 1100
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                area.spaces.active.region_3d.view_perspective = "CAMERA"


def hide_meshes():
    for obj in bpy.context.scene.objects:
        if obj.type == "MESH":
            obj.hide_render = True
            obj.hide_set(True)


def render(name, position, target, scale):
    base.set_camera(position, target, scale)
    bpy.context.scene.render.filepath = str(OUT / (name + ".png"))
    bpy.ops.render.render(write_still=True)


def build():
    OUT.mkdir(parents=True, exist_ok=True)
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = .001
    scene.unit_settings.length_unit = "MILLIMETERS"
    white = base.material("Recessed body", (.75, .78, .78))
    green = base.material("C0.30 one dot", (.025, .38, .29))
    coral = base.material("C0.40 two dots", (.86, .21, .12))
    body = make_body(white)
    hooks = [make_hook(.3, green, 1), make_hook(.4, coral, 2)]
    coupon = make_coupon(body, white)
    sources = [coupon] + hooks + [body]
    report = {"revision": "RBP-Recessed-B1", "parts": [base.check_mesh(o) for o in sources],
              "thread_alignment": thread_alignment_report()}
    print("Meshes valid; checking paths", flush=True)
    report["motion"] = verify(body, hooks)
    prints = [helpers.print_copy(o, Matrix.Rotation(math.pi / 2, 4, "X") if o in hooks else Matrix.Identity(4))
              for o in sources]
    report["exports"] = []
    for obj in prints:
        checked = base.check_mesh(obj)
        base.export_stl(obj)
        checked["stl"] = base.check_export(obj, checked)
        report["exports"].append(checked)
    (OUT / "validation.json").write_text(json.dumps(report, indent=2) + "\n")
    (OUT / "parameters.json").write_text(json.dumps({
        "revision": "RBP-Recessed-B1", "diameter_mm": 66, "stack_pitch_mm": 21,
        "groove_depth_mm": 4, "groove_r_z_profile": GROOVE, "entry_angle_degrees": 26,
        "minimum_backing_radial_thickness_mm": 2.4, "minimum_inner_diameter_mm": 53.2,
        "clearance_variants_mm": [.3, .4], "shoe_width_mm": 12, "hook_j_plate_width_mm": 10,
        "physical_validation": False, "entry_stopper_included": False,
        "purpose": "Fit prototypes, not ready for unattended hanging use"}, indent=2) + "\n")
    (OUT / "thread_alignment.json").write_text(json.dumps(report["thread_alignment"], indent=2) + "\n")
    setup_render()
    hide_meshes()
    helpers.show(body, "Display_recessed_body")
    helpers.show(hooks[0], "Display_installed_hook", angle=-50)
    helpers.show(hooks[1], "Display_entry_hook", (9, 0, 0))
    base.set_camera((140, -170, 130), (5, 0, 10), 106)
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT / "recessed_rail_B1.blend"))
    render("recessed_assembly", (140, -170, 130), (5, 0, 10), 106)
    hide_meshes()
    helpers.show(body, "Alignment_lower_module", (0, 0, 0))
    helpers.show(body, "Alignment_upper_module", (0, 0, 21))
    render("aligned_pair", (125, -160, 125), (0, 0, 23), 96)
    hide_meshes()
    helpers.show(coupon, "Display_coupon")
    helpers.show(hooks[0], "Display_coupon_hook", angle=35)
    helpers.show(hooks[1], "Display_entry_hook_2", (12, 0, 0))
    render("entry_coupon", (130, -140, 100), (26, 0, 10), 94)
    hide_meshes()
    x = 0
    for obj in prints[:3]:
        helpers.show(obj, "Print_orientation_" + obj.name, (x, 0, 0))
        x += obj.dimensions.x + 10
    render("first_print_parts", (80, -140, 160), (45, 25, 0), 130)
    # A bisected nominal assembly makes the asymmetric groove inspectable.
    hide_meshes()
    cross_body = body.copy()
    cross_body.data = body.data.copy()
    bpy.context.collection.objects.link(cross_body)
    cross_body.name = "SECTION_ONLY_body"
    cutter = helpers.arc("section_crop", [(25, 0), (34, 0), (34, 26), (25, 26)], 165, 180, white)
    helpers.boolean(cross_body, cutter, "INTERSECT")
    cross_body.hide_render = False
    cross_body.hide_set(False)
    section_hook = hooks[0].copy()
    section_hook.data = hooks[0].data.copy()
    bpy.context.collection.objects.link(section_hook)
    section_hook.name = "SECTION_ONLY_hook"
    section_hook.data.transform(Matrix.Rotation(math.pi, 4, "Z"))
    bpy.ops.mesh.primitive_cube_add(size=1, location=(-40, 5, 12))
    clip = bpy.context.object
    clip.scale = (35, 10, 30)
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    helpers.boolean(section_hook, clip, "INTERSECT")
    section_hook.hide_render = False
    section_hook.hide_set(False)
    render("section", (-38.7, -100, 12.9), (-38.7, 0, 12.9), 39)
    manifest = {"blender": bpy.app.version_string,
                "source_sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in
                                  (Path(__file__), HERE / "generate_rail_a02.py", HERE / "generate_core_v02.py")},
                "stl_sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(OUT.glob("*.stl"))}}
    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(json.dumps({"output": str(OUT), "parts": len(prints), "motion_checks_passed": True}), flush=True)


if __name__ == "__main__":
    build()
