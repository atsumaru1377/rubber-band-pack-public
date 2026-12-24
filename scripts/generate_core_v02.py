"""Generate a coarse-thread prototype in Blender; all mesh coordinates are mm.

Run: Blender --background --factory-startup --python generate_core_v02.py
Optional arguments after --: --diameter 66 --height 21 --clearance 0.30 --render
"""

import argparse
import json
import math
from pathlib import Path
import struct
import sys

import bmesh
import bpy
from mathutils import Vector

TAU = 2 * math.pi
ROOT = 29.0
DEPTH = 0.8
PITCH = 2.4
CREST = 0.4
MALE_HEIGHT = 4.8
SOCKET_DEPTH = 5.2
BORE = 27.4
SEGMENTS = 256
STEP = 0.06
OUT = Path(__file__).resolve().parent.parent / "designs/core_v02"


def thread(z, theta):
    phase = (z - PITCH * theta / TAU) % PITCH
    distance = min(phase, PITCH - phase)
    return max(0.0, min(DEPTH, DEPTH + CREST / 2 - distance))


def male(z, theta):
    envelope = min(DEPTH, max(0.0, z), max(0.0, MALE_HEIGHT - z - 0.35))
    tip = max(0.0, z - (MALE_HEIGHT - 0.35))
    return ROOT + min(thread(z, theta), envelope) - tip


def female(z, theta, clearance):
    end_relief = min(DEPTH, max(0.0, SOCKET_DEPTH - z))
    return ROOT + clearance + max(min(thread(z, theta), end_relief), DEPTH - z)


def samples(start, end, extra=()):
    count = max(1, math.ceil((end - start) / STEP))
    return sorted(set([start + (end - start) * i / count for i in range(count + 1)]
                      + [v for v in extra if start <= v <= end]))


def material(name, color):
    result = bpy.data.materials.new(name)
    result.diffuse_color = (*color, 1)
    return result


def surface(name, rows, mat):
    # Each row describes a closed circumferential path. The profile itself is
    # closed, so shoulders and thread surfaces share vertices without booleans.
    vertices = []
    rings = []
    for z, radius in rows:
        ids = []
        if not callable(radius) and radius == 0:
            ids = [len(vertices)]
            vertices.append((0, 0, z))
        else:
            for i in range(SEGMENTS):
                angle = TAU * i / SEGMENTS
                r = radius(angle) if callable(radius) else radius
                ids.append(len(vertices))
                vertices.append((r * math.cos(angle), r * math.sin(angle), z))
        rings.append(ids)
    faces = []
    for a, b in zip(rings, rings[1:] + rings[:1]):
        if len(a) == len(b) == 1:
            continue
        for i in range(SEGMENTS):
            j = (i + 1) % SEGMENTS
            if len(a) == 1:
                faces.append((a[0], b[j], b[i]))
            elif len(b) == 1:
                faces.append((a[i], a[j], b[0]))
            else:
                faces.append((a[i], a[j], b[j], b[i]))
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    mesh.update()
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    if bm.calc_volume(signed=True) < 0:
        bmesh.ops.reverse_faces(bm, faces=list(bm.faces))
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    obj.data.materials.append(mat)
    return obj


def outer_rows(radius, height, chamfer=0.35):
    return [(0, radius - chamfer), (chamfer, radius),
            (height - chamfer, radius), (height, radius - chamfer)]


def male_rows(height):
    return [(height + z, lambda a, z=z: male(z, a))
            for z in samples(0, MALE_HEIGHT, (0.8, 3.65, 4.45))]


def socket_rows(clearance):
    return [(z, lambda a, z=z: female(z, a, clearance))
            for z in reversed(samples(0, SOCKET_DEPTH, (0.8, 4.4, 4.8)))]


def module(diameter, height, clearance, mat):
    radius = diameter / 2
    if not 64 <= diameter <= 68 or height < 8 or not 0.15 <= clearance <= 0.45:
        raise ValueError("Supported prototype range: OD 64..68, H >= 8, radial clearance .15...45 mm")
    rows = outer_rows(radius, height) + male_rows(height)
    rows += [(height + MALE_HEIGHT, BORE + 0.2),
             (height + MALE_HEIGHT - 0.2, BORE), (height, BORE)]
    for z in reversed(samples(SOCKET_DEPTH, height)):
        if z == height:
            continue
        r = min(radius - 2.4, ROOT + clearance + z - SOCKET_DEPTH, BORE + height - z)
        rows.append((z, r))
    rows += socket_rows(clearance)[1:]
    return surface(f"module_D{diameter:g}_H{height:g}_C{clearance:.2f}", rows, mat)


def base(mat):
    rows = outer_rows(45, 4, 0.6) + male_rows(4)
    rows += [(4 + MALE_HEIGHT, BORE + 0.2), (4 + MALE_HEIGHT - 0.2, BORE),
             (2, BORE), (2, 0), (0, 0)]
    return surface("base_D90", rows, mat)


def lid(diameter, clearance, mat):
    rows = outer_rows(diameter / 2, 7)
    rows += [(7, 0), (SOCKET_DEPTH, 0)] + socket_rows(clearance)
    return surface(f"lid_D{diameter:g}_C{clearance:.2f}", rows, mat)


def coupon(clearance, mat):
    rows = outer_rows(33, 6)
    rows += [(6, ROOT + clearance)] + socket_rows(clearance)
    return surface(f"fit_female_C{clearance:.2f}", rows, mat)


def male_coupon(mat):
    rows = outer_rows(33, 2) + male_rows(2)
    rows += [(2 + MALE_HEIGHT, BORE + 0.2), (2 + MALE_HEIGHT - 0.2, BORE), (0, BORE)]
    return surface("fit_male", rows, mat)


def check_mesh(obj):
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    invalid = sum(not e.is_manifold or not e.is_contiguous for e in bm.edges)
    degenerate = sum(f.calc_area() < 1e-10 for f in bm.faces)
    todo = set(bm.verts)
    components = 0
    while todo:
        components += 1
        stack = [todo.pop()]
        while stack:
            v = stack.pop()
            for edge in v.link_edges:
                neighbor = edge.other_vert(v)
                if neighbor in todo:
                    todo.remove(neighbor)
                    stack.append(neighbor)
    volume = bm.calc_volume(signed=True)
    bm.free()
    assert invalid == degenerate == 0 and components == 1 and volume > 0, obj.name
    coords = [v.co for v in obj.data.vertices]
    dimensions = [max(v[i] for v in coords) - min(v[i] for v in coords) for i in range(3)]
    return {"name": obj.name, "nonmanifold_or_inconsistent_edges": invalid,
            "degenerate_faces": degenerate, "components": components,
            "solid_volume_mm3": round(volume, 2), "bounds_mm": [round(d, 3) for d in dimensions]}


def export_stl(obj, flip=False):
    mesh = obj.data
    mesh.calc_loop_triangles()
    top = max(v.co.z for v in mesh.vertices)
    with (OUT / (obj.name + ".stl")).open("wb") as f:
        f.write(b"RBP v2; units mm; prototype".ljust(80, b"\0"))
        f.write(struct.pack("<I", len(mesh.loop_triangles)))
        for triangle in mesh.loop_triangles:
            points = [mesh.vertices[i].co.copy() for i in triangle.vertices]
            if flip:
                points = [Vector((p.x, -p.y, top - p.z)) for p in points]
            normal = (points[1] - points[0]).cross(points[2] - points[0]).normalized()
            values = list(normal) + [v for point in points for v in point]
            f.write(struct.pack("<12fH", *values, 0))


def check_export(obj, expected):
    path = OUT / (obj.name + ".stl")
    low, high = [float("inf")] * 3, [float("-inf")] * 3
    volume_terms = []
    with path.open("rb") as f:
        f.read(80)
        count = struct.unpack("<I", f.read(4))[0]
        assert path.stat().st_size == 84 + 50 * count
        for _ in range(count):
            data = struct.unpack("<12fH", f.read(50))
            points = [data[i:i + 3] for i in (3, 6, 9)]
            # Python doubles avoid cancellation in float32 vector operations.
            a, b, c = points
            volume_terms.append((a[0] * (b[1] * c[2] - b[2] * c[1])
                                 + a[1] * (b[2] * c[0] - b[0] * c[2])
                                 + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6)
            for point in points:
                for axis in range(3):
                    low[axis] = min(low[axis], point[axis])
                    high[axis] = max(high[axis], point[axis])
    volume = math.fsum(volume_terms)
    bounds = [high[i] - low[i] for i in range(3)]
    assert abs(low[2]) < 1e-5, (path, low)
    assert all(abs(a - b) < 0.001 for a, b in zip(bounds, expected["bounds_mm"])), path
    assert abs(volume - expected["solid_volume_mm3"]) < 0.1, (path, volume)
    return {"triangles": count, "bounds_mm": [round(v, 3) for v in bounds],
            "bottom_z_mm": round(low[2], 6), "signed_volume_mm3": round(volume, 2)}


def check_motion(clearance):
    minimum = float("inf")
    for k in range(97):
        lift = MALE_HEIGHT * k / 96
        rotation = TAU * lift / PITCH
        for z in samples(lift, MALE_HEIGHT):
            for i in range(128):
                theta = TAU * i / 128
                gap = female(z - lift, theta - rotation, clearance) - male(z, theta)
                minimum = min(minimum, gap)
    assert minimum >= clearance - 1e-8, minimum
    # Straight extraction must encounter thread overlap, rather than a slip fit.
    straight = min(female(z - 0.9, TAU * i / 128, clearance) - male(z, TAU * i / 128)
                   for z in samples(0.9, MALE_HEIGHT) for i in range(128))
    assert straight < 0, straight
    return {"sampled_helical_path_min_radial_gap_mm": round(minimum, 6),
            "straight_pull_at_0.9mm_min_gap_mm": round(straight, 6),
            "note": "Analytic nominal geometry; does not validate printed fit, strength or wear."}


def duplicate(source, name, location):
    obj = source.copy()
    obj.name = name
    bpy.context.scene.collection.objects.link(obj)
    obj.location = location
    return obj


def set_camera(location, target, scale):
    scene = bpy.context.scene
    camera = scene.camera
    camera.location = location
    camera.rotation_euler = (Vector(target) - camera.location).to_track_quat("-Z", "Y").to_euler()
    camera.data.type = "ORTHO"
    camera.data.ortho_scale = scale


def build(args):
    OUT.mkdir(parents=True, exist_ok=True)
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 0.001
    scene.unit_settings.length_unit = "MILLIMETERS"
    white = material("Porcelain white polymer", (0.79, 0.82, 0.82))
    dark = material("Graphite polymer", (0.14, 0.16, 0.17))
    colors = [material("Band teal", (0.015, 0.43, 0.35)),
              material("Band coral", (0.83, 0.12, 0.16)),
              material("Band yellow", (0.97, 0.66, 0.025))]
    body = module(args.diameter, args.height, args.clearance, white)
    foot = base(dark)
    cap = lid(args.diameter, args.clearance, dark)
    parts = [body, foot, cap, male_coupon(white)] + [coupon(c, white) for c in (0.2, 0.3, 0.4)]
    validation = {"parts": [], "motion": {}, "variants": []}
    for obj in parts:
        record = check_mesh(obj)
        export_stl(obj, flip=(obj == cap))
        record["exported_stl"] = check_export(obj, record)
        validation["parts"].append(record)
    for c in (0.2, 0.3, 0.4, args.clearance):
        validation["motion"][str(c)] = check_motion(c)
    for diameter in (64, 66, 68):
        for height in (8, 10, 12, 15, 20, 21):
            if (diameter, height) == (args.diameter, args.height):
                validation["variants"].append(check_mesh(body))
                continue
            variant = module(diameter, height, args.clearance, white)
            record = check_mesh(variant)
            if (diameter, height) in ((64, 10), (66, 10), (68, 10)):
                export_stl(variant)
                record["exported_stl"] = check_export(variant, record)
            validation["variants"].append(record)
            bpy.data.objects.remove(variant, do_unlink=True)
    (OUT / "validation.json").write_text(json.dumps(validation, indent=2) + "\n")
    (OUT / "parameters.json").write_text(json.dumps({
        "diameter_mm": args.diameter, "body_height_mm": args.height,
        "radial_clearance_mm": args.clearance, "thread_root_diameter_mm": 2 * ROOT,
        "thread_major_diameter_mm": 2 * (ROOT + DEPTH), "pitch_mm": PITCH,
        "male_height_mm": MALE_HEIGHT, "socket_depth_mm": SOCKET_DEPTH,
        "prototype_only": True}, indent=2) + "\n")

    for obj in parts:
        obj.hide_render = True
        obj.hide_set(True)
    display = []
    display.append(duplicate(foot, "Display_base", (-48, 0, 0)))
    for i in range(3):
        display.append(duplicate(body, f"Display_module_{i+1}", (-48, 0, 4 + args.height * i)))
        r = args.diameter / 2
        width = min(20, max(3, args.height - 0.7))
        band = surface(f"VISUAL_ONLY_band_{i+1}",
                       [(0, r), (0, r + 1.6), (width, r + 1.6), (width, r)], colors[i])
        band.location = (-48, 0, 4 + args.height * i + (args.height - width) / 2)
        band["not_for_printing"] = True
        display.append(band)
    display.append(duplicate(cap, "Display_lid", (-48, 0, 4 + 3 * args.height)))
    display.append(duplicate(body, "Exploded_lower", (52, 0, 0)))
    display.append(duplicate(body, "Exploded_upper", (52, 0, args.height + 18)))
    for obj in display:
        obj.hide_render = False
        obj.hide_set(False)
    bpy.ops.object.camera_add()
    scene.camera = bpy.context.object
    set_camera((155, -250, 175), (0, 0, 32), 205)
    scene.render.engine = "BLENDER_WORKBENCH"
    scene.display.shading.light = "STUDIO"
    scene.display.shading.studiolight_rotate_z = 0.35
    scene.display.shading.color_type = "MATERIAL"
    scene.display.shading.show_shadows = True
    scene.display.shading.show_cavity = True
    scene.display.shading.cavity_type = "BOTH"
    scene.display.shading.curvature_ridge_factor = 1.3
    scene.display.shading.background_type = "WORLD"
    scene.world.color = (0.82, 0.82, 0.82)
    scene.view_settings.view_transform = "Standard"
    scene.render.resolution_x = 1600
    scene.render.resolution_y = 1100
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                area.spaces.active.region_3d.view_perspective = "CAMERA"
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT / "rubber_band_pack_v2.blend"))
    if args.render:
        scene.render.filepath = str(OUT / "assembly.png")
        bpy.ops.render.render(write_still=True)
        for obj in display:
            obj.hide_render = True
        body.hide_render = False
        body.hide_set(False)
        set_camera((65, -90, 65), (0, 0, args.height / 2), 84)
        scene.render.filepath = str(OUT / "joint_top.png")
        bpy.ops.render.render(write_still=True)
        set_camera((65, -90, -50), (0, 0, args.height / 2), 84)
        scene.render.filepath = str(OUT / "joint_bottom.png")
        bpy.ops.render.render(write_still=True)
    print(json.dumps({"output": str(OUT), "validated_parts": len(validation["parts"]),
                      "validated_variants": len(validation["variants"]), "motion": validation["motion"]}))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--diameter", type=float, default=66)
    parser.add_argument("--height", type=float, default=21)
    parser.add_argument("--clearance", type=float, default=0.3)
    parser.add_argument("--render", action="store_true")
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    build(parser.parse_args(argv))
