"""R4: continuous J stem replaces the stepped outer block; B1 receiver unchanged."""
import gzip
import hashlib
import importlib.util
import json
import math
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Vector
from mathutils.geometry import tessellate_polygon

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'designs/hook_r04'
spec = importlib.util.spec_from_file_location('r3_geometry', ROOT / 'scripts/generate_hook_r03_w12.py')
r3 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(r3)
base, h, b1, r2, geometry = r3.base, r3.h, r3.b1, r3.r2, r3.geometry


def j_profile(extension=0):
    center = 40.3 + extension
    profile = [(33.1, 20.3), (36.3 + extension, 20.3), (36.3 + extension, 8)]
    profile += [(center + 4 * math.cos(math.radians(a)), 8 + 4 * math.sin(math.radians(a)))
                for a in range(185, 406, 5)]
    profile += [(center + 7.2 * math.cos(math.radians(a)), 8 + 7.2 * math.sin(math.radians(a)))
                for a in range(45, -181, -5)]
    if extension:
        profile.append((33.1, 8))
    return profile


def make_hook(clearance, mat, extension=0):
    if clearance not in (.05, .1) or not 0 <= extension <= 20:
        raise ValueError('Supported clearances .05/.10 mm and extension 0..20 mm')
    sections = [-6 + 12 * i / 48 for i in range(49)]
    mapper = lambda radius, z, y: (math.sqrt(radius * radius - y * y), y, z)
    obj = h.sweep('r04_receiver', b1.shoe_profile(clearance), sections, mapper, mat)
    guide = h.sweep('retained_guide_faces', [(33 + clearance, 3.4), (36, 3.4),
                    (36, 20.3), (33 + clearance, 20.3)], sections, mapper, mat)
    h.boolean(obj, guide)
    stem = h.sweep('continuous_j_stem', j_profile(extension), [-6, 6], lambda x, z, y: (x, y, z), mat)
    h.boolean(obj, stem)
    for i in range(2 if clearance == .1 else 1):
        circle = [(34.1 + 1.2 * i + .4 * math.cos(a * math.tau / 24),
                   18.6 + .4 * math.sin(a * math.tau / 24)) for a in range(24)]
        cutter = h.sweep('recessed_size_identifier', circle, [5.65, 6.1], lambda x, z, y: (x, y, z), mat)
        h.boolean(obj, cutter, 'DIFFERENCE')
    r2.c1.weld(obj)
    obj.name = f'rbp_hook_r04_w12_c{round(clearance * 100):03d}'
    return obj


def verify(rail, new, old):
    rail_tree = h.tree(rail)
    for i in range(61):
        assert not h.collide(rail_tree, new, Matrix.Translation((i * .25, 0, 0))), ('insertion', i)
    for degrees in range(360):
        assert not h.collide(rail_tree, new, Matrix.Rotation(math.radians(degrees), 4, 'Z')), ('circle', degrees)
    for z in (-21, 21):
        neighbor = h.tree(rail, Matrix.Translation((0, 0, z)))
        assert not h.collide(neighbor, new, Matrix.Rotation(math.pi, 4, 'Z')), ('neighbor', z)
    tree = h.tree(new)
    points = [v.co for v in old.data.vertices if math.hypot(v.co.x, v.co.y) <= 33.10001]
    errors = [tree.find_nearest(point)[3] for point in points]
    assert max(errors) < 2e-5, max(errors)
    search = r2.search_3d(rail_tree, new)
    assert not search['escape_found']
    return {'entry_samples': 61, 'circle_samples': 360, 'neighbor_offsets_mm': [-21, 21],
            'old_contact_vertices_sampled': len(points), 'maximum_contact_vertex_deviation_mm': max(errors),
            'rigid_search': search,
            'scope': 'Discrete mesh geometry checks, not continuous escape proof or load rating.'}


def export_physics(rail, hook):
    assets = OUT / 'physics/assets'
    assets.mkdir(parents=True, exist_ok=True)
    for name, obj in [('rail', rail), ('R4_C010', hook)]:
        vertices, faces = geometry.arrays(obj)
        np.savez_compressed(assets / (name + '_mesh.npz'), vertices=vertices, faces=faces)
    cells = geometry.profile_cells(b1.shoe_profile(.1))
    cells += geometry.profile_cells([(33.1, 3.4), (36, 3.4), (36, 20.3), (33.1, 20.3)])
    vectors = [Vector((x, z, 0)) for x, z in j_profile()]
    for tri in tessellate_polygon([vectors]):
        points = [vectors[v] if isinstance(v, int) else v for v in tri]
        cells.append([[v.x, y, v.y] for y in (-6, 6) for v in points])
    with gzip.open(assets / 'R4_C010_cells.json.gz', 'wt') as stream:
        json.dump(cells, stream)
    (OUT / 'physics/geometry.json').write_text(json.dumps({'units': 'mm', 'models': [{
        'name': 'R4_C010', 'clearance_mm': .1, 'guide': True,
        'mesh': 'R4_C010_mesh.npz', 'cells': 'R4_C010_cells.json.gz',
        'J_width_mm': 12, 'receiver_width_mm': 12,
        'load_attachment_point_mm': [40.3, -1, 4], 'convex_cell_count': len(cells)}]}, indent=2) + '\n')


def build():
    OUT.mkdir(parents=True, exist_ok=True)
    base.OUT = OUT
    bpy.ops.object.select_all(action='SELECT')
    bpy.ops.object.delete(use_global=False)
    scene = bpy.context.scene
    scene.unit_settings.system = 'METRIC'
    scene.unit_settings.scale_length = .001
    scene.unit_settings.length_unit = 'MILLIMETERS'
    gray = base.material('Previous R3 C0.10', (.63, .67, .65))
    green = base.material('Integrated R4 C0.10', (.025, .4, .3))
    rail = r2.read_rail(gray)
    old = r3.make_hook(.1, 2, gray)
    new = make_hook(.1, green)
    old_check, new_check = base.check_mesh(old), base.check_mesh(new)
    report = {'revision': 'R4', 'clearance_mm': .1, 'previous': old_check, 'current': new_check,
              'motion': verify(rail, new, old), 'physical_print_verified': False}
    printed = h.print_copy(new, Matrix.Rotation(math.pi / 2, 4, 'X'))
    new.name += '_source'
    printed.name = 'rbp_hook_r04_w12_c010'
    r2.c1.weld(printed)
    check = base.check_mesh(printed)
    base.export_stl(printed)
    check['stl'] = base.check_export(printed, check)
    report['export'] = check
    report['solid_volume_reduction_percent'] = round(100 * (1 - new_check['solid_volume_mm3'] / old_check['solid_volume_mm3']), 1)
    (OUT / 'validation.json').write_text(json.dumps(report, indent=2) + '\n')
    (OUT / 'parameters.json').write_text(json.dumps({'revision': 'r04', 'width_mm': 12,
        'clearance_mm': .1, 'j_inner_radius_mm': 4, 'j_wall_mm': 3.2,
        'j_center_radius_mm': 40.3, 'previous_j_center_radius_mm': 43.6,
        'guide_z_range_mm': [3.4, 20.3], 'identification_dots': 2,
        'print_orientation': 'side down; 12 mm high; z_min=0'}, indent=2) + '\n')
    export_physics(rail, new)
    b1.OUT = OUT
    b1.setup_render()
    b1.hide_meshes()
    h.show(rail, 'Existing_B1_rail')
    h.show(new, 'Integrated_hook_installed', angle=-50)
    h.show(new, 'Integrated_hook_separate', (12, 0, 0))
    base.set_camera((140, -170, 110), (9, 0, 10), 110)
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT / 'hook_r04.blend'))
    b1.render('r04_on_b1', (140, -170, 110), (9, 0, 10), 110)
    b1.hide_meshes()
    h.show(old, 'Previous_gray', (-16, 0, 0))
    h.show(new, 'New_green', (16, 0, 0))
    b1.render('r03_r04_comparison', (41, -145, 40), (41, 0, 10), 79)
    b1.hide_meshes()
    h.show(printed, 'Print_orientation')
    b1.render('r04_print_orientation', (72, -82, 91), (10, 9, 6), 44)
    paths = sorted((ROOT / 'scripts').glob('generate_*.py'))
    (OUT / 'manifest.json').write_text(json.dumps({'sources_sha256': {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
        'stl_sha256': {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in OUT.glob('*.stl')},
        'input_rail_sha256': hashlib.sha256(r2.RAIL_STL.read_bytes()).hexdigest()}, indent=2) + '\n')
    print(json.dumps(report, indent=2), flush=True)


if __name__ == '__main__':
    build()
