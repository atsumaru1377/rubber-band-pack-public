"""M02: a common 66 mm half-open shell with a drop-in floor or inner spool.

The shell retains full male/female threads and needs support under the front
window roof. Inserts print upright on a flat bed and are placed at local Z=8.
The front window faces -Y. All dimensions are millimetres.
"""
import bmesh
import bpy

OUTER_RADIUS = 33.0
INNER_RADIUS = 30.6
FLOOR_RADIUS = 30.4
SEAT_Z = 8.0
FLOOR_THICKNESS = 2.0
WINDOW_BOTTOM = 10.0
TOP_COLLAR = 6.0
BARREL_RADIUS = 26.0
BARREL_WALL = 1.8


def weld(obj):
    bm = bmesh.new(); bm.from_mesh(obj.data)
    bmesh.ops.remove_doubles(bm, verts=list(bm.verts), dist=2e-5)
    bmesh.ops.dissolve_degenerate(bm, edges=list(bm.edges), dist=2e-5)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    bm.to_mesh(obj.data); bm.free()
    return obj


def make_shell(base, helpers, height, mat):
    rows = base.outer_rows(OUTER_RADIUS, height) + base.male_rows(height)
    rows += [(height + base.MALE_HEIGHT, base.BORE + .2),
             (height + base.MALE_HEIGHT - .2, base.BORE), (height, base.BORE),
             (height - 3.2, INNER_RADIUS), (SEAT_Z, INNER_RADIUS),
             (SEAT_Z, 28.8), (7.6, 28.8), (base.SOCKET_DEPTH, base.ROOT + .3)]
    obj = base.surface('half_open_shell', rows + base.socket_rows(.3)[1:], mat)
    cutter = helpers.sweep('front_window',
        [(-40, WINDOW_BOTTOM), (40, WINDOW_BOTTOM), (40, height - TOP_COLLAR), (-40, height - TOP_COLLAR)],
        [-40, 0], lambda x, z, y: (x, y, z), mat)
    helpers.boolean(obj, cutter, 'DIFFERENCE')
    return weld(obj)


def make_floor(base, mat):
    rows = base.outer_rows(FLOOR_RADIUS, FLOOR_THICKNESS, .25)
    rows += [(FLOOR_THICKNESS, 0), (0, 0)]
    return base.surface('drop_in_floor', rows, mat)


def make_spool_insert(base, height, mat):
    # Global bottom at 8, tape floor at 10, flat winding surface ends at H-14.
    # A four-millimetre 45-degree upper flange stays entirely within the shell.
    top = height - 18
    rows = [(0, FLOOR_RADIUS - .25), (.25, FLOOR_RADIUS),
            (FLOOR_THICKNESS - .25, FLOOR_RADIUS), (FLOOR_THICKNESS, FLOOR_RADIUS - .25),
            (FLOOR_THICKNESS, BARREL_RADIUS), (top - 4, BARREL_RADIUS),
            (top - .2, BARREL_RADIUS + 3.8), (top, BARREL_RADIUS + 3.6),
            (top, BARREL_RADIUS - BARREL_WALL + .2),
            (top - .2, BARREL_RADIUS - BARREL_WALL),
            (FLOOR_THICKNESS, BARREL_RADIUS - BARREL_WALL),
            (FLOOR_THICKNESS, 0), (0, 0)]
    return base.surface('inner_spool', rows, mat)
