"""Three-piece removable manual winder for the unchanged M02 shell.

No spring, flexure, centre axle or extra hardware. The bottom flange runs in
a shallow annular cup. Remove the cartridge from its shell to wind by hand.
"""
from generate_collection_m02 import weld


def make_carrier(base, mat):
    # 1.4 mm guide wall; .30 mm radial running gap to the 57.4 mm flange.
    # Small central land supports the rotor .30 mm above the large flat floor.
    rows = [(0, 30.15), (.25, 30.4), (4.35, 30.4), (4.6, 30.15),
            (4.6, 29.2), (4.4, 29), (2, 29), (2, 8),
            (2.3, 7.7), (2.3, 6.3), (2, 6), (2, 0), (0, 0)]
    return base.surface('reel_carrier', rows, mat)


def cylinder(base, radius, bottom, top, mat, name):
    obj = base.surface(name, [(bottom, radius), (top, radius), (top, 0), (bottom, 0)], mat)
    return obj


def make_rotor(base, helpers, height, mat):
    top = height - 22
    obj = base.surface('reel_rotor', [(0, 28.45), (.25, 28.7), (1.75, 28.7),
        (2, 28.45), (2, 14), (top - .25, 14), (top, 13.75), (top, 0), (0, 0)], mat)
    # Tape lies in the Y/Z plane. A closed floor ties the two solid prongs.
    slit = helpers.sweep('tape_slit', [(-.4, 2), (.4, 2), (.4, top + 1), (-.4, top + 1)],
                         [-16, 16], lambda x, z, y: (x, y, z), mat)
    helpers.boolean(obj, slit, 'DIFFERENCE')
    for x in (-8, 8):
        hole = cylinder(base, 2.2, top - 3.6, top + 1, mat, 'cap_socket')
        hole.location.x = x
        helpers.boolean(obj, hole, 'DIFFERENCE')
    return weld(obj)


def make_cap(base, helpers, mat):
    # Assembled flange bottom is Z=0, pins point down. Export upside down:
    # the entire flange rests on the bed and the two short pins grow upwards.
    obj = base.surface('reel_cap', [(0, 28.45), (.25, 28.7), (2.15, 28.7),
        (2.4, 28.45), (2.4, 0), (0, 0)], mat)
    for x in (-8, 8):
        pin = base.surface('cap_pin', [(-3, 1.65), (-2.65, 2), (.1, 2), (.1, 0), (-3, 0)], mat)
        pin.location.x = x
        helpers.boolean(obj, pin, 'UNION')
    return weld(obj)
