"""Native editable reference geometry for the purchased XTR mount.

Origin Z=0 is the lower bearing plane: rim, ribs and two M10 seats.
Rib thickness 2, cavity depth 14, outer wall 4 and washers OD25 are owner
measurements. Two opposite rib bays have outer-edge spans38-39 at the rim;
the other eight are approximately34 (owner2026-12-05). A closed ten-bay
layout uses40 degree wide bays and35 degree other bays. This predicts38.79
and34.36 mm at the inner rim, including rib thickness. Web thickness5,
hub and ear profiles remain approximations. This is not a manufacturing model.
All geometry uses native Part primitives and booleans; no Python Proxy needed.
"""
import math
import FreeCAD as App


def rib_layout(sheet):
    wide = float(sheet.get('bracket_wide_rib_angle'))
    other = (180-wide)/4
    return [0, other, 2*other, 2*other+wide, 3*other+wide,
            180, 180+other, 180+2*other, 180+2*other+wide, 180+3*other+wide]


def update_xtr_rib_layout(doc, sheet):
    """Update the existing native rib/ear placements without replacing the body."""
    angles = rib_layout(sheet)
    def pose(o, angle, start, width):
        c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        o.setExpression('Placement.Base.x', f'({start})*{c:.14g}+({width})*{s:.14g}/2')
        o.setExpression('Placement.Base.y', f'({start})*{s:.14g}-({width})*{c:.14g}/2')
        o.Placement.Rotation = App.Rotation(App.Vector(0,0,1), angle)
    for i, angle in enumerate(angles):
        pose(doc.getObject('XTRRefRib%02d' % i), angle, '12', 'Params.bracket_rib_thickness')
    for i, angle in enumerate(angles[k] for k in (1,4,6,9)):
        c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        for prefix, radius in [('Ear','7'),('EarSlot','7-Params.bracket_wall_thickness')]:
            pose(doc.getObject('XTRRef'+prefix+str(i)+'Bridge'), angle, '52', '2*('+radius+')')
            for j, position in enumerate((52,61)):
                o = doc.getObject('XTRRef'+prefix+str(i)+'End'+str(j))
                o.setExpression('Placement.Base.x', str(position*c))
                o.setExpression('Placement.Base.y', str(position*s))
    doc.recompute()
    return angles


def create_xtr_reference(doc, sheet, group, existing=None):
    def obj(kind, name):
        o = doc.addObject(kind, 'XTRRef' + name)
        group.addObject(o)
        return o

    def expression(o, key, value):
        o.setExpression(key, value)

    def cylinder(name, radius, height, x='0', y='0', z='0'):
        o = obj('Part::Cylinder', name)
        for key, value in [('Radius', radius), ('Height', height),
                           ('Placement.Base.x', x), ('Placement.Base.y', y),
                           ('Placement.Base.z', z)]:
            expression(o, key, value)
        return o

    def fuse(name, shapes):
        o = obj('Part::MultiFuse', name)
        o.Shapes = shapes
        o.Refine = True
        return o

    def cut(name, base, tool):
        o = obj('Part::Cut', name)
        o.Base, o.Tool = base, tool
        o.Refine = True
        return o

    def radial_box(name, angle, start, length, width, height, z='0'):
        o = obj('Part::Box', name)
        c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        expression(o, 'Length', length)
        expression(o, 'Width', width)
        expression(o, 'Height', height)
        expression(o, 'Placement.Base.x', f'({start})*{c:.14g}+({width})*{s:.14g}/2')
        expression(o, 'Placement.Base.y', f'({start})*{s:.14g}-({width})*{c:.14g}/2')
        expression(o, 'Placement.Base.z', z)
        o.Placement.Rotation = App.Rotation(App.Vector(0, 0, 1), angle)
        return o

    def ear_capsule(name, angle, radius, height, z='0'):
        # Ear profile inferred from the photo, not measured for manufacture.
        c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        shapes = [radial_box(name + 'Bridge', angle, '52', '9',
                             '2*(' + radius + ')', height, z)]
        for i, position in enumerate((52, 61)):
            shapes.append(cylinder(name + 'End' + str(i), radius, height,
                                   str(position*c), str(position*s), z))
        return shapes

    depth = 'Params.bracket_recess_depth'
    total = depth + '+Params.bracket_thickness'
    radius = 'Params.bracket_diameter/2'
    wall = 'Params.bracket_wall_thickness'
    rib = 'Params.bracket_rib_thickness'
    outer = [cylinder('OuterBlank', radius, total)]
    holes = []
    angles = rib_layout(sheet)
    for i, angle in enumerate(angles[k] for k in (1,4,6,9)):
        outer += ear_capsule('Ear' + str(i), angle, '7', total)
        holes += ear_capsule('EarSlot' + str(i), angle, '7-' + wall,
                             total + '+2', '-1')
    shell = cut('HollowShell', fuse('OuterEnvelope', outer),
                cylinder('UndersideCavity', radius + '-' + wall, depth))

    ribs = [radial_box('Rib%02d' % i, angle, '12', radius + '-' + wall + '-12+0.5',
                       rib, depth)
            for i, angle in enumerate(angles)]
    hub = cut('CentralHub', cylinder('HubBlank', '13', depth),
              cylinder('HubRecess', '10', depth))
    seats = []
    for sign in (-1, 1):
        x = str(sign) + '*Params.mount_pitch/2'
        seats.append(cylinder('Seat' + str(sign).replace('-', 'Minus'),
                              'Params.mount_washer_diameter/2', depth, x))
        holes.append(cylinder('BoltHole' + str(sign).replace('-', 'Minus'),
                              'Params.mount_hole/2', total + '+2', x, z='-1'))
    base = fuse('ShellRibsAndSeats', [shell, hub] + ribs + seats)
    tool = fuse('ThroughHoles', holes)
    result = existing if existing is not None else doc.addObject('Part::Cut', 'BracketReference')
    if existing is None:
        group.addObject(result)
    result.Base, result.Tool = base, tool
    result.Refine = True
    doc.recompute()
    if App.GuiUp:
        for o in group.Group:
            if o.Name.startswith('XTRRef'):
                o.Visibility = False
        result.ViewObject.ShapeColor = (0.12, 0.13, 0.15)
    return result
