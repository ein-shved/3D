"""Capture the refined purchased mount and its underside in the assembly.

Standalone view shows the loose mount with its stock washers/nuts under the
bearing plane. In the actual assembly those washers/nuts are under the steel
plate. Preview objects never enter manufacturing exports.
"""
from pathlib import Path
import math
import FreeCAD as App
import FreeCADGui as Gui
import Part

ROOT = Path(__file__).resolve().parent
source = App.getDocument('CanisterMount')
preview = App.newDocument('XTR_UndersidePreview')


def item(name, shape, colour):
    o = preview.addObject('Part::Feature', name)
    o.Shape = shape
    o.ViewObject.ShapeColor = colour
    return o


def camera(view, target, direction, xaxis, height):
    z = App.Vector(direction);z.normalize()
    rotation = App.Rotation(xaxis, z.cross(xaxis), z, 'ZXY')
    position = target + z*500
    axis = rotation.Axis
    view.setCamera('#Inventor V2.1 ascii\nOrthographicCamera { position %g %g %g orientation %g %g %g %g nearDistance 1 farDistance 1200 aspectRatio 1 focalDistance 500 height %g }' %
                   (position.x, position.y, position.z, axis.x, axis.y, axis.z, rotation.Angle, height))
    Gui.updateGui();view.redraw()


try:
    item('XTRMount', source.BracketReference.Shape.copy(), (0.18, 0.19, 0.21))
    for sign, suffix in [(-1, 'Minus1'), (1, '1')]:
        washer = source.getObject('MountWasher_A' + suffix).Shape.copy()
        # Move the installed washer up to the underside of the loose mount.
        washer.translate(App.Vector(0, 0, -float(source.Params.get('plate_bottom'))))
        item('StockWasher' + suffix, washer, (0.78, 0.80, 0.83))
        nut = source.getObject('MountNut_A' + suffix).Shape.copy()
        nut.translate(App.Vector(0, 0, -float(source.Params.get('plate_bottom'))))
        item('StockNut' + suffix, nut, (0.68, 0.70, 0.74))
        x = sign*float(source.Params.get('mount_pitch'))/2
        item('StockStud' + suffix, Part.makeCylinder(5, 45, App.Vector(x, 0, -26)),
             (0.65, 0.67, 0.71))
    preview.recompute()
    view = Gui.activeDocument().activeView()
    camera(view, App.Vector(0, 0, 0), App.Vector(0, 0, -1), App.Vector(0, 1, 0), 155)
    view.saveImage(str(ROOT/'previews/xtr_underside.png'), 1300, 1300, 'White')
    camera(view, App.Vector(0, 0, 0), App.Vector(.25, -.45, -1), App.Vector(0, 1, 0), 165)
    view.saveImage(str(ROOT/'previews/xtr_underside_oblique.png'), 1500, 1300, 'White')
    # Dimensional trial only: M8 pitch45, two rows50 apart, not a released part.
    # Each nut is mirrored to give the most favourable flat orientation at its rib.
    for o in preview.Objects:
        if o.Name != 'XTRMount':o.Visibility = False
    preview.XTRMount.ViewObject.Transparency = 65
    plate = Part.makeBox(92.71, 64, 4, App.Vector(-92.71/2, -32, -8))
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = sx*22.5, sy*25
            plate = plate.cut(Part.makeCylinder(4.5, 4, App.Vector(x,y,-8)))
            pts = [App.Vector(sx*(22.5+13/math.sqrt(3)*math.cos(math.radians(35)+i*math.pi/3)),
                              sy*(25+13/math.sqrt(3)*math.sin(math.radians(35)+i*math.pi/3)),
                              -2.4) for i in range(6)]
            nut = Part.Face(Part.makePolygon(pts+[pts[0]])).extrude(App.Vector(0,0,6.5))
            nut = nut.cut(Part.makeCylinder(4.3,6.5,App.Vector(x,y,-2.4)))
            item('TrialM8Nut%d%d' % (sx+1,sy+1),nut,(0.9,0.2,0.12))
            washer = Part.makeCylinder(8,1.6,App.Vector(x,y,-4)).cut(
                Part.makeCylinder(4.2,1.6,App.Vector(x,y,-4)))
            item('TrialM8Washer%d%d' % (sx+1,sy+1),washer,(0.95,0.65,0.12))
        plate = plate.cut(Part.makeCylinder(5.5,4,App.Vector(sx*float(source.Params.get('mount_pitch'))/2,0,-8)))
    item('TrialPlate',plate,(0.45,0.65,0.85)).ViewObject.DisplayMode = 'Wireframe'
    # Washers below the nuts hide the hexagons in a true underside projection.
    # Keep only their circular outline so the rib-to-nut gap remains visible.
    for o in preview.Objects:
        if o.Name.startswith('TrialM8Washer'):o.ViewObject.DisplayMode = 'Wireframe'
    preview.recompute()
    camera(view, App.Vector(0,0,0), App.Vector(0,0,-1), App.Vector(0,1,0), 155)
    view.saveImage(str(ROOT/'previews/m8_nut_fit_trial.png'),1300,1300,'White')
finally:
    App.closeDocument(preview.Name)
    App.setActiveDocument(source.Name)

# Close-up of the actual installed A mount: expose it through the underside.
visibility = {o.Name: o.ViewObject.Visibility for o in source.Objects if o.ViewObject}
try:
    for o in source.Objects:
        if o.ViewObject:
            o.ViewObject.Visibility = False
    show = ['XTRMount_A', 'InstalledUpperA', 'InstalledLower0',
            'Spacer_AMinus1', 'Spacer_A1', 'LinerAt0_Top', 'LinerAt0_Bottom']
    for o in source.Hardware.Group:
        if o.Name.startswith(('ClampHead_0_', 'ClampShank_0_', 'ClampNut_0_',
                              'ClampWasher_0_', 'MountBolt_A', 'MountHead_A',
                              'MountNut_A', 'MountWasher_A')) and not o.Name.endswith(('Blank', 'Bore')):
            show.append(o.Name)
    for name in show:
        source.getObject(name).Visibility = True
    view = Gui.activeDocument().activeView()
    camera(view, App.Vector(0, 0, 15), App.Vector(.2, -.8, -.8), App.Vector(1, .2, 0), 155)
    view.saveImage(str(ROOT/'previews/xtr_installed_underside.png'), 1500, 1300, 'White')
finally:
    for name, visible in visibility.items():
        if source.getObject(name):source.getObject(name).ViewObject.Visibility = visible
    p = ROOT/'capture_views.py'
    exec(compile(p.read_text(), str(p), 'exec'), {'__file__': str(p), '__name__': '__main__'})
print('Saved refined XTR underside and installed detail views')
