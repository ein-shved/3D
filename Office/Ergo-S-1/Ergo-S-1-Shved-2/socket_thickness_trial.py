"""Native sketch/pad/ruled-loft trial at C4_R5; no production edits."""
from pathlib import Path
import json
import FreeCAD as App
import Part
import Sketcher


def polygon_sketch(doc, name, points, pose):
    sketch = doc.addObject('Sketcher::SketchObject', name)
    sketch.Placement = pose
    count = len(points)
    for i, a in enumerate(points):
        b = points[(i + 1) % count]
        sketch.addGeometry(Part.LineSegment(App.Vector(*a, 0), App.Vector(*b, 0)), False)
    for i in range(count):
        sketch.addConstraint(Sketcher.Constraint('Coincident', i, 2, (i + 1) % count, 1))
    for i, point in enumerate(points):
        for axis, value in enumerate(point):
            if abs(value) < 1e-10:
                constraint = Sketcher.Constraint('PointOnObject', i, 1, -2 if axis == 0 else -1)
            else:
                constraint = Sketcher.Constraint('DistanceX' if axis == 0 else 'DistanceY', i, 1, value)
            idx = sketch.addConstraint(constraint)
            sketch.renameConstraint(idx, ('X' if axis == 0 else 'Y') + str(i))
    sketch.recompute()
    return sketch


def build(source_doc, root):
    root = Path(root)
    out = root / 'Review-Thickness-435'
    out.mkdir(exist_ok=True)
    doc = App.newDocument('Socket_C4_R5_Thickness_Trial')
    doc.Label = 'Проба C4R5 — толщина 4,35 и ограниченный скос'
    params = doc.addObject('Spreadsheet::Sheet', 'TrialParameters')
    for row, (name, value) in enumerate([
        ('Opening', '14 mm'), ('PlateDepth', '4.35 mm'), ('LatchLand', '1.5 mm'),
        ('BevelWidth', '1.2 mm'), ('BridgeSag', '0.3 mm'), ('ToolTop', '3 mm'),
        ('ToolBottom', '10 mm'), ('RearExtension', '1 mm')], 1):
        params.set('A' + str(row), name)
        params.set('B' + str(row), value)
        params.setAlias('B' + str(row), name)
    params.recompute()
    depth = params.PlateDepth.Value
    pose = source_doc.Socket_C4_R5.Placement
    inv = pose.inverse()
    nxt = source_doc.Socket_C4_R4.Placement
    a = inv.multVec(nxt.multVec(App.Vector(0, -8.2, 0)))
    b = inv.multVec(nxt.multVec(App.Vector(0, -8.2, -1))) - a
    # The trial retains half the actual inter-row transition, so the new
    # vertical hole wall is visible beyond the nominal cell boundary.
    front = 12.0
    top_z = a.z * (front - 8.2) / (a.y - 8.2)
    def low_z(d):
        return -d + (a.z + b.z * d + d) * (front - 8.2) / (a.y + b.y * d - 8.2)
    side_points = [(-9.2, 0), (8.2, 0), (front, top_z),
                   (front, low_z(depth)), (8.2, -depth), (-9.2, -depth)]
    side_rotation = App.Rotation(App.Vector(0, 1, 0), App.Vector(0, 0, 1),
                                 App.Vector(1, 0, 0), 'ZXY')
    side_pose = pose.multiply(App.Placement(App.Vector(-8.2, 0, 0), side_rotation))
    side = polygon_sketch(doc, 'StockSideProfile', side_points, side_pose)
    side.Label = 'Профиль толщины и исходной перемычки к R4'
    for index in [4, 5]:
        side.setExpression('Constraints.Y' + str(index), '-TrialParameters.PlateDepth')
    depth_expr = 'TrialParameters.PlateDepth'
    expr = ('-' + depth_expr + ' + (' + repr(a.z) + ' mm + (' + repr(b.z) +
            ') * ' + depth_expr + ' + ' + depth_expr + ') * ' + repr(front - 8.2) +
            ' mm / (' + repr(a.y - 8.2) + ' mm + (' + repr(b.y) + ') * ' + depth_expr + ')')
    side.setExpression('Constraints.Y3', expr)
    side.recompute()
    body = doc.addObject('PartDesign::Body', 'SocketStock')
    body.addObject(side)
    pad = body.newObject('PartDesign::Pad', 'StockPad')
    pad.Label = 'Цельная полка — низ по параметру 4,35 мм'
    pad.Profile = side
    pad.Length = 16.7
    pad.recompute()
    body.Tip = pad
    body.recompute()
    assert pad.Shape.isValid() and len(pad.Shape.Solids) == 1
    profiles = []
    for name, z, half_y, zexpr, yexpr in [
        ('Entry', 3., 7., 'TrialParameters.ToolTop', 'TrialParameters.Opening / 2'),
        ('Latch', -1.5, 7., '-TrialParameters.LatchLand', 'TrialParameters.Opening / 2'),
        ('BevelEnd', -2.7, 8.2, '-(TrialParameters.LatchLand + TrialParameters.BevelWidth)',
         'TrialParameters.Opening / 2 + TrialParameters.BevelWidth'),
        ('Exit', -10., 8.2, '-TrialParameters.ToolBottom',
         'TrialParameters.Opening / 2 + TrialParameters.BevelWidth')]:
        pl = pose.multiply(App.Placement(App.Vector(0, 0, z), App.Rotation()))
        sk = polygon_sketch(doc, 'Cut_' + name,
                            [(-7., -half_y), (7.3, -half_y), (7.3, half_y), (-7., half_y)], pl)
        for index in [0, 3]:
            sk.setExpression('Constraints.X' + str(index), '-TrialParameters.Opening / 2')
        for index in [1, 2]:
            sk.setExpression('Constraints.X' + str(index),
                             'TrialParameters.Opening / 2 + TrialParameters.BridgeSag')
        for index in [0, 1]:
            sk.setExpression('Constraints.Y' + str(index), '-(' + yexpr + ')')
        for index in [2, 3]:
            sk.setExpression('Constraints.Y' + str(index), yexpr)
        # A local coordinate system keeps depth edits along the socket normal.
        sk.addProperty('App::PropertyDistance', 'LocalDepth', 'Socket')
        sk.setExpression('LocalDepth', zexpr)
        normal = pose.Rotation.multVec(App.Vector(0, 0, 1))
        for axis, origin, component in zip('xyz', pose.Base, normal):
            sk.setExpression('Placement.Base.' + axis,
                             repr(origin) + ' mm + (' + repr(component) + ') * LocalDepth')
        sk.recompute()
        profiles.append(sk)
    tool = doc.addObject('Part::Loft', 'SwitchCutout')
    tool.Label = 'Пояс → 45° до границы → перпендикулярная стенка'
    tool.Sections = profiles
    tool.Solid = True
    tool.Ruled = True
    tool.Closed = False
    tool.recompute()
    result = doc.addObject('Part::Cut', 'SocketTrial')
    result.Label = 'C4R5 — проба утолщения вниз'
    result.Base = body
    result.Tool = tool
    result.Refine = True
    result.recompute()
    result.Shape.check(True)
    assert result.Shape.isValid() and len(result.Shape.Solids) == 1
    local = result.Shape.copy()
    local.Placement = pose.inverse().multiply(local.Placement)
    # Verify a retained 4.35-mm side rim and the requested kink at 2.7 mm.
    thickness = local.common(Part.makeLine(App.Vector(-7.6, 0, -8), App.Vector(-7.6, 0, 1)))
    assert len(thickness.Edges) == 1 and abs(thickness.Edges[0].Length - 4.35) < 1e-7
    bevels = []
    verticals = []
    for index, face in enumerate(local.Faces, 1):
        if not isinstance(face.Surface, Part.Plane):
            continue
        n = face.normalAt(0, 0)
        if abs(abs(n.y) - 2 ** -.5) < 1e-6 and abs(abs(n.z) - 2 ** -.5) < 1e-6:
            bevels.append(index)
        if abs(abs(n.y) - 1) < 1e-7 and abs(face.CenterOfMass.y - 8.2) < 1e-6:
            verticals.append(index)
    assert len(bevels) == 2 and len(verticals) == 1
    for face_index in bevels:
        zs = [v.Point.z for v in local.Faces[face_index - 1].Vertexes]
        assert abs(min(zs) + 2.7) < 1e-7 and abs(max(zs) + 1.5) < 1e-7
    summary = dict(socket='C4_R5', plate_depth_mm=4.35, latch_land_mm=1.5,
                   bevel_width_mm=1.2, bevel_angle_deg=45, bevel_end_depth_mm=2.7,
                   vertical_extension_mm=1.65, source_edge='BaseLeftRimFlatten.Edge474',
                   stop_local_y_mm=8.2, native_history=['StockSideProfile', 'StockPad',
                   'Cut_Entry', 'Cut_Latch', 'Cut_BevelEnd', 'Cut_Exit', 'SwitchCutout', 'SocketTrial'],
                   bevel_faces=bevels, front_vertical_faces=verticals,
                   faces=len(result.Shape.Faces), volume_mm3=result.Shape.Volume,
                   valid=True, single_solid=True, production_modified=False)
    (out / 'trial-report.json').write_text(json.dumps(summary, indent=2) + '\n')
    for obj in [side, body, pad, tool] + profiles:
        obj.Visibility = False
    result.ViewObject.ShapeColor = (0.60, 0.70, 0.79)
    result.ViewObject.LineColor = (0.18, 0.23, 0.28)
    result.Visibility = True
    return doc, result, summary, out
