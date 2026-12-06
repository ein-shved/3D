"""Two compact M4 mounting ears; regenerate after rebuilding the wrist fill."""
import math
import FreeCAD as App
import Part
import Sketcher


def build_mounts(doc):
    body = doc.Body
    previous_tip = body.Tip
    normal = doc.WristMountLayout.PlaneNormal
    height = doc.WristMountLayout.PlaneOffset.Value
    xaxis = App.Vector(1, 0, 0) - normal * normal.x
    xaxis.normalize()
    yaxis = normal.cross(xaxis)
    placement = App.Placement(normal * height, App.Rotation(xaxis, yaxis, normal, 'ZXY'))
    inverse = placement.inverse()

    profile = doc.getObject('WristFlangeProfile')
    if profile is None:
        profile = body.newObject('Sketcher::SketchObject', 'WristFlangeProfile')
    profile.Label = 'M4 ears — rounded outline'
    # The user's Sketch marks a direction only. Its geometry is preserved.
    if 'OutlineReference' in profile.PropertiesList:
        profile.removeProperty('OutlineReference')
    for prop, value, description in [
        ('EarRadius', 6., 'Outer radius; leaves 3.75 mm around the 4.5 mm hole.'),
        ('RootBlend', 1., 'Concave root blend in the shelf plane.'),
        ('HoleOffset', 3., 'Hole centre beyond the original lower continuation edge.'),
        ('RootOverlap', 3., 'Full-depth overlap inside the shelf; preserves the complete ring around the hole.')]:
        if prop not in profile.PropertiesList:
            profile.addProperty('App::PropertyLength', prop, 'Mounting ears', description)
            setattr(profile, prop, value)
    radius = profile.EarRadius.Value
    blend = profile.RootBlend.Value
    offset = profile.HoleOffset.Value
    overlap = profile.RootOverlap.Value
    assert radius > 2.25 and blend > 0 and offset >= blend
    assert overlap >= radius-offset, 'Overlap must include the complete circular ring.'
    while profile.GeometryCount:
        profile.delGeometry(profile.GeometryCount - 1)
    profile.Placement = placement
    centres = []
    roots = []
    for column in (1, 4):
        guide = doc.getObject('WristContinuation_C%d' % column)
        ends = [v.Point for v in guide.Shape.Vertexes
                if abs(normal.dot(v.Point) - height) < 1e-6]
        assert len(ends) == 2
        ends.sort(key=lambda p: p.x)
        a, b = [inverse.multVec(p) for p in ends]
        tangent = b - a
        length = tangent.Length
        tangent.normalize()
        outward = App.Vector(tangent.y, -tangent.x, 0)
        midpoint = (a + b) * .5
        assert length > 2 * (radius + blend)

        def point(u, v):
            p = midpoint + tangent * u + outward * v
            return App.Vector(p.x, p.y, 0)

        r, f, d = radius, blend, offset
        q = math.sqrt(.5)
        geometry = [
            Part.LineSegment(point(-r-f, -overlap), point(-r-f, 0)),
            Part.Arc(point(-r-f, 0), point(-r-f+f*q, f-f*q), point(-r, f)),
            Part.LineSegment(point(-r, f), point(-r, d)),
            Part.Arc(point(-r, d), point(0, d+r), point(r, d)),
            Part.LineSegment(point(r, d), point(r, f)),
            Part.Arc(point(r, f), point(r+f-f*q, f-f*q), point(r+f, 0)),
            Part.LineSegment(point(r+f, 0), point(r+f, -overlap)),
            Part.LineSegment(point(r+f, -overlap), point(-r-f, -overlap)),
        ]
        for g in geometry:
            index = profile.addGeometry(g, False)
            profile.addConstraint(Sketcher.Constraint('Block', index))
        centres.append(point(0, d))
        roots.append({'column': column, 'root_width_mm': 2*(r+f),
                      'projection_mm': d+r, 'centre_world': list(placement.multVec(centres[-1]))})

    pad = doc.getObject('WristFlange')
    if pad is None:
        pad = body.newObject('PartDesign::Pad', 'WristFlange')
    pad.Label = 'M4 ears — panel thickness'
    pad.Profile = profile
    pad.setExpression('Length', 'MainParameters.PlateDepth')
    pad.Reversed = True
    pad.Refine = True
    doc.recompute()
    assert pad.Shape.isValid() and len(pad.Shape.Solids) == 1, pad.getStatusString()

    holes = doc.getObject('WristBoltHoles')
    if holes is None:
        holes = body.newObject('Sketcher::SketchObject', 'WristBoltHoles')
    holes.Label = 'Two M4 clearance holes — diameter 4.5 mm'
    while holes.GeometryCount:
        holes.delGeometry(holes.GeometryCount-1)
    holes.Placement = placement
    for centre in centres:
        index = holes.addGeometry(Part.Circle(centre, App.Vector(0, 0, 1), 2.25), False)
        holes.addConstraint(Sketcher.Constraint('DistanceX', index, 3, centre.x))
        holes.addConstraint(Sketcher.Constraint('DistanceY', index, 3, centre.y))
        holes.addConstraint(Sketcher.Constraint('Diameter', index, 4.5))
    pocket = doc.getObject('WristBoltPocket')
    if pocket is None:
        pocket = body.newObject('PartDesign::Pocket', 'WristBoltPocket')
    pocket.Label = 'M4 through holes'
    pocket.Profile = holes
    pocket.setExpression('Length', 'MainParameters.PlateDepth')
    pocket.Reversed = False
    pocket.Refine = True
    body.Tip = pocket
    doc.recompute()
    assert pocket.Shape.isValid() and len(pocket.Shape.Solids) == 1, pocket.getStatusString()
    for ob in (doc.MainBase, doc.BaseFeature, profile, pad, holes):
        ob.Visibility = False
    if doc.getObject('Sketch'):
        doc.Sketch.Visibility = False
    body.Visibility = True
    pocket.Visibility = True
    colours = []
    for face in pocket.Shape.Faces:
        u0, u1, v0, v1 = face.ParameterRange
        n = face.normalAt((u0+u1)/2, (v0+v1)/2)
        cap = n.dot(normal) > 1-1e-8 and abs(normal.dot(face.CenterOfMass)-height) < 1e-7
        colours.append((.95, .85, .4) if cap else (.72, .79, .87))
    pocket.ViewObject.DiffuseColor = colours
    pocket.ViewObject.DisplayMode = 'Flat Lines'
    if previous_tip and previous_tip.Name not in ('BaseFeature', 'WristFlange', 'WristBoltPocket'):
        body.Tip = previous_tip
        pocket.Visibility = False
        previous_tip.Visibility = True
        doc.recompute()
    return {'holes': roots, 'hole_diameter_mm': 4.5, 'ear_radius_mm': radius,
            'thickness_mm': pad.Length.Value, 'minimum_radial_material_mm': radius-2.25,
            'solid_count': len(pocket.Shape.Solids), 'shell_count': len(pocket.Shape.Shells),
            'valid': pocket.Shape.isValid(), 'base_volume_mm3': pocket.Shape.Volume,
            'added_volume_mm3': pocket.Shape.Volume-doc.MainBase.Shape.Volume,
            'left_print_plane_x': pocket.Shape.BoundBox.XMin, 'sliced': False}
