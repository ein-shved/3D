"""Native M4 through-hole at the centre of the C1 wrist continuation."""
import json
import math
import FreeCAD as App
import Part
import Sketcher


def build_hole(doc, root):
    source = doc.WristShelfLeftTrim
    guide = doc.WristUpperContinuation_C1
    socket = doc.Socket_C1_R4
    centre = guide.Shape.CenterOfMass
    normal = socket.Placement.Rotation.multVec(App.Vector(0, 0, 1))
    radius = 2.25
    edge_distance = guide.Shape.OuterWire.distToShape(Part.Vertex(centre))[0]
    assert edge_distance-radius > 5
    ray = Part.makeLine(centre-normal*.0001, centre-normal*15)
    exits = [(v.Point-centre).dot(-normal) for v in source.Shape.section(ray).Vertexes]
    thickness = min(h for h in exits if h > .001)
    assert abs(thickness-3) < 1e-6
    cylinder = Part.makeCylinder(radius, thickness, centre, -normal)
    switch_clearance = cylinder.distToShape(doc.AllSwitchCutouts.Shape)[0]
    assert switch_clearance > 5
    thumb_before = doc.ThumbBody.Shape.Volume

    profile = doc.getObject('WristC1BoltProfile')
    if profile is None:
        profile = doc.Body.newObject('Sketcher::SketchObject', 'WristC1BoltProfile')
        profile.addProperty('App::PropertyLinkHidden', 'LocationReference', 'Construction')
        profile.addProperty('App::PropertyLinkHidden', 'ReferenceSocket', 'Construction')
    profile.Label = 'C1 — центр отверстия M4, Ø4,5 мм'
    profile.LocationReference = guide
    profile.ReferenceSocket = socket
    while profile.GeometryCount:
        profile.delGeometry(profile.GeometryCount-1)
    profile.Placement = App.Placement(centre, socket.Placement.Rotation)
    index = profile.addGeometry(Part.Circle(App.Vector(), App.Vector(0, 0, 1), radius), False)
    profile.addConstraint(Sketcher.Constraint('Coincident', index, 3, -1, 1))
    profile.addConstraint(Sketcher.Constraint('Diameter', index, radius*2))
    profile.recompute()
    assert profile.FullyConstrained

    pocket = doc.getObject('WristC1BoltHole')
    if pocket is None:
        pocket = doc.Body.newObject('PartDesign::Pocket', 'WristC1BoltHole')
    pocket.Label = 'Base — сквозное отверстие M4 в продолжении C1'
    pocket.BaseFeature = source
    pocket.Profile = profile
    pocket.Type = 1  # Through all, opposite the sketch normal.
    pocket.Reversed = False
    pocket.Refine = True
    pocket.recompute()
    doc.Body.Tip = pocket
    doc.Body.recompute()
    result = pocket.Shape
    assert result.isValid() and len(result.Solids) == len(result.Shells) == 1
    assert abs(doc.Body.Shape.Volume-result.Volume) < 1e-6
    removed = source.Shape.cut(result).Volume
    expected = math.pi*radius**2*thickness
    assert abs(removed-expected) < 1e-6
    assert result.cut(source.Shape).Volume < 1e-6
    bore = Part.makeCylinder(radius-.05, thickness+1, centre+normal*.5, -normal)
    assert result.common(bore).Volume < 1e-6
    assert abs(doc.ThumbBody.Shape.Volume-thumb_before) < 1e-6
    profile.Visibility = False
    source.Visibility = False
    pocket.Visibility = True

    if App.GuiUp:
        shelf_normal = doc.WristMountLayout.PlaneNormal
        height = doc.WristMountLayout.PlaneOffset.Value
        materials = []
        for face in result.Faces:
            cap = (isinstance(face.Surface, Part.Plane)
                   and face.normalAt(0, 0).dot(shelf_normal) > 1-1e-8
                   and abs(shelf_normal.dot(face.CenterOfMass)-height) < 1e-6)
            material = App.Material()
            material.DiffuseColor = (.95, .85, .4) if cap else (.72, .79, .87)
            materials.append(material)
        for obj in [pocket, doc.Body]:
            obj.ViewObject.ShapeAppearance = materials
            obj.ViewObject.DisplayMode = 'Flat Lines'
            obj.ViewObject.Transparency = 0
            obj.ViewObject.Visibility = True

    report = {
        'tip': pocket.Name, 'source': source.Name,
        'centre_world': list(centre), 'axis_normal': list(normal),
        'diameter_mm': radius*2, 'through_all': True,
        'material_thickness_mm': thickness,
        'minimum_material_margin_to_continuation_boundary_mm': edge_distance-radius,
        'clearance_to_switch_cutouts_mm': switch_clearance,
        'removed_material_mm3': removed,
        'final_base_volume_mm3': result.Volume,
        'profile_fully_constrained': profile.FullyConstrained,
        'valid': result.isValid(), 'solids': len(result.Solids),
        'shells': len(result.Shells), 'sliced': False,
    }
    if doc.getObject('BaseThumbSeamLevel') is not None:
        script = root/'base_thumb_seam_finish.py'
        namespace = {}
        exec(compile(script.read_text(), str(script), 'exec'), namespace)
        namespace['build_finish'](doc, root)
        report['final_body_tip'] = doc.Body.Tip.Name
        report['final_body_volume_mm3'] = doc.Body.Shape.Volume
        report['seam_finish_report'] = 'base-thumb-seam-finish-report.json'
    (root/'wrist-c1-bolt-hole-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report
