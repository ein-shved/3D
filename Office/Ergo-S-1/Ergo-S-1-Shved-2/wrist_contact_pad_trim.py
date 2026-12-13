"""Reduce the outer Thumb clamping land without cutting the original wrist skin."""
from pathlib import Path
import json
import subprocess
import tempfile

import FreeCAD as App
import Part

DIAMETER = 9.6


def rebuild_cache(root, doc):
    import MeshPart
    from wrist_solid import compile_helper
    root = Path(root)
    recipe = json.loads((root/'wrist-insert-seats.json').read_text())
    mount = next(m for m in recipe['mounts'] if m['name'] == 'ThumbOuter')
    c, n = App.Vector(*mount['center']), App.Vector(*mount['normal'])
    p = recipe['parameters']
    h = p['assembly_gap'] + p['embed']
    radius = p['contact_diameter']/2
    old = Part.makeCone(radius, radius+h, h, c, n)
    new = Part.makeCone(DIAMETER/2, DIAMETER/2+h, h, c, n)
    # Protect the complete pre-existing wrist, including the insert recesses.
    tool = old.cut(new).cut(doc.WristAlignmentRecesses.Shape)
    source = doc.WristUpperRound.Shape
    raw = source.cut(tool).removeSplitter()
    refs = root/'Reference/Wrist-Contact-Pad-Trim'
    refs.mkdir(exist_ok=True)
    target = refs/'WristContactPadTrim.brep'
    with tempfile.TemporaryDirectory(prefix='wrist-pad-trim-') as work:
        work = Path(work)
        raw.exportBrep(str(work/'raw.brep'))
        binary = compile_helper(root, work, source='wrist_upper_round_occt.cpp')
        process = subprocess.run([str(binary), str(work/'raw.brep'),
            str(root/'Reference/Wrist-Planar-Green-Side/GreenPlane.brep'),
            str(target)], capture_output=True, text=True, check=True)
    result = Part.read(str(target))
    result.check(True)
    assert result.isValid() and result.isClosed() and len(result.Solids) == 1
    mesh = MeshPart.meshFromShape(Shape=result, LinearDeflection=.035,
                                  AngularDeflection=.16, Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    # The insert mouth, bore, blind end, and upper rounding must stay intact.
    preserved = []
    for number in [8, 9, 10, 92]:
        face = source.Faces[number-1]
        matches = [f for f in result.Faces if
                   abs(f.Area-face.Area) < 1e-5 and
                   (f.CenterOfMass-face.CenterOfMass).Length < 1e-5]
        assert len(matches) == 1, number
        preserved.append(number)
    report = dict(source_faces=len(source.Faces), source_area=source.Area,
        result_faces=len(result.Faces), mount='ThumbOuter',
        old_contact_diameter_mm=2*radius, contact_diameter_mm=DIAMETER,
        taper_angle_deg=45, removed_material_mm3=tool.Volume,
        minimum_contact_ring_width_mm=(DIAMETER-p['seat_mouth_diameter'])/2,
        preserved_source_faces=preserved, bop_checked=True,
        single_closed_solid=True, mesh_closed=True,
        mesh_self_intersections=False, kernel_output=process.stdout, sliced=False)
    (root/'wrist-contact-pad-trim-report.json').write_text(
        json.dumps(report, indent=2)+'\n')
    return report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'wrist-contact-pad-trim-report.json').read_text())
    source, body = doc.WristUpperRound, doc.WristBody
    assert len(source.Shape.Faces) == report['source_faces']
    assert abs(source.Shape.Area-report['source_area']) < .002
    shape = Part.read(str(root/'Reference/Wrist-Contact-Pad-Trim/WristContactPadTrim.brep'))
    if App.GuiUp:
        settings = {p:getattr(body.ViewObject, p) for p in
            ['LineColor', 'LineWidth', 'Transparency', 'Deviation', 'PointSize']}
        materials = list(source.ViewObject.ShapeAppearance)
        centers = [f.CenterOfMass for f in source.Shape.Faces]
        appearance = [materials[min(range(len(centers)), key=lambda j:
            (centers[j]-f.CenterOfMass).Length)] if len(materials)>1 else materials[0]
            for f in shape.Faces]
    obj = doc.getObject('WristContactPadTrim')
    if obj is None:
        obj = body.newObject('PartDesign::Feature', 'WristContactPadTrim')
    obj.Shape, obj.Label = shape, 'Кисть — крайняя площадка Thumb Ø9,6 без выступа'
    for name, kind, value in [('Source', 'App::PropertyLink', source),
            ('ContactDiameter', 'App::PropertyLength', DIAMETER),
            ('BOPChecked', 'App::PropertyBool', True)]:
        if name not in obj.PropertiesList:
            obj.addProperty(kind, name, 'Contact pad')
        setattr(obj, name, value)
        obj.setEditorMode(name, 1)
    obj.recompute()
    body.Tip = obj
    body.recompute()
    if App.GuiUp:
        for view in [body.ViewObject, obj.ViewObject]:
            view.ShapeAppearance = appearance
            for name, value in settings.items():
                setattr(view, name, value)
        for old in body.Group:
            old.Visibility = old == obj
        body.Visibility = True
    if doc.getObject('WristExtraBoltSeat') is not None:
        from wrist_extra_bolt import apply_cached as apply_extra_bolt
        apply_extra_bolt(doc, root)
    return report
