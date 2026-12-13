"""Optional central M4 clamp, combined with a clearance-fit conical locator."""
from pathlib import Path
import json
import math
import subprocess
import tempfile

import FreeCAD as App
import Part

FEATURES = [('Body', 'BaseWristLocators', 'BaseExtraWristBolt',
             'База — дополнительный M4 и полая коническая центровка'),
            ('WristBody', 'WristContactPadTrim', 'WristExtraBoltSeat',
             'Кисть — дополнительная термовставка M4 и ответная центровка')]


def signature(shape):
    return dict(faces=len(shape.Faces), area=shape.Area)


def rebuild_cache(root, doc):
    import MeshPart
    from wrist_insert_seats import build_seat
    from wrist_solid import compile_helper
    root = Path(root)
    p = json.loads((root/'wrist-extra-bolt.json').read_text())
    insert = json.loads((root/p['insert_recipe']).read_text())
    c, n = App.Vector(*p['center']), App.Vector(*p['normal'])
    base = doc.getObject(p['base_source']).Shape
    wrist = doc.getObject(p['wrist_source']).Shape
    radius, height = p['cone_radius'], p['cone_height']
    embed = p['embed']
    # The cone is hollow; the screw enters through the unchanged back of Base.
    male = Part.makeCone(radius+embed, radius-height, height+embed,
                         c-n*embed, n)
    drill = Part.makeCylinder(p['clearance_diameter']/2, 12, c-n*8, n)
    base_result = base.fuse(male).cut(drill).removeSplitter()
    h = p['assembly_gap']+embed
    pad_radius = p['contact_diameter']/2
    pad = Part.makeCone(pad_radius, pad_radius+h, h, c, n)
    supports = wrist.fuse(pad).removeSplitter()
    depth = height+p['tip_clearance']
    mouth = radius+p['radial_clearance']
    cavity = Part.makeCone(mouth+embed, mouth-depth, depth+embed,
                           c-n*embed, n)
    seat_origin = c+n*depth
    seat = build_seat(seat_origin, n, insert['parameters'], .01)
    wrist_raw = supports.cut(cavity.fuse(seat)).removeSplitter()
    refs = root/'Reference/Wrist-Extra-Bolt'
    refs.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='wrist-extra-bolt-') as work:
        work = Path(work)
        wrist_raw.exportBrep(str(work/'raw.brep'))
        helper = compile_helper(root, work, source='wrist_upper_round_occt.cpp')
        process = subprocess.run([str(helper), str(work/'raw.brep'),
            str(root/'Reference/Wrist-Planar-Green-Side/GreenPlane.brep'),
            str(work/'result.brep')], capture_output=True, text=True, check=True)
        wrist_result = Part.read(str(work/'result.brep'))
    report = dict(parameters=p, insert=insert['insert'], results={},
                  sources={'Body':signature(base), 'WristBody':signature(wrist)},
                  seat_origin=list(seat_origin), seat_depth_mm=insert['parameters']['seat_depth'],
                  minimum_cone_tip_wall_mm=radius-height-p['clearance_diameter']/2,
                  flat_stop_width_mm=pad_radius-mouth,
                  support_and_locator_slope_deg=45, sliced=False,
                  kernel_output=process.stdout)
    for name, shape in [('Body', base_result), ('WristBody', wrist_result)]:
        shape.exportBrep(str(refs/(name+'.brep')))
        print('Checking', name, flush=True)
        shape.check(True)
        assert shape.isValid() and shape.isClosed() and len(shape.Solids)==1
        mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=.05,
                                     AngularDeflection=.16, Relative=False)
        assert mesh.isSolid() and not mesh.hasSelfIntersections()
        report['results'][name] = dict(signature(shape), bop_checked=True,
            single_closed_solid=True, mesh_closed=True, mesh_self_intersections=False)
        shape.exportBrep(str(refs/(name+'.brep')))
    nominal = build_seat(seat_origin, n, insert['parameters'])
    assert abs(nominal.cut(supports).Volume) < 1e-6
    assert abs(nominal.common(wrist_result).Volume) < 1e-6
    # Exclude only the entry face when measuring surrounding material.
    outside = []
    for f in supports.Faces:
        entry = (isinstance(f.Surface, Part.Plane) and
                 abs(abs(f.normalAt(0,0).dot(n))-1)<1e-8 and
                 abs(n.dot(f.Vertexes[0].Point-c))<.001)
        if not entry:
            outside.append(f)
    report['minimum_material_around_nominal_seat_mm'] = Part.makeCompound(outside).distToShape(nominal)[0]
    assert report['minimum_material_around_nominal_seat_mm'] > 1.5
    # Roof check over the actual insert OD, along the complete insertion axis.
    u = n.cross(App.Vector(0,0,1)); u.normalize()
    v = n.cross(u)
    roofs = []
    for r in [0, insert['insert']['body_diameter']/4, insert['insert']['body_diameter']/2]:
        for i in range(72 if r else 1):
            q = seat_origin+(u*math.cos(i*2*math.pi/72)+v*math.sin(i*2*math.pi/72))*r
            hits = sorted(n.dot(x.Point-q) for x in wrist.section(
                          Part.makeLine(q-n*5,q+n*35)).Vertexes)
            assert hits
            roofs.append(hits[-1]-insert['parameters']['seat_depth'])
    report['minimum_roof_above_seat_over_insert_od_mm'] = min(roofs)
    assert min(roofs)>1.5
    # Joint is checked locally against both parts, including its tapered clearance.
    assert abs(pad.common(base).Volume)<1e-6
    overlap = abs(male.common(wrist_result).Volume)
    assert overlap<1e-5, overlap
    report['new_locator_intersection_mm3'] = overlap
    report['clearance_hole_residual_mm3'] = abs(drill.common(base_result).Volume)
    assert report['clearance_hole_residual_mm3']<1e-6
    # Existing insert seats and the completed upper rounding must not move.
    old_seat_surfaces = [f for f in wrist.Faces if
        isinstance(f.Surface, (Part.Cylinder,Part.Cone))]
    for old in old_seat_surfaces:
        assert any(abs(f.Area-old.Area)<1e-5 and
                   (f.CenterOfMass-old.CenterOfMass).Length<1e-5
                   for f in wrist_result.Faces)
    (root/'wrist-extra-bolt-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'wrist-extra-bolt-report.json').read_text())
    p = report['parameters']
    for body_name, source_name, name, label in FEATURES:
        body, source = doc.getObject(body_name), doc.getObject(source_name)
        expected = report['sources'][body_name]
        assert len(source.Shape.Faces)==expected['faces']
        assert abs(source.Shape.Area-expected['area'])<.002
        shape = Part.read(str(root/'Reference/Wrist-Extra-Bolt'/(body_name+'.brep')))
        if App.GuiUp:
            settings = {k:getattr(body.ViewObject,k) for k in
                ['LineColor','LineWidth','Transparency','Deviation','PointSize']}
            materials = list(source.ViewObject.ShapeAppearance)
            centers = [f.CenterOfMass for f in source.Shape.Faces]
            appearance = [materials[min(range(len(centers)),key=lambda j:
                (centers[j]-f.CenterOfMass).Length)] if len(materials)>1 else materials[0]
                for f in shape.Faces]
        obj = doc.getObject(name)
        if obj is None:
            obj = body.newObject('PartDesign::Feature',name)
        obj.Shape, obj.Label = shape,label
        for prop,kind,value in [('Source','App::PropertyLink',source),
                ('AxisOrigin','App::PropertyVector',App.Vector(*p['center'])),
                ('AxisDirection','App::PropertyVector',App.Vector(*p['normal'])),
                ('BoltClearanceDiameter','App::PropertyLength',p['clearance_diameter']),
                ('LocatorHeight','App::PropertyLength',p['cone_height']),
                ('RadialClearance','App::PropertyLength',p['radial_clearance']),
                ('OptionalBolt','App::PropertyBool',True),
                ('BOPChecked','App::PropertyBool',True)]:
            if prop not in obj.PropertiesList:
                obj.addProperty(kind,prop,'Extra wrist bolt')
            setattr(obj,prop,value)
            obj.setEditorMode(prop,1)
        obj.recompute()
        body.Tip=obj
        body.recompute()
        if App.GuiUp:
            for view in [body.ViewObject,obj.ViewObject]:
                view.ShapeAppearance=appearance
                for key,value in settings.items():setattr(view,key,value)
            for old in body.Group:old.Visibility=old==obj
    return report
