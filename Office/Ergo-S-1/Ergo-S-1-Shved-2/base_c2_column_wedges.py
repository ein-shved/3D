"""Bottom-anchored prismatic C2 wedges, with the existing 1.2-mm rims."""
from pathlib import Path
import json
import math
import FreeCAD as App
import Part
import base_bridge_wedge_trial as trial

SOURCE = 'BasePrintLanding'
REFERENCE = 'C4_R3'


def parameters(row, source_name):
    return dict(target='C2_R%d' % row, source_name=source_name,
                feature_name='BaseC2R%dWedge' % row, reference=REFERENCE,
                cache_name='Base-C2-Column-Wedges',
                report_name='base-c2-r%d-wedge-report.json' % row)


def rebuild_cache(root, doc):
    root = Path(root)
    stock = doc.getObject(SOURCE).Shape
    ref = doc.getObject('Socket_'+REFERENCE).Placement
    ref_x = ref.Rotation.multVec(App.Vector(1, 0, 0))
    landing_report = json.loads((root/'base-print-landing-report.json').read_text())
    landing = stock.Faces[landing_report['landing_face']-1]
    landing_normal = landing.normalAt(0, 0)
    source_name = SOURCE
    steps = []
    for row in range(1, 6):
        key = 'C2_R%d' % row
        pose = doc.getObject('Socket_'+key).Placement
        inv = pose.inverse()
        normal = pose.Rotation.multVec(App.Vector(0, 0, 1))
        x = pose.Rotation.multVec(App.Vector(1, 0, 0))
        cutter = ref_x-normal*ref_x.dot(normal)
        cutter.normalize()
        local = pose.Rotation.inverted().multVec(cutter)
        slope = local.y/local.x
        if abs(slope) < 1e-8:
            steps.append(dict(socket=key, row=row, cut=False,
                              reason='already parallel to the print plane', slope=slope))
            continue
        candidates = []
        for face in stock.Faces:
            q = inv.multVec(face.CenterOfMass)
            if (abs(q.x-7.3) < 1e-6 and abs(q.y) < 9 and -3.1 < q.z < .1
                    and abs(abs(face.normalAt(0, 0).dot(x))-1) < 1e-8):
                candidates.extend(inv.multVec(v.Point) for v in face.Vertexes)
        lower = [q for q in candidates if abs(q.z+3) < 1e-5]
        assert lower, key
        side = 1 if slope > 0 else -1
        anchor = max(lower, key=lambda q: side*q.y)
        kw = parameters(row, source_name)
        cut = trial.rebuild_cache(root, doc, through_stock=True, prismatic=True,
                                  anchor_local=tuple(anchor), **kw)
        trial.apply_cached(doc, root, **kw)
        shape = doc.getObject(kw['feature_name']).Shape
        point = pose.multVec(anchor)
        assert any((v.Point-point).Length < 1e-5 for v in shape.Vertexes), key
        top_edge = shape.Edges[cut['new_edge']-1]
        vector = top_edge.Vertexes[1].Point-top_edge.Vertexes[0].Point
        vector.normalize()
        angle = math.degrees(math.asin(min(1, abs(landing_normal.dot(vector)))))
        assert angle < 1e-8, (key, angle)
        nominal_max = abs(slope)*17
        cut.update(lower_anchor_preserved=True,
                   anchor_end='front' if side > 0 else 'rear',
                   rim_before_cut_mm=1.2,
                   nominal_maximum_cut_mm=nominal_max,
                   nominal_minimum_remaining_rim_mm=1.2-nominal_max,
                   print_plane_angle_deg=angle)
        (root/kw['report_name']).write_text(json.dumps(cut, indent=2)+'\n')
        steps.append(dict(socket=key, row=row, cut=True, parameters=kw,
                          anchor_local=tuple(anchor), anchor_end=cut['anchor_end'],
                          maximum_cut_mm=cut['maximum_cut_mm'],
                          nominal_minimum_remaining_rim_mm=1.2-nominal_max,
                          print_plane_angle_deg=angle))
        source_name = kw['feature_name']
        print('CUT', key, 'max', cut['maximum_cut_mm'], 'angle', angle, flush=True)
    final = doc.getObject(source_name).Shape
    # Preserve the printing plane, earlier wedges, and attachment rounds.
    landing_matches = [i for i, f in enumerate(final.Faces, 1)
                       if abs(f.Area-landing.Area) < 1e-5
                       and (f.CenterOfMass-landing.CenterOfMass).Length < 1e-5]
    assert len(landing_matches) == 1
    round_faces = [f for f in stock.Faces if isinstance(f.Surface, (Part.Cylinder, Part.Cone))]
    assert all(any(abs(g.Area-f.Area) < 1e-5 and (g.CenterOfMass-f.CenterOfMass).Length < 1e-5
                   for g in final.Faces) for f in round_faces)
    preserved = []
    for entry in landing_report['checked_bridge_edges']:
        edge = stock.Edges[entry['result_edge']-1]
        matches = [i for i, e in enumerate(final.Edges, 1)
                   if abs(e.Length-edge.Length) < 1e-7
                   and (e.CenterOfMass-edge.CenterOfMass).Length < 1e-7]
        assert len(matches) == 1
        preserved.append(dict(source_edge=entry['result_edge'], result_edge=matches[0]))
    intersections = {name: abs(final.common(doc.getObject(name).Shape).Volume)
                     for name in ['WristBody', 'ThumbBody']}
    assert all(v < 1e-5 for v in intersections.values()), intersections
    assert abs(final.cut(stock).Volume) < 1e-5
    report = dict(source=SOURCE, reference=REFERENCE, rim_width_before_cut_mm=1.2,
                  rims_widened=False, steps=steps, final_feature=source_name,
                  final_faces=len(final.Faces), final_volume_mm3=final.Volume,
                  print_landing_face=landing_matches[0],
                  preserved_bridge_edges=preserved,
                  preserved_round_faces=len(round_faces),
                  assembly_intersections_mm3=intersections,
                  wrist_modified=False, thumb_modified=False, sliced=False)
    (root/'base-c2-column-wedges-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'base-c2-column-wedges-report.json').read_text())
    for step in report['steps']:
        if not step['cut']:
            continue
        trial.apply_cached(doc, root, **step['parameters'])
        obj = doc.getObject(step['parameters']['feature_name'])
        obj.Label = step['socket']+' — призматический клин от нижней точки'
        for prop, kind, value in [
                ('FromBottom', 'App::PropertyBool', True),
                ('AnchorLocal', 'App::PropertyVector', App.Vector(*step['anchor_local'])),
                ('RimBeforeCut', 'App::PropertyLength', 1.2),
                ('PrintPlaneAngle', 'App::PropertyAngle', step['print_plane_angle_deg'])]:
            if prop not in obj.PropertiesList:
                obj.addProperty(kind, prop, 'Wedge trial')
            setattr(obj, prop, value)
            obj.setEditorMode(prop, 1)
    return report
