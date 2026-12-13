"""Finish C3 with lower-anchored wedges; retain the original C3-R1 trial."""
from pathlib import Path
import json
import math
import FreeCAD as App
import Part
import base_bridge_wedge_trial as trial

SOURCE = 'BaseC2R5Wedge'


def parameters(row, source, column=3):
    return dict(target='C%d_R%d' % (column, row), source_name=source,
                feature_name='BaseC%dR%dWedge' % (column, row), reference='C4_R3',
                cache_name='Base-C%d-Column-Wedges' % column,
                report_name='base-c%d-r%d-wedge-report.json' % (column, row))


def edge_match(shape, edge):
    matches = [i for i, e in enumerate(shape.Edges, 1)
               if abs(e.Length-edge.Length) < 1e-7
               and (e.CenterOfMass-edge.CenterOfMass).Length < 1e-7]
    assert len(matches) == 1, matches
    return matches[0]


def rebuild_column(root, doc, column, source_name, previous_report_name, rows,
                   retained_rows=(), rim_width=1.2):
    """Shared column construction, retaining the already validated source."""
    root = Path(root)
    initial_source = source_name
    stock = doc.getObject(initial_source).Shape
    previous = json.loads((root/previous_report_name).read_text())
    previous_stock = doc.getObject(previous.get('final_feature', initial_source)).Shape
    landing = previous_stock.Faces[previous['print_landing_face']-1]
    bed_normal = landing.normalAt(0, 0)
    ref_x = doc.Socket_C4_R3.Placement.Rotation.multVec(App.Vector(1, 0, 0))
    steps = [dict(socket='C%d_R%d' % (column, row), row=row, cut=False,
                  reason='original trial retained') for row in retained_rows]
    for row in rows:
        pose = doc.getObject('Socket_C%d_R%d' % (column, row)).Placement
        inv = pose.inverse()
        normal = pose.Rotation.multVec(App.Vector(0, 0, 1))
        x = pose.Rotation.multVec(App.Vector(1, 0, 0))
        cutter = ref_x-normal*ref_x.dot(normal)
        local = pose.Rotation.inverted().multVec(cutter)
        slope = local.y/local.x
        candidates = []
        for face in stock.Faces:
            q = inv.multVec(face.CenterOfMass)
            if (abs(q.x-7.3) < 1e-6 and abs(q.y) < 9 and -3.1 < q.z < .1
                    and abs(abs(face.normalAt(0, 0).dot(x))-1) < 1e-8):
                candidates.extend(inv.multVec(v.Point) for v in face.Vertexes)
        lower = [q for q in candidates if abs(q.z+3) < 1e-5]
        assert lower, row
        side = 1 if slope > 0 else -1
        anchor = max(lower, key=lambda p: side*p.y)
        kw = parameters(row, source_name, column)
        cut = trial.rebuild_cache(root, doc, through_stock=True, prismatic=True,
                                  anchor_local=tuple(anchor), **kw)
        trial.apply_cached(doc, root, **kw)
        shape = doc.getObject(kw['feature_name']).Shape
        assert any((v.Point-pose.multVec(anchor)).Length < 1e-5 for v in shape.Vertexes)
        edge = shape.Edges[cut['new_edge']-1]
        vector = edge.Vertexes[1].Point-edge.Vertexes[0].Point
        vector.normalize()
        angle = math.degrees(math.asin(min(1, abs(bed_normal.dot(vector)))))
        assert angle < 1e-8
        cut.update(lower_anchor_preserved=True, rim_before_cut_mm=rim_width,
                   anchor_end='front' if side > 0 else 'rear', print_plane_angle_deg=angle)
        (root/kw['report_name']).write_text(json.dumps(cut, indent=2)+'\n')
        steps.append(dict(socket='C%d_R%d' % (column, row), row=row, cut=True, parameters=kw,
                          anchor_local=tuple(anchor), maximum_cut_mm=cut['maximum_cut_mm'],
                          rim_before_cut_mm=rim_width,
                          print_plane_angle_deg=angle))
        source_name = kw['feature_name']
        print('CUT C%d_R%d' % (column, row), cut['maximum_cut_mm'], 'angle', angle, flush=True)
    final = doc.getObject(source_name).Shape
    landing_matches = [i for i, f in enumerate(final.Faces, 1)
                       if abs(f.Area-landing.Area) < 1e-5
                       and (f.CenterOfMass-landing.CenterOfMass).Length < 1e-5]
    assert len(landing_matches) == 1
    preserved = []
    for entry in previous['preserved_bridge_edges']:
        edge = previous_stock.Edges[entry['result_edge']-1]
        preserved.append(dict(source_edge=entry['result_edge'], result_edge=edge_match(final, edge)))
    for step in previous['steps']:
        if not step['cut']:
            continue
        row_report = json.loads((root/step['parameters']['report_name']).read_text())
        cached = Part.read(str(root/'Reference'/step['parameters']['cache_name']/
                               (row_report['feature_name']+'.brep')))
        edge = cached.Edges[row_report['new_edge']-1]
        edge_match(final, edge)
    original = json.loads((root/'base-bridge-wedge-trial-report.json').read_text())
    first_edge = doc.BaseBridgeWedgeTrial.Shape.Edges[original['new_edge']-1]
    first_edge_index = edge_match(final, first_edge)
    rounds = [f for f in stock.Faces if isinstance(f.Surface, (Part.Cylinder, Part.Cone))]
    assert all(any(abs(g.Area-f.Area) < 1e-5 and (g.CenterOfMass-f.CenterOfMass).Length < 1e-5
                   for g in final.Faces) for f in rounds)
    intersections = {name: abs(final.common(doc.getObject(name).Shape).Volume)
                     for name in ['WristBody', 'ThumbBody']}
    assert all(v < 1e-5 for v in intersections.values()), intersections
    assert abs(final.cut(stock).Volume) < 1e-5
    report = dict(source=initial_source, reference='C4_R3', rims_widened=False,
                  rim_before_cut_mm=rim_width, steps=steps,
                  final_feature=source_name, final_faces=len(final.Faces),
                  final_volume_mm3=final.Volume, print_landing_face=landing_matches[0],
                  original_c3_r1_edge=first_edge_index, preserved_bridge_edges=preserved,
                  preserved_round_faces=len(rounds), assembly_intersections_mm3=intersections,
                  wrist_modified=False, thumb_modified=False, sliced=False)
    (root/('base-c%d-column-wedges-report.json' % column)).write_text(json.dumps(report, indent=2)+'\n')
    return report


def rebuild_cache(root, doc):
    return rebuild_column(root, doc, column=3, source_name=SOURCE,
                          previous_report_name='base-c2-column-wedges-report.json',
                          rows=range(2, 6), retained_rows=(1,))


def apply_cached(doc, root, column=3):
    root = Path(root)
    report = json.loads((root/('base-c%d-column-wedges-report.json' % column)).read_text())
    for step in report['steps']:
        if not step['cut']:
            continue
        trial.apply_cached(doc, root, **step['parameters'])
        obj = doc.getObject(step['parameters']['feature_name'])
        obj.Label = step['socket']+' — призматический клин от нижней точки'
        for prop, kind, value in [
                ('FromBottom', 'App::PropertyBool', True),
                ('AnchorLocal', 'App::PropertyVector', App.Vector(*step['anchor_local'])),
                ('RimBeforeCut', 'App::PropertyLength', step.get('rim_before_cut_mm', 1.2)),
                ('PrintPlaneAngle', 'App::PropertyAngle', step['print_plane_angle_deg'])]:
            if prop not in obj.PropertiesList:
                obj.addProperty(kind, prop, 'Wedge trial')
            setattr(obj, prop, value)
            obj.setEditorMode(prop, 1)
    return report
