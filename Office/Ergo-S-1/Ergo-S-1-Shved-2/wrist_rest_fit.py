"""Trim the wrist skin and replace colliding portions by clearance surfaces."""
import json
import math
from pathlib import Path
import FreeCAD as App
import Part


def _signature(doc):
    result = {}
    for body in [doc.Body, doc.ThumbBody]:
        box = body.Shape.BoundBox
        result[body.Name] = {'tip': body.Tip.Name, 'volume': body.Shape.Volume,
                             'faces': len(body.Shape.Faces),
                             'bounds': [box.XMin, box.YMin, box.ZMin, box.XMax, box.YMax, box.ZMax]}
    return result


def _check_signature(doc, expected):
    actual = _signature(doc)
    for name in expected:
        a, b = actual[name], expected[name]
        assert a['tip'] == b['tip'] and a['faces'] == b['faces']
        assert abs(a['volume']-b['volume']) < 1e-5
        assert max(abs(x-y) for x, y in zip(a['bounds'], b['bounds'])) < 1e-6


def _safe_cut(surface, tool):
    if surface.isNull() or not surface.Faces:
        return surface
    if surface.distToShape(tool)[0] > 1e-6:
        return surface
    overlap = surface.common(tool).Area
    if overlap < 1e-9:
        return surface
    if overlap >= surface.Area-1e-7:
        return Part.Shape()
    return surface.cut(tool)


def _trim_tail(face, selected_edge, extend_last, keep):
    edge = max(face.Edges, key=lambda e: e.common(selected_edge).Length)
    assert edge.common(selected_edge).Length > selected_edge.Length-1e-4
    curve, first, last = face.curveOnSurface(edge)
    parameter = last if extend_last else first
    uv = curve.value(parameter)
    tangent = curve.tangent(parameter)*(1 if extend_last else -1)
    line = Part.Geom2d.Line2dSegment(uv, uv+tangent*2)
    crossings = []
    origin = face.Surface.value(uv.x, uv.y)
    for boundary in face.OuterWire.Edges:
        if boundary.isSame(edge):
            continue
        other, low, high = face.curveOnSurface(boundary)
        for point in line.intersectCC(other):
            delta = point-uv
            along = delta.x*tangent.x+delta.y*tangent.y
            parameter = other.parameter(point)
            distance = (face.Surface.value(point.x, point.y)-origin).Length
            if along > 1e-7 and distance > .05 and low-1e-7 <= parameter <= high+1e-7:
                crossings.append((along, point))
    assert crossings
    _, endpoint = min(crossings, key=lambda item: item[0])
    extension = Part.Geom2d.Line2dSegment(uv, endpoint).toShape(face.Surface)
    extension.fixTolerance(.001)
    split = Part.makeSplitShape(face, [(extension, face)])
    assert len(split[0]) == 1
    piece = split[0][0]
    complement = face.cut(piece)
    candidates = [piece, complement]
    kept = min(candidates, key=lambda p: p.CenterOfMass.y) if keep == 'front' else max(candidates, key=lambda p: p.Area)
    assert kept.isValid() and len(kept.Faces) == 1
    assert kept.cut(face).Area < 1e-5
    return kept.Faces[0], extension


def compute_fit(doc, root):
    recipe = json.loads((root/'wrist-rest-surfaces-recipe.json').read_text())
    before = _signature(doc)
    group = doc.getObject('WristRestFittedSurfaces')
    gap = group.AssemblyGap.Value if group is not None else .3
    assert gap > 0
    faces = list(Part.read(str(root/recipe['snapshot'])).Faces)
    main_index = recipe['source_faces'].index(recipe['main_face'])
    left_index = recipe['source_faces'].index('Face2208')
    faces[left_index], left_curve = _trim_tail(
        faces[left_index], doc.WristRestSurface_Face2208.Shape.getElement('Edge10'), False, 'front')
    faces[main_index], right_curve = _trim_tail(
        faces[main_index], doc.WristRestSurface_Face3930.Shape.getElement('Edge5'), True, 'largest')
    active = [i for i, face in enumerate(faces)
              if min(face.distToShape(doc.Body.Shape)[0], face.distToShape(doc.ThumbBody.Shape)[0]) < gap+1e-4]
    reference = Part.makeCompound([faces[i] for i in active])
    roi = App.BoundBox()
    for i in active:
        points, triangles = faces[i].tessellate(.1)
        for point in points:
            roi.add(point)
    roi.enlarge(4)
    fields, tops, targets = [], [], []
    for body in [doc.Body, doc.ThumbBody]:
        for index, face in enumerate(body.Shape.Faces, 1):
            if not isinstance(face.Surface, Part.Plane) or face.Area < .05:
                continue
            normal = face.normalAt(0, 0)
            if normal.z < .1 or not roi.intersect(face.BoundBox):
                continue
            distance = face.distToShape(reference)[0]
            if distance > 3+2*gap:
                continue
            surface = Part.Face(face.OuterWire)
            if surface.normalAt(0, 0).dot(normal) < 0:
                surface.reverse()
            surface.translate(normal*gap)
            # Extend the planar support to cover a gap-wide horizontal
            # margin even where the neighbouring panel is steeply tilted.
            border = gap*(1+math.sqrt(max(0, 1-normal.z**2)))/normal.z
            expanded = surface.makeOffset2D(border, join=0, fill=False)
            assert expanded.isValid() and len(expanded.Faces) == 1
            if expanded.normalAt(0, 0).z < 0:
                expanded.reverse()
            field = expanded.extrude(App.Vector(0, 0, -100))
            if field.Volume < 0:
                field.reverse()
            assert field.isValid()
            fields.append(field)
            tops.append(expanded)
            targets.append({'body': body.Name, 'feature': body.Tip.Name,
                            'face': 'Face'+str(index), 'normal': list(normal),
                            'normal_offset_mm': gap, 'distance_to_input_skin_mm': distance})
    assert fields
    fitted_shapes, reports = [], []
    for i, face in enumerate(faces):
        caps = []
        fitted = face
        if i in active:
            remainder = face.copy()
            for field in fields:
                remainder = _safe_cut(remainder, field)
            remaining_area = remainder.Area if not remainder.isNull() else 0
            if remaining_area < face.Area-1e-6:
                lifted = face.extrude(App.Vector(0, 0, 100))
                if lifted.Volume < 0:
                    lifted.reverse()
                assert lifted.isValid()
                for j, top in enumerate(tops):
                    cap = top.common(lifted)
                    if cap.isNull() or not cap.Faces or cap.Area < 1e-8:
                        continue
                    normal = top.normalAt(0, 0)
                    for k, field in enumerate(fields):
                        if j == k:
                            continue
                        same_plane = (normal.dot(tops[k].normalAt(0, 0)) > 1-1e-8
                                      and abs(normal.dot(top.CenterOfMass-tops[k].CenterOfMass)) < 1e-6)
                        if same_plane and k > j:
                            continue
                        cap = _safe_cut(cap, field)
                        if cap.isNull() or not cap.Faces or cap.Area < 1e-8:
                            break
                    for piece in cap.Faces:
                        if piece.Area > 1e-8:
                            piece = piece.copy()
                            if piece.normalAt(0, 0).z > 0:
                                piece.reverse()
                            caps.append(piece)
                kept = [] if remainder.isNull() else list(remainder.Faces)
                fitted = Part.makeCompound(kept+caps)
        assert fitted.isValid() and fitted.Faces and len(fitted.Solids) == 0
        base_gap = fitted.distToShape(doc.Body.Shape)[0]
        thumb_gap = fitted.distToShape(doc.ThumbBody.Shape)[0]
        assert min(base_gap, thumb_gap) >= gap-1e-5
        fitted_shapes.append(fitted)
        reports.append({'source_face': recipe['source_faces'][i],
                        'face_count': len(fitted.Faces), 'added_mating_faces': len(caps),
                        'base_gap_mm': base_gap, 'thumb_gap_mm': thumb_gap,
                        'area_mm2': fitted.Area})
    combined = Part.makeCompound(fitted_shapes)
    assert combined.isValid() and len(combined.Solids) == 0
    assert len(combined.Faces) == sum(len(s.Faces) for s in fitted_shapes)
    base_gap = combined.distToShape(doc.Body.Shape)[0]
    thumb_gap = combined.distToShape(doc.ThumbBody.Shape)[0]
    assert min(base_gap, thumb_gap) >= gap-1e-5
    assert combined.common(doc.Body.Shape).Area < 1e-6
    assert combined.common(doc.ThumbBody.Shape).Area < 1e-6
    snapshot = root/'Reference'/'WristRest-Fitted-Surfaces.brep'
    combined.exportBrep(str(snapshot))
    Part.makeCompound([left_curve, right_curve]).exportBrep(str(root/'Reference'/'WristRest-Trim-Extensions.brep'))
    first = 0
    for report in reports:
        report['snapshot_first_face'] = first
        first += report['face_count']
    report = {'snapshot': 'Reference/WristRest-Fitted-Surfaces.brep',
              'source_signature': before, 'assembly_gap_mm': gap,
              'left_extension_mm': left_curve.Length, 'right_extension_mm': right_curve.Length,
              'left_kept_area_mm2': faces[left_index].Area,
              'main_surface_area_after_right_trim_mm2': faces[main_index].Area,
              'source_faces': recipe['source_faces'], 'main_index': main_index,
              'surfaces': reports, 'targets': targets,
              'fitted_source_surface_count': sum(r['added_mating_faces'] > 0 for r in reports),
              'final_face_count': len(combined.Faces), 'native_surfaces_only': True,
              'minimum_base_gap_mm': base_gap, 'minimum_thumb_gap_mm': thumb_gap,
              'base_and_thumb_unchanged': True, 'both_tail_cuts_follow_surface_extensions': True}
    _check_signature(doc, before)
    (root/'wrist-rest-fit-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def build_fit(doc, root, recompute=True):
    if recompute:
        report = compute_fit(doc, root)
    else:
        report = json.loads((root/'wrist-rest-fit-report.json').read_text())
    _check_signature(doc, report['source_signature'])
    snapshot = Part.read(str(root/report['snapshot']))
    assert len(snapshot.Faces) == report['final_face_count']
    group = doc.getObject('WristRestFittedSurfaces')
    if group is None:
        group = doc.addObject('App::DocumentObjectGroup', 'WristRestFittedSurfaces')
        group.addProperty('App::PropertyLength', 'AssemblyGap', 'Fit')
        group.addProperty('App::PropertyLinkHidden', 'SourceSurfaces', 'Source')
        group.addProperty('App::PropertyLinkSubListHidden', 'MatingFaces', 'Fit')
    group.Label = 'Кисть — обрезка и сопряжение с Base / Thumb'
    group.AssemblyGap = report['assembly_gap_mm']
    group.SourceSurfaces = doc.WristRestSurfaces
    references = {}
    for target in report['targets']:
        references.setdefault(target['feature'], []).append(target['face'])
    group.MatingFaces = [(doc.getObject(name), faces) for name, faces in references.items()]
    objects = []
    for index, surface in enumerate(report['surfaces']):
        main = index == report['main_index']
        name = 'WristRestFittedUpperSurface' if main else 'WristRestFitted_'+surface['source_face']
        obj = doc.getObject(name)
        if obj is None:
            obj = doc.addObject('Part::Feature', name)
            obj.addProperty('App::PropertyString', 'SourceFace', 'Source')
            obj.addProperty('App::PropertyLength', 'AssemblyGap', 'Fit')
        obj.Label = 'Кисть — основная поверхность, хвост обрезан' if main else 'Кисть — '+surface['source_face']+' · подгонка'
        obj.SourceFace = surface['source_face']
        obj.AssemblyGap = report['assembly_gap_mm']
        start, count = surface['snapshot_first_face'], surface['face_count']
        pieces = snapshot.Faces[start:start+count]
        obj.Shape = pieces[0].copy() if count == 1 else Part.makeCompound(pieces)
        obj.recompute()
        assert obj.Shape.isValid() and len(obj.Shape.Solids) == 0
        obj.Visibility = True
        if App.GuiUp:
            material = App.Material()
            material.DiffuseColor = (.86, .73, .49) if main else (.94, .72, .42)
            obj.ViewObject.ShapeAppearance = [material]
            obj.ViewObject.Transparency = 30 if main else 20
            obj.ViewObject.LineColor = (.35, .26, .13)
            obj.ViewObject.LineWidth = 1.5
            obj.ViewObject.DisplayMode = 'Flat Lines'
            obj.ViewObject.Deviation = .1
        objects.append(obj)
    group.Group = objects
    doc.WristRestSurfaces.Visibility = False
    doc.WristRestContour.Visibility = False
    group.Visibility = True
    _check_signature(doc, report['source_signature'])
    return report
