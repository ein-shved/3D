"""Continue the native right wrist wall to its datum and trim at the rim."""
import FreeCAD as App
import Part
from wrist_skin_cleanup import _face, _pcurve, _curve_part, _on_support


def extend_right_wall(original, upper, side, green):
    support = original.Surface.copy()
    for i in reversed(range(2, len(support.getUKnots()))):
        if support.getUMultiplicities()[i-1] >= support.UDegree:
            assert any(support.removeUKnot(i, support.UDegree-1, tol)
                       for tol in [1e-9, 1e-8, 1e-7, 1e-6])
    sharp = support.toShape().section(upper.Faces[1].Surface.toShape())
    crossings = sharp.section(green).Vertexes
    assert len(crossings) == 1
    top = crossings[0].Point
    # The upper contact continues the same native surface intersection;
    # the extra outer corner is subsequently discarded by the rounded rim.
    oldtop = original.Edges[1].valueAt(original.Edges[1].FirstParameter)
    topedge = _on_support(_curve_part(sharp, oldtop, top), support)
    pc, a, b = original.curveOnSurface(original.Edges[5])
    n, origin = green.normalAt(0, 0), green.Vertexes[0].Point
    def offset(parameter):
        uv = pc.value(parameter)
        return n.dot(support.value(uv.x, uv.y)-origin)
    lo, hi = b, b+(b-a)
    assert offset(lo) < 0 and offset(hi) > 0
    for _ in range(60):
        mid = (lo+hi)/2
        if offset(mid) > 0:
            hi = mid
        else:
            lo = mid
    uv0, uv1 = pc.value(a), pc.value((lo+hi)/2)
    lower = Part.Geom2d.BSplineCurve2d()
    lower.buildFromPolesMultsKnots([uv0, uv1], [2, 2], [0., 1.], False, 1)
    bottom = support.value(uv1.x, uv1.y)
    datum_edge = _on_support(_curve_part(support.toShape().section(green),
                                        bottom, top), support)
    fixed = [_pcurve(original, original.Edges[i]).toShape(support)
             for i in [1, 2, 3, 4]]
    extended = _face(support, fixed+[topedge, datum_edge, lower.toShape(support)], original)
    _, mapping = extended.generalFuse([side.Faces[1]], .00001)
    pieces = [f for shape in mapping[0] for f in shape.Faces]
    assert len(pieces) == 2
    result = max(pieces, key=lambda f:f.Area)
    assert result.Area > original.Area
    result.check(True)
    joint = result.fuse(side.Faces[1], .00001)
    joint.check(True)
    return result, dict(right_wall_extended_to_datum=True,
                        trimmed_at_rounded_side=True,
                        original_area_mm2=original.Area,
                        extended_area_mm2=extended.Area,
                        final_area_mm2=result.Area,
                        discarded_outer_area_mm2=extended.Area-result.Area,
                        native_support_preserved=True,
                        side_joint_bop_checked=True)


def apply_right_wall(doc, root, settings, upper, side, fit, snapshot):
    entry = next(v for v in fit['surfaces'] if v['source_face'] == 'Face3930')
    original = snapshot.Faces[entry['snapshot_first_face']]
    result, report = extend_right_wall(
        original, upper, side, doc.WristOppositeSideTangentPlane.Shape.Faces[0])
    report['base_gap_mm'] = result.distToShape(doc.Body.Shape)[0]
    report['thumb_gap_mm'] = result.distToShape(doc.ThumbBody.Shape)[0]
    assert min(report['base_gap_mm'], report['thumb_gap_mm']) >= .3-1e-6
    obj = doc.WristRestFitted_Face3930
    appearance = list(obj.ViewObject.ShapeAppearance) if App.GuiUp else None
    obj.Shape = result
    obj.Label = 'Кисть — правая грань до зелёной плоскости, стык с боковиной'
    if appearance:
        obj.ViewObject.ShapeAppearance = appearance
    return obj, report
