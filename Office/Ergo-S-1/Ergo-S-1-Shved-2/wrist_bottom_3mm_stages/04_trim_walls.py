"""Keep the roof-connected part of each wall above the new lower skin."""
from wrist_skin_cleanup import _face, _pcurve

skin = Part.read(asset('wrist-bottom-3mm-skin.brep'))
roof = Part.makeCompound([D.WristUpperClosedToRed.Shape,
                          D.WristRestFitted_Face3939.Shape])
wall_names = ['WristRestFitted_Face3930', 'WristRestFitted_Face3929',
              'WristRestFitted_Face3928', 'WristRestFitted_Face3927',
              'WristRestFitted_Face3926', 'WristRestFitted_Face3925',
              'WristRestFitted_Face3923', 'WristRestFitted_Face3924',
              'WristRestFitted_Face3931', 'WristRestFitted_Face3932',
              'WristLowerSideRedTrim']
trimmed = {}
wall_report = {}
for name in wall_names:
    original = D.getObject(name).Shape
    selected = []
    for face in original.Faces:
        _, mapping = face.generalFuse(list(skin.Faces), .005)
        pieces = [f for shape in mapping[0] for f in shape.Faces]
        for piece in pieces:
            if piece.distToShape(roof)[0] >= .03:
                continue
            support = piece.Surface
            fresh = [_pcurve(piece, e).toShape(support) for e in piece.Edges]
            selected.append(_face(support, fresh, piece))
    assert selected, name
    result = selected[0]
    for face in selected[1:]:
        result = result.fuse(face, .005)
    result = result.removeSplitter()
    assert 0 < result.Area < original.Area, name
    result.check(True)
    trimmed[name] = result.copy()
    wall_report[name] = dict(original_area_mm2=original.Area,
                             trimmed_area_mm2=result.Area,
                             face_count=len(result.Faces),
                             bop_check_passed=True)
    print('WALL', name, len(result.Faces), result.Area, flush=True)
