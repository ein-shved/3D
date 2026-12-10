"""Retrim the wrist's left connecting surfaces to the side terminal plane."""
import FreeCAD as App
import Part


def trim_to_side_plane(faces, names, profile, settings):
    normal = App.Vector(*profile['terminal_side_plane_normal'])
    offset = profile['terminal_side_plane_offset']
    origin = normal*offset
    u = App.Vector(*profile['average_upper_plane_normal'])
    v = normal.cross(u)
    v.normalize()
    points = [origin+u*a+v*b for a,b in [(-300,-300),(300,-300),(300,300),(-300,300)]]
    tool = Part.Face(Part.makePolygon(points+[points[0]])).extrude(normal*600)
    reports = []
    result = list(faces)
    for name in settings['source_faces']:
        index = names.index(name)
        source = faces[index]
        trimmed = source.cut(tool)
        assert trimmed.isValid() and len(trimmed.Faces) == 1 and not trimmed.Solids
        face = trimmed.Faces[0]
        # A new boundary on the same support, without adding any patch faces.
        source_surface, new_surface = source.Surface, face.Surface
        for u0 in [source.ParameterRange[0],source.ParameterRange[1]]:
            for v0 in [source.ParameterRange[2],source.ParameterRange[3]]:
                assert (source_surface.value(u0,v0)-new_surface.value(u0,v0)).Length < 1e-8
        plane_edges = [edge for edge in face.Edges
                       if max(abs(normal.dot(p)-offset) for p in edge.discretize(Number=21)) < 1e-6]
        assert plane_edges
        assert 0 < source.Area-face.Area < source.Area*.2
        reports.append(dict(source_face=name,original_area_mm2=source.Area,
                            area_mm2=face.Area,removed_area_mm2=source.Area-face.Area,
                            plane_edge_indices=[i+1 for i,e in enumerate(face.Edges) if any(e.isSame(p) for p in plane_edges)],
                            max_plane_deviation_mm=max(abs(normal.dot(p)-offset) for e in plane_edges for p in e.discretize(Number=101)),
                            support_surface_preserved=True,face_count=1))
        result[index] = face
    return result, dict(method='whole native surfaces retrimmed to the side tangent plane',
                        plane_normal=list(normal),plane_offset=offset,surfaces=reports)
