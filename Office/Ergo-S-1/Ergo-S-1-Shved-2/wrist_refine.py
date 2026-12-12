"""Remove coincident-surface boundaries and redundant C1 spline vertices.

FreeCAD's removeSplitter performs the face refinement. OCCT's additional
ConcatBSplines option joins smooth edge segments without flattening bends.
"""
from pathlib import Path
import subprocess
import tempfile
import numpy as np
import FreeCAD as App
import Part


def same_support(a, b):
    sa, sb = a.Surface, b.Surface
    if type(sa) is not type(sb):
        return False
    if isinstance(sa, Part.Plane):
        na, nb = a.normalAt(0, 0), b.normalAt(0, 0)
        return (abs(na.dot(nb)) > 1-1e-10 and
                abs(na.dot(a.Vertexes[0].Point-b.Vertexes[0].Point)) < 1e-6)
    if isinstance(sa, Part.Cylinder):
        return (abs(sa.Radius-sb.Radius) < 1e-7 and
                sa.Axis.cross(sb.Axis).Length < 1e-9 and
                (sa.Center-sb.Center).cross(sa.Axis).Length < 1e-6)
    if isinstance(sa, Part.BSplineSurface):
        if (sa.UDegree, sa.VDegree, sa.NbUPoles, sa.NbVPoles) != (
                sb.UDegree, sb.VDegree, sb.NbUPoles, sb.NbVPoles):
            return False
        pa = np.array([[tuple(p) for p in row] for row in sa.getPoles()])
        pb = np.array([[tuple(p) for p in row] for row in sb.getPoles()])
        return (np.max(np.linalg.norm(pa-pb, axis=2)) < 1e-7 and
                sa.getUKnots() == sb.getUKnots() and
                sa.getVKnots() == sb.getVKnots() and
                sa.getWeights() == sb.getWeights())
    return False


def refine_shape(root, original, materials):
    from wrist_solid import compile_helper
    root = Path(root)
    reduced = original.removeSplitter()
    original_faces = original.Faces
    groups = []
    for face in reduced.Faces:
        sources = []
        for i, old in enumerate(original_faces):
            if not same_support(face, old):
                continue
            u, v = old.Surface.parameter(old.CenterOfMass)
            point = old.Surface.value(u, v)
            if Part.Vertex(point).distToShape(face)[0] < .001:
                sources.append(i)
        assert sources, 'Refined face has no original support'
        groups.append(sources)
    assert sorted(i for group in groups for i in group) == list(range(len(original_faces)))
    with tempfile.TemporaryDirectory(prefix='wrist-refine-') as work:
        work = Path(work)
        reduced.exportBrep(str(work/'input.brep'))
        binary = compile_helper(root, work, source='wrist_refine_occt.cpp')
        result = subprocess.run([str(binary), str(work/'input.brep'),
                                 str(work/'refined.brep'), str(work/'face-map.txt')],
                                check=True, capture_output=True, text=True)
        refined = Part.read(str(work/'refined.brep'))
        history = [[int(i)-1 for i in line.split()]
                   for line in (work/'face-map.txt').read_text().splitlines()]
    assert len(history) == len(refined.Faces)
    mapping = []
    all_sources = set()
    for group in history:
        indices = sorted({old for i in group for old in groups[i]})
        assert indices
        all_sources.update(indices)
        # A merged face keeps the material of its largest original part.
        main = max(indices, key=lambda i:original_faces[i].Area)
        mapping.append(materials[main])
    assert all_sources == set(range(len(original_faces)))
    assert refined.ShapeType == 'Solid' and len(refined.Solids) == 1
    assert refined.isClosed()
    refined.check(True)
    added = refined.cut(original).Volume
    removed = original.cut(refined).Volume
    assert abs(added) < 1e-6 and abs(removed) < 1e-6
    report = dict(faces_before=len(original.Faces), faces_after=len(refined.Faces),
                  edges_before=len(original.Edges), edges_after=len(refined.Edges),
                  vertices_before=len(original.Vertexes), vertices_after=len(refined.Vertexes),
                  linear_tolerance_mm=1e-6, angular_tolerance_rad=1e-5,
                  added_volume_mm3=added, removed_volume_mm3=removed,
                  geometry_unchanged=True, bop_check_passed=True,
                  occt_report=result.stdout.strip())
    return refined, mapping, report
