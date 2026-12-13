"""Close the selected wrist boundary and sew the approved skin into one solid.

rebuild_cache() runs in headless FreeCAD, compiles a small OCCT helper in a
temporary directory, and checks its result in FreeCAD. apply_cached() runs
in the GUI and preserves face materials and the camera.
"""
from pathlib import Path
import json
import os
import shutil
import subprocess
import sys
import tempfile
import numpy as np
import FreeCAD as App
import Part

ARCHIVE = 'Before-Wrist-Solid'


def closure_face(shapes, reference=None):
    from wrist_skin_cleanup import _curve_part
    reference = reference or shapes

    def boundary(name, index):
        old = reference[name].Edges[index]
        edge = min(shapes[name].Edges, key=lambda e:
                   (e.CenterOfMass-old.CenterOfMass).Length+abs(e.Length-old.Length))
        assert (edge.CenterOfMass-old.CenterOfMass).Length < .01
        assert abs(edge.Length-old.Length) < .01
        return edge

    wall = boundary('WristRestFitted_Face3930', 5)
    bottom = boundary('WristPanelMatingSkin', 9)
    rear = boundary('WristPanelRisingFaces', 22)
    rim = _curve_part(Part.makeCompound([
        boundary('WristRestFitted_Face3946', 6)]),
        rear.Vertexes[-1].Point, wall.Vertexes[0].Point)
    edges = [wall, bottom, rear]+rim.Edges
    points = np.array([tuple(p) for edge in edges
                       for p in edge.discretize(Number=31)])
    center = points.mean(0)
    _, _, axes = np.linalg.svd(points-center)
    normal = App.Vector(*axes[-1])
    if normal.x < 0:
        normal = -normal
    plane = Part.Plane(App.Vector(*center), normal)
    error = float(max(abs((points-center)@axes[-1])))
    assert error < .002
    remaining = [edge.copy() for edge in edges]
    ordered = []
    tip = bottom.Vertexes[0].Point
    while remaining:
        distance, i, reverse = min(
            ((edge.valueAt(edge.LastParameter if reverse else edge.FirstParameter)
              -tip).Length, i, reverse)
            for i, edge in enumerate(remaining) for reverse in [False, True])
        assert distance < .003
        edge = remaining.pop(i)
        tip = edge.valueAt(edge.FirstParameter if reverse else edge.LastParameter)
        if reverse:
            edge.reverse()
        edge.fixTolerance(.002)
        ordered.append(edge)
    wire = Part.Wire(ordered)
    assert wire.isClosed()
    face = Part.Face(plane, wire)
    face.fix(.00001, .000001, .002)
    face.fixTolerance(.002)
    face.fixTolerance(1e-7, Part.Face)
    if face.normalAt(0, 0).dot(normal) < 0:
        face.reverse()
    face.check(True)
    return face, error


def compile_helper(root, work, source='wrist_solid_occt.cpp'):
    compiler = shutil.which('c++') or shutil.which('g++')
    if compiler is None:
        choices = sorted(Path('/nix/store').glob('*gcc-wrapper*/bin/c++'))
        if choices:
            compiler = str(choices[0])
    if compiler is None:
        raise RuntimeError('A C++ compiler is needed to rebuild the wrist solid')
    choices = ([Path(os.environ['OCCT_ROOT'])] if os.environ.get('OCCT_ROOT')
               else list(Path('/nix/store').glob('*opencascade-occt-'+Part.OCC_VERSION)))
    occt = next((p for p in choices
                 if (p/'include/opencascade/BRepBuilderAPI_Sewing.hxx').exists()), None)
    if occt is None:
        raise RuntimeError('Set OCCT_ROOT to the OCCT SDK matching FreeCAD '+Part.OCC_VERSION)
    binary = work/Path(source).stem
    command = [compiler, '-std=c++17', '-O2', '-I'+str(occt/'include/opencascade'),
               str(root/source), '-L'+str(occt/'lib'),
               '-Wl,-rpath,'+str(occt/'lib')]
    command += ['-l'+n for n in ['TKShHealing', 'TKTopAlgo', 'TKBRep',
                                 'TKGeomBase', 'TKG3d', 'TKG2d', 'TKMath', 'TKernel']]
    subprocess.run(command+['-o', str(binary)], check=True, capture_output=True, text=True)
    return binary


def rebuild_cache(root):
    root = Path(root)
    sys.path.insert(0, str(root))
    source = root/'Archive'/ARCHIVE
    names = json.loads((source/'visible-sources.json').read_text())
    shapes = {name:Part.read(str(source/(name+'.brep'))) for name in names}
    reference = dict(shapes)
    # Keep the original roof/outer-side supports, but consume the current
    # derived underside and front-wall history when rebuilding the solid.
    from wrist_panel_mating_skin import NAMES
    for name in NAMES+['WristPanelMatingSkin']:
        shapes[name] = Part.read(str(root/'Reference/Wrist-Panel-Mating-Skin'/(name+'.brep')))
    from wrist_corner_smoothing import smooth_sources
    changed, smooth_seam, smoothing_report = smooth_sources(shapes)
    shapes.update(changed)
    closure, plane_error = closure_face(shapes, reference)
    source_faces = [(name, i, face) for name, shape in shapes.items()
                    for i, face in enumerate(shape.Faces)]
    source_faces.append(('WristFinalClosure', 0, closure))
    with tempfile.TemporaryDirectory(prefix='wrist-solid-') as work:
        work = Path(work)
        Part.makeCompound([f for _, _, f in source_faces]).exportBrep(str(work/'faces.brep'))
        binary = compile_helper(root, work)
        result = subprocess.run([str(binary), str(work/'faces.brep'), str(work/'solid.brep')],
                                check=True, capture_output=True, text=True)
        solid = Part.read(str(work/'solid.brep'))
    assert solid.ShapeType == 'Solid' and len(solid.Solids) == 1
    assert len(solid.Shells) == 1 and solid.isClosed() and solid.Volume > 0
    solid.check(True)
    # Sewing retains the native supports. Match materials back to those faces.
    mapping = []
    indices = []
    for face in solid.Faces:
        i = min(range(len(source_faces)), key=lambda i:
                (face.CenterOfMass-source_faces[i][2].CenterOfMass).Length)
        indices.append(i)
        name, number, original = source_faces[i]
        # Centroids of the broad imported splines vary slightly with the
        # integration tolerance after trimming. Check their actual support
        # poles as well as the unambiguous one-to-one material assignment.
        assert (face.CenterOfMass-original.CenterOfMass).Length < .25
        if isinstance(original.Surface, Part.BSplineSurface):
            old_poles = np.array([[tuple(p) for p in row]
                                  for row in original.Surface.getPoles()])
            new_poles = np.array([[tuple(p) for p in row]
                                  for row in face.Surface.getPoles()])
            assert old_poles.shape == new_poles.shape
            assert np.max(np.linalg.norm(old_poles-new_poles, axis=2)) < 1e-7
        mapping.append([name, number])
    assert len(set(indices)) == len(source_faces) == len(solid.Faces)
    from wrist_refine import refine_shape
    solid, mapping, refinement = refine_shape(root, solid, mapping)
    import MeshPart
    mesh = MeshPart.meshFromShape(Shape=solid, LinearDeflection=.08,
                                  AngularDeflection=.25, Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    doc = App.openDocument(str(source/'Ergo-S-1-Shved-2.FCStd'))
    gaps = {}
    for name in ['Body', 'ThumbBody']:
        panel = doc.getObject(name).Shape
        gaps[name] = solid.distToShape(panel)[0]
        minimum = .27 if name == 'Body' else .3
        assert gaps[name] >= minimum-1e-5
        assert solid.common(panel).Volume < 1e-6
    report = dict(solid_count=1, closed_shell_count=1, face_count=len(solid.Faces),
                  volume_mm3=solid.Volume, area_mm2=solid.Area,
                  closure_area_mm2=closure.Area, closure_plane_error_mm=plane_error,
                  minimum_base_gap_mm=gaps['Body'], minimum_thumb_gap_mm=gaps['ThumbBody'],
                  panel_intersections_mm3=0., bop_check_passed=True,
                  validation_mesh_facets=mesh.CountFacets,
                  validation_mesh_closed=True, validation_mesh_self_intersections=False,
                  sewing_tolerance_mm=.01, source_boundary_fit_limit_mm=.025,
                  native_supports_preserved=True, source_features=names,
                  refinement=refinement,
                  corner_smoothing=smoothing_report,
                  continuous_c1_plane=True, minimum_local_c1_gap_mm=.27,
                  derived_cache='Reference/Wrist-Panel-Mating-Skin',
                  face_material_sources=mapping, occt_report=result.stdout.strip(),
                  source_snapshot='Archive/'+ARCHIVE+'/Ergo-S-1-Shved-2.FCStd')
    refs = root/'Reference'/'Wrist-Solid'
    refs.mkdir(exist_ok=True)
    closure.exportBrep(str(refs/'WristFinalClosure.brep'))
    solid.exportBrep(str(refs/'WristSolid.brep'))
    smoothing_refs = root/'Reference'/'Wrist-C1-Corner-Smoothing'
    smoothing_refs.mkdir(exist_ok=True)
    for name, shape in changed.items():
        shape.exportBrep(str(smoothing_refs/(name+'.brep')))
    smooth_seam.exportBrep(str(smoothing_refs/'SmoothSeam.brep'))
    (root/'wrist-solid-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return solid, report


def apply_cached(doc, root):
    root = Path(root)
    refs = root/'Reference'/'Wrist-Solid'
    report = json.loads((root/'wrist-solid-report.json').read_text())
    style = doc.WristUpperClosedToRed.ViewObject if App.GuiUp else None
    smoothing = report.get('corner_smoothing', {})
    for name in smoothing.get('source_features', []):
        source = doc.getObject(name)
        appearance = list(source.ViewObject.ShapeAppearance) if App.GuiUp else None
        source.Shape = Part.read(str(root/'Reference/Wrist-C1-Corner-Smoothing'/(name+'.brep')))
        source.recompute()
        if appearance:
            source.ViewObject.ShapeAppearance = appearance
    closure = doc.getObject('WristFinalClosure')
    if closure is None:
        closure = doc.addObject('Part::Feature', 'WristFinalClosure')
        doc.WristRestFittedSurfaces.addObject(closure)
    closure.Shape = Part.read(str(refs/'WristFinalClosure.brep'))
    closure.Label = 'Кисть — замыкающая правая грань'
    closure.recompute()
    if style:
        closure.ViewObject.ShapeAppearance = [style.ShapeAppearance[0]]
        closure.ViewObject.LineColor = style.LineColor
    body = doc.getObject('WristBody')
    if body is None:
        body = doc.addObject('PartDesign::Body', 'WristBody')
    body.Label = 'Wrist — деталь кисти'
    obj = doc.getObject('WristSolid')
    if obj is None:
        obj = body.newObject('PartDesign::Feature', 'WristSolid')
    obj.Shape = Part.read(str(refs/'WristSolid.brep'))
    obj.Label = 'Кисть — замкнутое тело'
    for prop, kind, value in [
        ('SourceSurfaces', 'App::PropertyLinkList',
         [doc.getObject(n) for n in report['source_features']]+[closure]),
        ('AssemblyGap', 'App::PropertyLength', .3),
        ('MinimumBaseGap', 'App::PropertyLength', report['minimum_base_gap_mm']),
        ('ContinuousC1Plane', 'App::PropertyBool', True),
        ('Refined', 'App::PropertyBool', True),
        ('CornerSmoothed', 'App::PropertyBool', bool(report.get('corner_smoothing'))),
        ('BOPChecked', 'App::PropertyBool', True)]:
        if prop not in obj.PropertiesList:
            obj.addProperty(kind, prop, 'Wrist solid')
        setattr(obj, prop, value)
        obj.setEditorMode(prop, 1)
    body.Tip = obj
    obj.recompute()
    body.recompute()
    if style:
        materials = []
        for name, i in report['face_material_sources']:
            source = doc.getObject(name).ViewObject.ShapeAppearance
            materials.append(source[i] if len(source) > 1 else source[0])
        for view in [body.ViewObject, obj.ViewObject]:
            view.LineColor = style.LineColor
            view.LineWidth = style.LineWidth
            view.Deviation = .0001
            view.ShapeAppearance = materials
    for source in doc.WristRestFittedSurfaces.Group:
        source.Visibility = False
    doc.WristRestFittedSurfaces.Visibility = False
    obj.Visibility = True
    body.Visibility = True
    if doc.getObject('WristAlignmentRecesses') is not None:
        from wrist_alignment_guides import apply_cached as apply_guides
        apply_guides(doc, root)
    return body, report
