"""Rebuild/apply only the selected lower wrist face, without changing walls.

Sources retain the approved pre-bottom geometry. Three deterministic stages
fit the main surface to the rolled rim and use the sloping roof offsets to
bound it. Existing walls, Base and Thumb are deliberately excluded.
Run rebuild_cache(root) headlessly; apply_bottom(doc, root) preserves GUI
materials and does not recompute the unrelated sketch history.
"""
from pathlib import Path
from types import SimpleNamespace
import json
import tempfile
import FreeCAD as App
import Part


def rebuild_cache(root):
    root = Path(root)
    refs = root/'Reference'/'Wrist-Bottom-3mm'
    source_dir = refs/'Sources'
    manifest = json.loads((source_dir/'manifest.json').read_text())
    sources = {name: SimpleNamespace(Shape=Part.read(str(source_dir/(name+'.brep'))))
               for name in manifest['sources']}
    doc = SimpleNamespace(**sources, getObject=lambda name:sources[name])
    with tempfile.TemporaryDirectory(prefix='wrist-bottom-3mm-') as workdir:
        namespace = dict(D=doc, up=App.Vector(*manifest['average_up']),
                         asset=lambda name:str(Path(workdir)/name))
        for filename in ['01_main_support.py', '02_offset_caps.py',
                         '03_lower_skin.py']:
            path = root/'wrist_bottom_3mm_stages'/filename
            exec(compile(path.read_text(), str(path), 'exec'), namespace)
        skin = Part.read(str(Path(workdir)/'wrist-bottom-main-final.brep'))
        skin.check(True)
        outputs = {'WristBottom3mm': skin}
        for name, shape in outputs.items():
            shape.exportBrep(str(refs/(name+'.brep')))
        report = dict(nominal_thickness_mm=3., base_ignored=True,
                      source_snapshot=manifest['native_snapshot'],
                      lower_face_count=len(skin.Faces),
                      connected_lower_shells=len(skin.Shells),
                      main_method='approved support with existing neighbour curves as outer boundaries',
                      existing_outer_curves_reused=True,
                      boundary_fit_tolerance_mm=.025,
                      surface_tolerance_mm=1e-7,
                      walls_modified=False,
                      selected_face_only=True,
                      bottom_bop_check_passed=True)
        (root/'wrist-bottom-3mm-report.json').write_text(
            json.dumps(report, indent=2)+'\n')
    return outputs, report


def apply_bottom(doc, root):
    root = Path(root)
    refs = root/'Reference'/'Wrist-Bottom-3mm'
    report = json.loads((root/'wrist-bottom-3mm-report.json').read_text())
    names = ['WristBottom3mm']
    material = list(doc.WristLowerSideRedTrim.ViewObject.ShapeAppearance) if App.GuiUp else None
    for name in names:
        obj = doc.getObject(name)
        new = obj is None
        if new:
            obj = doc.addObject('Part::Feature', name)
            doc.WristRestFittedSurfaces.addObject(obj)
        appearance = (material if new else list(obj.ViewObject.ShapeAppearance)) if App.GuiUp else None
        obj.Shape = Part.read(str(refs/(name+'.brep')))
        if appearance:
            obj.ViewObject.ShapeAppearance = appearance
        if name == 'WristBottom3mm':
            obj.Label = 'Кисть — нижняя грань, около 3 мм'
            for prop, kind, value in [('NominalThickness', 'App::PropertyLength', 3.),
                                       ('BaseIgnored', 'App::PropertyBool', True),
                                       ('WallTailsTrimmed', 'App::PropertyBool', False)]:
                if prop not in obj.PropertiesList:
                    obj.addProperty(kind, prop, 'Bottom')
                setattr(obj, prop, value)
                obj.setEditorMode(prop, 1)
            if App.GuiUp:
                obj.ViewObject.LineColor = doc.WristLowerSideRedTrim.ViewObject.LineColor
                obj.ViewObject.LineWidth = doc.WristLowerSideRedTrim.ViewObject.LineWidth
                obj.ViewObject.Deviation = .0001
        if name == 'WristBottom3mm':
            for prop, kind, value in [
                ('BoundaryEdges', 'App::PropertyLinkSubList',
                 [(doc.WristRestFitted_Face3946, ['Edge3', 'Edge7'])]),
                ('BoundaryMethod', 'App::PropertyString', 'Existing neighbour curves'),
                ('BoundaryFitTolerance', 'App::PropertyLength', .025)]:
                if prop not in obj.PropertiesList:
                    obj.addProperty(kind, prop, 'Bottom')
                setattr(obj, prop, value)
                obj.setEditorMode(prop, 1)
        obj.Visibility = True
    return doc.WristBottom3mm, report
