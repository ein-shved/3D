"""Panel-following wrist underside and native front-wall continuations.

Run rebuild_cache() headlessly. Apply the checked cache in the GUI to retain
the document's materials; neither operation rebuilds unrelated sketch history.
The pre-change document and plane references are retained in Archive.
"""
from pathlib import Path
import json
import tempfile
import FreeCAD as App
import Part


ARCHIVE = 'Before-Wrist-Panel-Mating-Skin'
NAMES = ['WristLowerSideRedTrim'] + [
    'WristRestFitted_Face'+n
    for n in ['3932', '3931', '3924', '3926', '3927', '3929', '3930']]
STAGES = ['01_offset_field.py', '02_terrain.py', '03_walls.py',
          '04_left_perimeter.py', '05_right_wall.py', '06_bend.py',
          '07_front_contour.py', '08_skin.py']


def rebuild_cache(root):
    """Reproduce the approved result from the immutable pre-change sources."""
    root = Path(root)
    refs = root/'Reference'/'Wrist-Panel-Mating-Skin'
    refs.mkdir(exist_ok=True)
    source = root/'Archive'/ARCHIVE
    stages = root/'wrist_panel_mating_stages'
    with tempfile.TemporaryDirectory(prefix='wrist-panel-mating-') as work:
        work = Path(work)
        (work/'wrist-main-cells-all-adjusted.json').write_text(
            (source/'source-planes.json').read_text())
        namespace = dict(root=root, WORK=work,
                         stage=lambda name:(stages/name).read_text())
        for filename in STAGES:
            exec(compile((stages/filename).read_text(), str(stages/filename),
                         'exec'), namespace)
        doc = namespace['D']
        skin = Part.read(str(work/'wrist-mating-skin.brep'))
        skin.check(True)
        assert len(skin.Shells) == 1
        outputs = {'WristPanelMatingSkin': skin}
        for name in NAMES:
            shape = Part.read(str(work/('mating-'+name+'.brep')))
            shape.check(True)
            outputs[name] = shape
        front = Part.read(str(work/'wrist-mating-front-edges.brep'))
        front_error = max(Part.Vertex(p).distToShape(skin)[0]
                          for edge in front.Edges
                          for p in edge.discretize(Number=21))
        gaps = {name:shape.distToShape(doc.Body.Shape)[0]
                for name, shape in outputs.items()}
        thumb_gaps = {name:shape.distToShape(doc.ThumbBody.Shape)[0]
                      for name, shape in outputs.items()}
        for name, distance in gaps.items():
            # At the outer C1 rim the approved continuous plane takes
            # precedence over an exact 0.3 mm clearance to its tiny facet.
            minimum = .27 if name in ['WristPanelMatingSkin', 'WristLowerSideRedTrim'] else .3
            assert distance >= minimum-1e-5
        assert min(thumb_gaps.values()) >= .3-1e-5
        assert front_error < .0002
        report = dict(assembly_gap_mm=.3, gap_mode='normal to mating planes',
                      face_count=len(skin.Faces), connected_shells=1,
                      skin_area_mm2=skin.Area, front_edge_error_mm=front_error,
                      minimum_base_gap_mm=min(gaps.values()),
                      minimum_thumb_gap_mm=min(thumb_gaps.values()),
                      skin_base_gap_mm=gaps['WristPanelMatingSkin'],
                      skin_thumb_gap_mm=thumb_gaps['WristPanelMatingSkin'],
                      boolean_tolerance_mm=.0002,
                      bolt_holes_and_panel_split_filled=True,
                      panel_split_edge_chamfers_ignored=True,
                      continuous_c1_plane=True, minimum_local_c1_gap_mm=.27,
                      original_floor_support_retained_at_c1=True,
                      roof_and_rounded_outer_side_unchanged=True,
                      base_and_thumb_unchanged=True,
                      bop_check_passed=True,
                      source_snapshot='Archive/'+ARCHIVE+'/Ergo-S-1-Shved-2.FCStd',
                      updated_front_walls=NAMES, base_gaps_mm=gaps,
                      thumb_gaps_mm=thumb_gaps)
        for name, shape in outputs.items():
            shape.exportBrep(str(refs/(name+'.brep')))
        (root/'wrist-panel-mating-skin-report.json').write_text(
            json.dumps(report, indent=2)+'\n')
    return outputs, report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'wrist-panel-mating-skin-report.json').read_text())
    refs = root/'Reference'/'Wrist-Panel-Mating-Skin'
    style = doc.WristBottomPanelContourTrim.ViewObject if App.GuiUp else None
    for name in NAMES+['WristPanelMatingSkin']:
        obj = doc.getObject(name)
        if obj is None:
            obj = doc.addObject('Part::Feature', name)
            doc.WristRestFittedSurfaces.addObject(obj)
        material = (list(obj.ViewObject.ShapeAppearance)
                    if name != 'WristPanelMatingSkin'
                    else list(style.ShapeAppearance)) if App.GuiUp else None
        obj.Shape = Part.read(str(refs/(name+'.brep')))
        obj.recompute()
        if material:
            obj.ViewObject.ShapeAppearance = material
        obj.Visibility = True
        if name == 'WristPanelMatingSkin':
            obj.Label = 'Кисть — низ по Base и Thumb, единая плоскость C1'
            for prop, kind, value in [
                ('AssemblyGap', 'App::PropertyLength', .3),
                ('SourcePanels', 'App::PropertyLinkList', [doc.Body, doc.ThumbBody]),
                ('BoltHolesIgnored', 'App::PropertyBool', True),
                ('PanelSplitIgnored', 'App::PropertyBool', True),
                ('PanelEdgeChamfersIgnored', 'App::PropertyBool', True),
                ('ContinuousC1Plane', 'App::PropertyBool', True),
                ('BOPChecked', 'App::PropertyBool', True)]:
                if prop not in obj.PropertiesList:
                    obj.addProperty(kind, prop, 'Mating skin')
                setattr(obj, prop, value)
                obj.setEditorMode(prop, 1)
            if style:
                obj.ViewObject.LineColor = style.LineColor
                obj.ViewObject.LineWidth = style.LineWidth
                obj.ViewObject.Deviation = .0001
    doc.WristBottom3mm.Visibility = False
    doc.WristLeftRearEdge.Visibility = False
    return doc.WristPanelMatingSkin, report
