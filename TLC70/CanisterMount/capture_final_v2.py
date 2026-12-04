"""Final PNGs of V2 assembly and the two steel parts. No source geometry edits."""
from pathlib import Path
import shutil
import FreeCAD as App
import FreeCADGui as Gui

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'exports/dxf_v2/png';OUT.mkdir(exist_ok=True)
source=App.getDocument('CanisterMount')
preview=App.newDocument('V2_FinalPreview')
def item(name,shape,color):
 o=preview.addObject('Part::Feature',name);o.Shape=shape.copy()
 o.ViewObject.ShapeColor=color;o.ViewObject.LineColor=(.15,.18,.20)
 o.ViewObject.DisplayMode='Flat Lines';o.Visibility=True;return o
def camera(view,target,direction,xaxis,height):
 z=App.Vector(*direction);z.normalize();x=App.Vector(*xaxis)
 rot=App.Rotation(x,z.cross(x),z,'ZXY');pos=App.Vector(*target)+z*1500;a=rot.Axis
 view.setCamera('#Inventor V2.1 ascii\nOrthographicCamera { viewportMapping ADJUST_CAMERA position %g %g %g orientation %g %g %g %g nearDistance 1 farDistance 3200 aspectRatio 1 focalDistance 1500 height %g }'%(pos.x,pos.y,pos.z,a.x,a.y,a.z,rot.Angle,height))
 Gui.updateGui();view.redraw()
def snap(name,target,direction,xaxis,height,size=(1600,1000)):
 camera(view,target,direction,xaxis,height)
 view.saveImage(str(OUT/(name+'.png')),*size,'White')
try:
 rack=[source.getObject(n) for n in ('Tube0','Tube1','Tube2','RailMinus1','Rail1')]
 selections=[(o,(.68,.71,.74)) for o in rack]
 selections += [(source.UnifiedPlate,(.94,.52,.12)),(source.XTRMount_A,(.14,.15,.17)),(source.XTRMount_B,(.14,.15,.17))]
 selections += [(o,(.68,.69,.72)) for o in source.UnifiedHardware.Group]
 for o in source.UnifiedMiddleClamp.Group:
  color=(.34,.53,.73) if o.Name=='UnifiedMiddleLower' else ((.20,.34,.22) if 'Liner' in o.Name else (.70,.71,.74))
  selections.append((o,color))
 for o in source.Hardware.Group:
  if o.Name.startswith(('MountBolt_','MountHead_','MountNut_','MountWasher_')) and not o.Name.endswith(('Blank','Bore')):selections.append((o,(.68,.69,.72)))
 for o in source.Adapters.Group:
  if o.Name.startswith('Spacer_') or o.Name in ('LinerAt0_Top','LinerAt2_Top'):
   selections.append((o,(.20,.34,.22) if 'Liner' in o.Name else (.68,.69,.72)))
 copies={o.Name:item(o.Name,o.Shape,color) for o,color in selections}
 preview.recompute();App.setActiveDocument(preview.Name)
 view=Gui.activeDocument().activeView()
 snap('assembly',(290,0,12),(1,-1.2,.9),(1,1,0),500)
 snap('assembly_top',(290,0,12),(0,0,1),(1,0,0),600)
 snap('assembly_bottom',(290,0,0),(.5,-.9,-.8),(1,0,0),500)
 snap('assembly_side',(290,0,8),(0,-1,.05),(1,0,0),310,(1800,600))
 for name,o in copies.items():o.Visibility=name=='UnifiedPlate' or name=='Tube1' or name.startswith('UnifiedMiddle')
 snap('middle_clamp',(290,0,5),(.4,-1,-.8),(1,0,0),150,(1300,1100))
 for o in copies.values():o.Visibility=False
 sh=source.UnifiedPlate.Shape.copy();sh.translate(App.Vector(-float(source.UnifiedParams.get('plate_centre')),0,-float(source.UnifiedParams.get('plate_bottom'))))
 upper=item('PlateOnly',sh,(.94,.52,.12))
 sh=source.Lower.Shape.copy();sh.translate(App.Vector(190,-110,0))
 lower=item('LowerOnly',sh,(.34,.53,.73))
 labels=[]
 for name,title,pos in [('UnifiedLabel','V2 / 673.355 x 66.85 x 4 mm / 1 pc',(-330,52,4)),
                        ('LowerLabel','Original lower / 86 x 64 x 4 mm / 1 pc',(145,-61,4))]:
  a=preview.addObject('App::Annotation',name);a.LabelText=[title];a.Position=App.Vector(*pos)
  a.ViewObject.FontName='DejaVu Sans';a.ViewObject.FontSize=20;a.ViewObject.TextColor=(.1,.16,.22);labels.append(a)
 preview.recompute()
 snap('plates_separate',(0,-30,0),(.1,-.45,1),(1,0,0),480,(1800,1000))
 for a in labels:a.Visibility=False
 lower.Visibility=False
 snap('unified_plate',(0,0,0),(0,0,1),(1,0,0),180,(1800,450))
 upper.Visibility=False;lower.Visibility=True
 snap('middle_lower',(190,-110,0),(0,0,1),(1,0,0),100,(1200,900))
finally:
 App.closeDocument(preview.Name);App.setActiveDocument(source.Name)
shutil.copy2(OUT/'assembly.png',ROOT/'previews/unified_plate_assembly.png')
print('Saved8 final V2 PNGs in',OUT)
