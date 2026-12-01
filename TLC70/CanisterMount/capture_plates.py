"""Render the three unique steel plates separately; do not modify the assembly."""
import os
import FreeCAD as App
import FreeCADGui as Gui

ROOT=os.path.dirname(os.path.abspath(__file__))
OUT=os.path.join(ROOT,'previews')
os.makedirs(OUT,exist_ok=True)
source=App.getDocument('CanisterMount')
S=source.Params
def n(key):return float(S.get(key))
preview=App.newDocument('CanisterMount_PlatesPreview')
preview.Label='Пластины отдельно • просмотр'
specs=[('UpperB','B - Upper, long','long_length',1,(0,65,0)),
       ('UpperA','A - Upper, short','short_length',1,(-112,-66,0)),
       ('Lower','C - Lower clamp','lower_length',3,(110,-66,0))]
copies=[];labels=[]
try:
    for name,title,length,qty,xyz in specs:
        obj=preview.addObject('Part::Feature',name)
        obj.Shape=source.getObject(name).Shape.copy()
        obj.Placement.Base=App.Vector(*xyz)
        obj.Label=title
        obj.ViewObject.ShapeColor=(.30,.49,.68)
        obj.ViewObject.LineColor=(.10,.18,.25)
        obj.ViewObject.LineWidth=1.2
        obj.ViewObject.DisplayMode='Flat Lines'
        copies.append(obj)
        label=preview.addObject('App::Annotation','Label_'+name)
        label.LabelText=[title,'%g x %g x %g mm / qty %d'%(n(length),n('plate_width'),n('plate_thickness'),qty)]
        label.Position=App.Vector(xyz[0]-n(length)/2,xyz[1]+n('plate_width')/2+17,4)
        label.ViewObject.FontName='DejaVu Sans'
        label.ViewObject.FontSize=20
        label.ViewObject.TextColor=(.10,.16,.22)
        labels.append(label)
    preview.recompute()
    view=Gui.activeDocument().mdiViewsOfType('Gui::View3DInventor')[0]
    def camera(focus,height):
        z=App.Vector(0,-.8,1.5);x=App.Vector(1,0,0)
        rot=App.Rotation(x,z.cross(x),z,'ZXY');z.normalize()
        p=App.Vector(*focus)+z*1000;a=rot.Axis
        view.setCamera('#Inventor V2.1 ascii\nOrthographicCamera { viewportMapping ADJUST_CAMERA position %g %g %g orientation %g %g %g %g nearDistance 1 farDistance 2000 aspectRatio 1 focalDistance 1000 height %g }'%(p.x,p.y,p.z,a.x,a.y,a.z,rot.Angle,height))
        Gui.updateGui();view.redraw()
    camera((0,6,0),270)
    view.saveImage(os.path.join(OUT,'plates_separate.png'),1800,1100,'White')
    for label in labels:label.Visibility=False
    for obj,(name,title,length,qty,xyz) in zip(copies,specs):
        for other in copies:other.Visibility=(other==obj)
        camera(xyz,145 if name=='UpperB' else 105)
        view.saveImage(os.path.join(OUT,name+'.png'),1800 if name=='UpperB' else 1100,650 if name=='UpperB' else 850,'White')
    print('Saved separate plate previews:',OUT)
finally:
    App.closeDocument(preview.Name)
    App.setActiveDocument(source.Name)
