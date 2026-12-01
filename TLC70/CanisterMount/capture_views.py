"""Capture stable orthographic views without animated camera transitions."""
import FreeCAD as App, FreeCADGui as Gui
import os
ROOT=os.path.dirname(os.path.abspath(__file__))
d=App.getDocument('CanisterMount')
d.RoofKeepout.Visibility=False
view=Gui.activeDocument().mdiViewsOfType('Gui::View3DInventor')[0]
def camera(z, x, height):
    rotation=App.Rotation(x,z.cross(x),z,'ZXY')
    direction=App.Vector(z);direction.normalize()
    position=App.Vector(float(d.Params.get('tube_pitch')),0,20)+direction*1000
    axis=rotation.Axis
    view.setCamera('#Inventor V2.1 ascii\nOrthographicCamera { viewportMapping ADJUST_CAMERA position %g %g %g orientation %g %g %g %g nearDistance 1 farDistance 2000 aspectRatio 1 focalDistance 1000 height %g }'%(position.x,position.y,position.z,axis.x,axis.y,axis.z,rotation.Angle,height))
    Gui.updateGui();view.redraw()
camera(App.Vector(.35,-1,.65),App.Vector(1,.35,0),500)
view.saveImage(os.path.join(ROOT,'assembly.png'),1800,1000,'White')
camera(App.Vector(0,-1,0),App.Vector(1,0,0),280)
view.saveImage(os.path.join(ROOT,'assembly_side.png'),1800,600,'White')
camera(App.Vector(.35,-1,.65),App.Vector(1,.35,0),500)
print('Saved assembly and side views')
