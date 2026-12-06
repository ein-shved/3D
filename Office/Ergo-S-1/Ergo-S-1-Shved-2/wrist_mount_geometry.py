"""Hollow wrist-side mounting cornice following the four terminal column planes."""
import FreeCAD as App
import Part
import math

def make_closed_skin(lower,upper,polygons):
    n=len(lower)
    vertices=lower+upper
    def face(ids):
        points=[vertices[i] for i in ids]
        return Part.Face(Part.makePolygon(points+[points[0]]))
    triangles=[]
    for poly in polygons:
        for j in range(1,len(poly)-1):triangles.append([poly[0],poly[j],poly[j+1]])
    from collections import Counter
    edges=Counter(tuple(sorted((a,b))) for tri in triangles for a,b in zip(tri,tri[1:]+tri[:1]))
    assert max(edges.values())==2
    boundary=[(a,b) for tri in triangles for a,b in zip(tri,tri[1:]+tri[:1]) if edges[tuple(sorted((a,b)))]==1]
    faces=[]
    for tri in triangles:
        faces.append(face(list(reversed(tri))))
        faces.append(face([i+n for i in tri]))
    for a,b in boundary:
        faces.append(face([a,b,b+n]));faces.append(face([a,b+n,a+n]))
    shell=Part.makeShell(faces);shell.sewShape()
    solid=Part.makeSolid(shell)
    if solid.Volume<0:solid.reverse()
    assert solid.isValid() and len(solid.Solids)==1
    return solid.removeSplitter()

def make_ribbon(profiles):
    # One closed rectangular-section wall swept along a mitered open polyline.
    vertices=[p for section in profiles for p in section]
    indices=[]
    for i in range(len(profiles)-1):
        for j in range(4):indices.append([4*i+j,4*(i+1)+j,4*(i+1)+(j+1)%4,4*i+(j+1)%4])
    indices.extend([[3,2,1,0],[4*(len(profiles)-1)+j for j in range(4)]])
    faces=[]
    for poly in indices:
        for j in range(1,len(poly)-1):
            pts=[vertices[k] for k in [poly[0],poly[j],poly[j+1]]]
            if (pts[1]-pts[0]).cross(pts[2]-pts[0]).Length>1e-10:
                faces.append(Part.Face(Part.makePolygon(pts+[pts[0]])))
    shell=Part.makeShell(faces);shell.sewShape()
    solid=Part.makeSolid(shell)
    if solid.Volume<0:solid.reverse()
    assert solid.isValid() and len(solid.Solids)==1
    return solid.removeSplitter()

def build_wrist_mount(doc,shelf_thickness=3.0,wall=2.4,root_overlap=.8):
    n=App.Vector(doc.WristMountLayout.PlaneNormal);n.normalize()
    points=[v.Point for v in doc.MainPlate.Shape.Vertexes]
    support=max(points,key=lambda p:n.dot(p));height=n.dot(support)
    width=float(doc.MainParameters.get('B5').Value);half=width/2
    sag=float(doc.MainParameters.get('B4').Value)
    depth=float(doc.MainParameters.get('B2').Value)
    rear=[];tips=[];floor_rear=[];normals=[]
    for col,row in [(1,4),(2,5),(3,5),(4,5)]:
        pose=doc.getObject('Socket_C%d_R%d'%(col,row)).Placement
        axis=pose.Rotation.multVec(App.Vector(0,0,1))
        forward=-pose.Rotation.multVec(App.Vector(0,1,0))
        for x in [-half,half+sag]:
            p=pose.multVec(App.Vector(x,-half,-depth))
            overlap=pose.multVec(App.Vector(x,-half+root_overlap,-depth))
            end=p+forward*((height-n.dot(p))/n.dot(forward))
            rear.append(p);floor_rear.append(overlap);tips.append(end);normals.append(axis)
    upper_rear=[p+n*(height-n.dot(p)) for p in rear]
    outline=upper_rear+list(reversed(tips))
    roof_face=Part.Face(Part.makePolygon(outline+[outline[0]]))
    assert roof_face.isValid()
    roof=roof_face.extrude(-n*shelf_thickness)

    floor_bottom=floor_rear+tips
    floor_top=[p+normals[i%8]*wall for i,p in enumerate(floor_bottom)]
    panels=[[i,i+1,i+9,i+8] for i in range(7)]
    # Orient the lower-surface grid upward in assembly coordinates.
    for j,ids in enumerate(panels):
        if (floor_bottom[ids[1]]-floor_bottom[ids[0]]).cross(floor_bottom[ids[2]]-floor_bottom[ids[0]]).z<0:panels[j]=list(reversed(ids))
    floor=make_closed_skin(floor_bottom,floor_top,panels)
    # No floor/wall may rise above the chosen shelf plane.
    u=App.Vector(1,0,0)-n*n.x;u.normalize();v=n.cross(u)
    rot=App.Rotation(u,v,n,'ZXY')
    clip=Part.makeBox(1000,1000,1000,App.Vector(-500,-500,-1000))
    clip.Placement=App.Placement(n*height,rot)
    floor=floor.common(clip)
    assert floor.isValid() and floor.Solids

    inward=[]
    for i in range(7):
        tangent=upper_rear[i+1]-upper_rear[i];tangent.normalize()
        inner=tangent.cross(n);inner.normalize();inward.append(inner)
    profiles=[]
    for i in range(8):
        if i==0:delta=inward[0]*wall
        elif i==7:delta=inward[-1]*wall
        else:
            bisector=inward[i-1]+inward[i];bisector.normalize()
            delta=bisector*min(wall/max(.15,bisector.dot(inward[i])),wall*4)
        profiles.append([rear[i],rear[i]+delta,upper_rear[i]+delta,upper_rear[i]])
    back=make_ribbon(profiles)
    back=back.common(clip)

    sides=[]
    for index,sign in [(0,1),(7,-1)]:
        a=rear[index];b=tips[index];c=upper_rear[index]
        direction=(b-a).cross(c-a);direction.normalize()
        if direction.x*sign<0:direction=-direction
        triangle=Part.Face(Part.makePolygon([a,b,c,a]))
        side=triangle.extrude(direction*wall)
        sides.append(side.common(clip))
    components={'WristShelf':roof,'WristFloor':floor,'WristBackWall':back,'WristLeftWall':sides[0],'WristRightWall':sides[1]}
    # Keep the existing C1 build-plane landing as the lowest print surface.
    # Otherwise the new lip would protrude below the main plate in print space.
    build_plane_x=float(doc.MainPlate.BuildPlaneX.Value)
    landing_clip=Part.makeBox(1000,1000,1000,App.Vector(build_plane_x,-500,-500))
    components={name:shape.common(landing_clip).removeSplitter() for name,shape in components.items()}
    for key,shape in components.items():
        print(key,'valid',shape.isValid(),'solids',len(shape.Solids),'volume',shape.Volume,flush=True)
        assert shape.isValid() and shape.Solids,key
    shapes=list(components.values())
    mount=shapes[0].multiFuse(shapes[1:],1e-6).removeSplitter()
    print('Mount fusion',mount.isValid(),len(mount.Solids),mount.Volume,flush=True)
    assert mount.isValid() and len(mount.Solids)==1
    # Apply the same switch cut tools to all added material near the seat roots.
    mount=mount.cut(doc.AllSwitchCutouts.Shape,1e-6).removeSplitter()
    print('Mount cut',mount.isValid(),len(mount.Solids),mount.Volume,flush=True)
    assert mount.isValid() and len(mount.Solids)==1
    common=mount.common(doc.MainPlate.Shape,1e-6)
    print('Root overlap',common.Volume,flush=True)
    assembled=doc.MainPlate.Shape.fuse(mount,1e-6).removeSplitter()
    print('Assembled',assembled.isValid(),len(assembled.Solids),assembled.Volume,flush=True)
    assert assembled.isValid() and len(assembled.Solids)==1
    # Boolean seams can enclose sub-micron sliver voids at the root. Fill only
    # microscopic closed cavities, leaving the intended hollow chambers intact.
    seals=[]
    for shell in assembled.Shells:
        if shell.Area>=1.0:continue
        void=Part.makeSolid(shell.copy())
        if void.Volume<0:void.reverse()
        if 0<void.Volume<.001:seals.append(void)
    if seals:
        assembled=assembled.multiFuse(seals,1e-6).removeSplitter()
        components['WristRootSeal']=Part.makeCompound(seals)
    assert assembled.isValid() and len(assembled.Solids)==1
    return components,mount,assembled,{'plane_normal':list(n),'plane_offset':height,'support_point':list(support),'shelf_thickness_mm':shelf_thickness,'wall_thickness_mm':wall,'root_overlap_mm':root_overlap,'root_common_volume_mm3':common.Volume,'mount_volume_mm3':mount.Volume,'assembly_volume_mm3':assembled.Volume,'filled_micro_void_count':len(seals),'filled_micro_void_volume_mm3':sum(x.Volume for x in seals)}
