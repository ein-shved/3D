"""Fill only the space bounded by the approved continuation surfaces."""
import FreeCAD as App
import Part

def _face(points):
    return Part.Face(Part.makePolygon(points+[points[0]]))

def _orient(face,direction):
    u0,u1,v0,v1=face.ParameterRange
    if face.normalAt((u0+u1)/2,(v0+v1)/2).dot(direction)<0:face.reverse()
    return face

def _triangulate_xy(points):
    """Ear-clip a simple projected polygon without flattening its 3D vertices."""
    ids=list(range(len(points)))
    area=sum(points[ids[i]].x*points[ids[(i+1)%len(ids)]].y-points[ids[(i+1)%len(ids)]].x*points[ids[i]].y for i in range(len(ids)))
    if area<0:ids.reverse()
    def cross(a,b,c):return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x)
    def inside(p,a,b,c):
        return cross(a,b,p)>=-1e-10 and cross(b,c,p)>=-1e-10 and cross(c,a,p)>=-1e-10
    triangles=[]
    while len(ids)>3:
        for j in range(len(ids)):
            a,b,c=ids[j-1],ids[j],ids[(j+1)%len(ids)]
            if cross(points[a],points[b],points[c])<=1e-10:continue
            if any(inside(points[k],points[a],points[b],points[c]) for k in ids if k not in [a,b,c]):continue
            triangles.append([points[a],points[b],points[c]])
            ids.pop(j)
            break
        else:raise RuntimeError('Cannot triangulate continuation transition')
    triangles.append([points[i] for i in ids])
    return triangles

def build_fill(doc,join_overlap=.05):
    n=App.Vector(doc.WristMountLayout.PlaneNormal);n.normalize()
    height=float(doc.WristMountLayout.PlaneOffset.Value)
    half=float(doc.MainParameters.get('B5').Value)/2
    sag=float(doc.MainParameters.get('B4').Value)
    depth=float(doc.MainParameters.get('B2').Value)
    extension=float(doc.MainParameters.get('B9').Value)
    bed=float(doc.MainPlate.BuildPlaneX.Value)
    clip=Part.makeBox(1000,1000,1000,App.Vector(bed,-500,-500))
    faces=[];sections={};left={}
    for level,z in [('upper',0.),('lower',-depth)]:
        outward=App.Vector(0,0,1 if level=='upper' else -1)
        for col,row in [(1,4),(2,5),(3,5),(4,5)]:
            pose=doc.getObject('Socket_C%d_R%d'%(col,row)).Placement
            forward=-pose.Rotation.multVec(App.Vector(0,1,0))
            roots=[pose.multVec(App.Vector(x,-half-extension+join_overlap,z)) for x in [-half,half+sag]]
            tips=[]
            for root in roots:
                t=(height-n.dot(root))/n.dot(forward)
                assert t>0
                tips.append(root+forward*t)
            panel=_face([roots[0],roots[1],tips[1],tips[0]])
            if col==1:
                outside=App.Vector(bed,roots[0].y,roots[0].z)
                crossing=(bed-roots[0].x)/forward.x
                distance=(height-n.dot(roots[0]))/n.dot(forward)
                assert 0<crossing<distance
                meet=roots[0]+forward*crossing
                landing=_face([outside,roots[0],meet])
                faces.append(_orient(landing,outward))
                panel=panel.common(clip).Faces[0]
                end_points=[v.Point for v in panel.Vertexes if abs(n.dot(v.Point)-height)<1e-7]
                assert len(end_points)==2
                inverse=pose.inverse()
                tips=sorted(end_points,key=lambda p:inverse.multVec(p).x)
                left[level]=[outside,meet,tips[0]]
            faces.append(_orient(panel,outward))
            sections[(level,col)]={'roots':roots,'tips':tips}

        # Match the actual stepped rear interface of the main plate. In
        # particular, do not restore the removed C1_R4--C2_R5 corner triangle.
        a=sections[(level,1)];b=sections[(level,2)]
        pose4=doc.Socket_C2_R4.Placement;pose5=doc.Socket_C2_R5.Placement
        intermediate=[pose4.multVec(App.Vector(-half,-half,z)),pose5.multVec(App.Vector(-half,half,z))]
        gap=[a['roots'][1]]+intermediate+[b['roots'][0],b['tips'][0],a['tips'][1]]
        for tri in _triangulate_xy(gap):faces.append(_orient(_face(tri),outward))
        for col in [2,3]:
            a=sections[(level,col)];b=sections[(level,col+1)]
            gap=[a['roots'][1],b['roots'][0],b['tips'][0],a['tips'][1]]
            for tri in _triangulate_xy(gap):faces.append(_orient(_face(tri),outward))
        root_path=[left[level][0],sections[(level,1)]['roots'][0],sections[(level,1)]['roots'][1]]+intermediate
        for col in [2,3,4]:root_path.extend(sections[(level,col)]['roots'])
        sections[(level,'rear')]=root_path

    # The yellow band is exactly the terminal cap of the solid.
    up=[];down=[]
    for col in [1,2,3,4]:
        up.extend(sections[('upper',col)]['tips'])
        down.extend(sections[('lower',col)]['tips'])
    cap=_face(up+list(reversed(down)))
    faces.append(_orient(cap,n))

    # The left wall remains precisely on the original print-landing plane.
    left_loop=left['upper']+list(reversed(left['lower']))
    faces.append(_orient(_face(left_loop),App.Vector(-1,0,0)))
    a=sections[('upper',4)];b=sections[('lower',4)]
    right=_face([a['roots'][1],a['tips'][1],b['tips'][1],b['roots'][1]])
    axis=doc.Socket_C4_R5.Placement.Rotation.multVec(App.Vector(1,0,0))
    faces.append(_orient(right,axis))

    upper_rear=sections[('upper','rear')];lower_rear=sections[('lower','rear')]
    assert len(upper_rear)==len(lower_rear)
    for i in range(len(upper_rear)-1):
        # This winding points back into the original base, opposite the
        # extension's direction. Split non-planar closing quads explicitly.
        q=[upper_rear[i],upper_rear[i+1],lower_rear[i+1],lower_rear[i]]
        # Match the main skin's closing diagonal (upper right -> lower left).
        # The opposite diagonal would enclose a thin tetrahedral gap on
        # non-planar inter-column interfaces.
        for tri in [[q[0],q[1],q[3]],[q[1],q[2],q[3]]]:
            if (tri[1]-tri[0]).cross(tri[2]-tri[0]).Length>1e-10:faces.append(_face(tri))
    shell=Part.makeShell(faces);shell.sewShape()
    print('Continuation shell','closed',shell.isClosed(),'valid',shell.isValid(),'faces',len(shell.Faces),flush=True)
    assert shell.isClosed() and shell.isValid()
    solid=Part.makeSolid(shell)
    if solid.Volume<0:solid.reverse()
    solid=solid.removeSplitter()
    print('Continuation solid',solid.isValid(),len(solid.Solids),solid.Volume,flush=True)
    assert solid.isValid() and len(solid.Solids)==1
    overlap=solid.common(doc.MainPlate.Shape,1e-6)
    result=doc.MainPlate.Shape.fuse(solid,1e-6).removeSplitter()
    print('Join overlap',overlap.Volume,'filled base',result.isValid(),len(result.Solids),result.Volume,flush=True)
    assert overlap.Volume>0 and result.isValid() and len(result.Solids)==1
    return solid,result,{'join_overlap_mm':join_overlap,'join_volume_mm3':overlap.Volume,'continuation_volume_mm3':solid.Volume,'base_volume_mm3':result.Volume,'plane_normal':list(n),'plane_offset':height,'left_print_plane_x':bed,'sliced':False}
