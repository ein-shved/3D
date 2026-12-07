"""Rebuild the continuous main-plate stock from the 28 native seat sketches."""
import FreeCAD as App
import Part
from collections import Counter

def build_skin(keys, width=16.4, depth=3.0, width_x=None, centre_x=0.0, end_extension=0.0):
    # width is the Y dimension. X can include the one-sided bridge allowance
    # while retaining the same shelf on both actual opening edges.
    h=width/2
    hx=(width if width_x is None else width_x)/2
    tops=[];bottoms=[];cells={};polygons=[]
    last_rows={col:max(int(key.rsplit('R',1)[1]) for key in keys if key.startswith('C%d_'%col)) for col in range(1,7)}
    def vertex(top,bottom):
        index=len(tops);tops.append(top);bottoms.append(bottom);return index
    for key in sorted(keys):
        pose=keys[key].Placement
        col=int(key[1]);row=int(key.rsplit('R',1)[1])
        ymin=-h-(end_extension if row==last_rows[col] else 0.0)
        ymax=h+(end_extension if row==1 else 0.0)
        cells[key]=[vertex(pose.multVec(App.Vector(x,y,0)),pose.multVec(App.Vector(x,y,-depth))) for x,y in [(centre_x-hx,ymin),(centre_x+hx,ymin),(centre_x+hx,ymax),(centre_x-hx,ymax)]]
        polygons.append(cells[key])
    for key in sorted(keys):
        c=int(key[1]);r=int(key[-1]);a=cells[key]
        nextcol='C%d_R%d'%(c+1,r)
        nextrow='C%d_R%d'%(c,r+1)
        if nextcol in keys:
            b=cells[nextcol];polygons.append([a[1],b[0],b[3],a[2]])
        if nextrow in keys:
            b=cells[nextrow];polygons.append([a[0],b[3],b[2],a[1]])
    for c in range(1,6):
        for r in range(1,5):
            names=['C%d_R%d'%(c,r),'C%d_R%d'%(c+1,r),'C%d_R%d'%(c+1,r+1),'C%d_R%d'%(c,r+1)]
            if all(n in keys for n in names):
                a,b,c1,d=[cells[n] for n in names]
                polygons.append([a[1],b[0],c1[3],d[2]])
    # One planar landing edge, continuous along C1.
    left=[i for key,ids in cells.items() if key.startswith('C1_') for i in [ids[0],ids[3]]]
    bed_x=min(min(tops[i].x,bottoms[i].x) for i in left)-0.6
    bed={i:vertex(App.Vector(bed_x,tops[i].y,tops[i].z),App.Vector(bed_x,bottoms[i].y,bottoms[i].z)) for i in left}
    for r in range(1,5):
        a=cells['C1_R%d'%r]
        polygons.append([a[0],a[3],bed[a[3]],bed[a[0]]])
        if r<4:
            b=cells['C1_R%d'%(r+1)]
            polygons.append([a[0],bed[a[0]],bed[b[3]],b[3]])
    triangles=[]
    for ids in polygons:
        area=sum(tops[ids[i]].x*tops[ids[(i+1)%len(ids)]].y-tops[ids[(i+1)%len(ids)]].x*tops[ids[i]].y for i in range(len(ids)))
        if area<0:ids=list(reversed(ids))
        for j in range(1,len(ids)-1):
            tri=[ids[0],ids[j],ids[j+1]]
            cross=(tops[tri[1]]-tops[tri[0]]).cross(tops[tri[2]]-tops[tri[0]])
            if cross.z<0:print('FOLDED TOP TRIANGLE',tri,cross,flush=True)
            triangles.append(tri)
    edge_count=Counter(tuple(sorted((a,b))) for tri in triangles for a,b in zip(tri,tri[1:]+tri[:1]))
    assert max(edge_count.values())==2,edge_count
    boundary=[(a,b) for tri in triangles for a,b in zip(tri,tri[1:]+tri[:1]) if edge_count[tuple(sorted((a,b)))]==1]
    def face(points):return Part.Face(Part.makePolygon(points+[points[0]]))
    faces=[]
    for tri in triangles:
        faces.append(face([tops[i] for i in tri]))
        faces.append(face([bottoms[i] for i in reversed(tri)]))
    for a,b in boundary:
        # Two triangles per potentially non-planar side wall.
        faces.append(face([tops[b],tops[a],bottoms[a]]))
        faces.append(face([tops[b],bottoms[a],bottoms[b]]))
    shell=Part.makeShell(faces)
    shell.sewShape()
    print('Skin shell',len(tops),'vertices',len(triangles),'top triangles','closed',shell.isClosed(),'valid',shell.isValid(),flush=True)
    solid=Part.makeSolid(shell)
    if solid.Volume<0:solid.reverse()
    print('Skin solid',solid.Volume,solid.isValid(),len(solid.Solids),flush=True)
    assert solid.isValid() and len(solid.Solids)==1
    return solid.removeSplitter(),bed_x
