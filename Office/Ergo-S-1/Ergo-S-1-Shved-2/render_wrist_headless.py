"""Orthographic CAD previews from the actual FreeCAD tessellation, without GUI."""
import json
import math
import struct
import zipfile
import xml.etree.ElementTree as ET
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from matplotlib import font_manager


def render_document(doc,root,basename='wrist-cad-seams',views=None,focus_points=None,
                    show_inset=True,highlight_track=True,highlight_polylines=None,
                    mesh_deflection=.1,smooth_shading=False,focus_padding=6.):
    with zipfile.ZipFile(root/'Ergo-S-1-Shved-2.FCStd') as archive:
        gui=ET.fromstring(archive.read('GuiDocument.xml'))
        colors={}
        for view in gui.iter('ViewProvider'):
            for prop in view.iter('Property'):
                if prop.get('name')=='ShapeAppearance':
                    node=prop.find('MaterialList')
                    data=archive.read(node.get('file'))
                    count=struct.unpack('<I',data[:4])[0]
                    colors[view.get('name')]=[(data[4+i*24+7]/255,data[4+i*24+6]/255,data[4+i*24+5]/255)
                                              for i in range(count)]
    names=['BaseRemainingSeamsChamfer','ThumbRemainingSeamsChamfer']
    names += [o.Name for o in doc.Objects if o.TypeId=='Part::Feature' and o.Name.startswith('Wrist')
              and o.Visibility and 'Plane' not in o.Name and o.Shape.Faces]
    triangles=[];rgb=[];lines=[];vertex_colors=[]
    light=np.array([-.35,-.3,1.]);light/=np.linalg.norm(light)
    focus_frames=[]
    if focus_points is not None and views is not None:
        for _,camera,vertical,_ in views:
            camera=np.asarray(camera,dtype=float);camera/=np.linalg.norm(camera)
            vertical=np.asarray(vertical,dtype=float)-camera*np.dot(vertical,camera)
            vertical/=np.linalg.norm(vertical)
            frame=np.column_stack([np.cross(vertical,camera),vertical,camera])
            projected=np.asarray(focus_points)@frame
            lo=projected[:,:2].min(axis=0)-focus_padding
            hi=projected[:,:2].max(axis=0)+focus_padding
            center=(lo+hi)/2
            scale=min(1630/(hi[0]-lo[0]),1160/(hi[1]-lo[1]))
            # Include the full viewport after aspect-ratio fitting, not just
            # the focus rectangle; otherwise edge-of-frame triangles disappear.
            half_view=np.array([850.,625.])/scale+.2
            focus_frames.append((frame,center-half_view,center+half_view))
    for name in names:
        obj=doc.getObject(name)
        palette=colors.get(name,[(.88,.73,.47)])
        if name=='WristUpperClosedToRed' and len(obj.Shape.Faces)==2:
            palette=[palette[0],colors.get('WristRestFittedUpperSurface',[palette[-1]])[0]]
        print('Mesh',name,len(obj.Shape.Faces),len(palette),flush=True)
        for i,face in enumerate(obj.Shape.Faces):
            vertices,indices=face.tessellate(mesh_deflection if name.startswith('Wrist') else .1)
            xyz=np.array([tuple(p) for p in vertices])
            if not len(indices):continue
            indices=np.asarray(indices)
            if focus_frames:
                visible=np.zeros(len(indices),dtype=bool)
                for frame,lo,hi in focus_frames:
                    projected=xyz@frame
                    bounds=projected[indices][...,:2]
                    visible|=np.all(bounds.max(axis=1)>=lo,axis=1)&np.all(bounds.min(axis=1)<=hi,axis=1)
                indices=indices[visible]
                if not len(indices):continue
            if smooth_shading:
                active=np.unique(indices)
                support=face.Surface
                if type(support).__name__=='BSplineSurface':
                    support.segment(*face.ParameterRange)
                exact=np.array([tuple(face.normalAt(*support.parameter(vertices[j]))) for j in active])
                intensity=np.ones(len(vertices))
                intensity[active]=.58+.42*np.abs(exact@light)
                color=np.asarray(palette[min(i,len(palette)-1)])
                vertex_colors.append(color[None,None,:]*intensity[np.asarray(indices)][:,:,None]*255)
            xyz=xyz[np.array(indices)]
            triangles.append(xyz)
            rgb.append(np.tile(palette[min(i,len(palette)-1)],(len(indices),1)))
        for edge in obj.Shape.Edges:
            points=edge.discretize(Deflection=.08)
            if len(points)>1:lines.append(np.array([tuple(p) for p in points]))
    triangles=np.concatenate(triangles);rgb=np.concatenate(rgb)
    vertex_colors=np.concatenate(vertex_colors) if smooth_shading else None
    normals=np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0])
    normals/=np.maximum(1e-20,np.linalg.norm(normals,axis=1))[:,None]
    rgb=np.clip(rgb*(.58+.42*np.abs(normals@light))[:,None]*255,0,255).astype(np.uint8)
    report=json.loads((root/'wrist-round-profile-report.json').read_text()) if (root/'wrist-round-profile-report.json').exists() else json.loads((root/'wrist-rest-fit-report.json').read_text())['front_round']
    up=np.array(report.get('average_upper_plane_normal',[-.1185156995,-.2171821014,.9689096778]))
    n=np.array(tuple(doc.WristSideTangentPlane.Shape.Faces[0].normalAt(0,0)))
    healed=doc.WristUpperClosedToRed.Shape
    if getattr(doc.WristUpperClosedToRed,'SharpJunction',False):
        seam_report=json.loads((root/'wrist-sharp-junction-report.json').read_text())
        edge_indices=seam_report['sharp_edge_indices']
    else:
        seam_report=json.loads((root/'wrist-cad-continuity-report.json').read_text())
        edge_indices=seam_report['chain_edge_indices']
    highlighted=[np.array([tuple(p) for p in healed.Edges[i-1].discretize(Number=301)]) for i in edge_indices]
    if not highlight_track:
        highlighted=[]
    if highlight_polylines is not None:
        highlighted.extend(np.asarray(points) for points in highlight_polylines)
    anchor=np.array([4.2,80.4,25.6])
    font=ImageFont.truetype(font_manager.findfont('DejaVu Sans'),25)
    small=ImageFont.truetype(font_manager.findfont('DejaVu Sans'),18)
    if views is None:
        views=[('top',up,np.array([0.,1.,0.]),'Сверху'),('side',n,up,'Со стороны C1 / мизинца')]
    outputs=[]
    def raster(normal,vertical,width,height,detail=False):
        normal=normal/np.linalg.norm(normal);vertical=vertical-normal*(vertical@normal);vertical/=np.linalg.norm(vertical)
        horizontal=np.cross(vertical,normal)
        frame=np.column_stack([horizontal,vertical,normal])
        xyz=triangles@frame
        if detail:
            center=anchor@frame;lo=center[:2]-np.array([5.5,4.6]);hi=center[:2]+np.array([5.5,4.6])
        elif focus_points is not None:
            focus=np.asarray(focus_points)@frame
            lo=focus[:,:2].min(axis=0)-focus_padding;hi=focus[:,:2].max(axis=0)+focus_padding
        else:
            lo=xyz[:,:,:2].min(axis=(0,1));hi=xyz[:,:,:2].max(axis=(0,1))
            center=(lo+hi)*.5
        center=(lo+hi)*.5
        scale=min((width-70)/(hi[0]-lo[0]),(height-90)/(hi[1]-lo[1]))
        def project(p):
            p=p@frame
            return np.column_stack([(p[:,0]-center[0])*scale+width/2,
                                    height/2-(p[:,1]-center[1])*scale,p[:,2]])
        flat=project(triangles.reshape(-1,3)).reshape(-1,3,3)
        canvas=np.full((height,width,3),[246,248,251],dtype=np.uint8)
        depth=np.full((height,width),-np.inf)
        for triangle_index,(tri,color) in enumerate(zip(flat,rgb)):
            x0=max(0,int(np.floor(tri[:,0].min())));x1=min(width-1,int(np.ceil(tri[:,0].max())))
            y0=max(0,int(np.floor(tri[:,1].min())));y1=min(height-1,int(np.ceil(tri[:,1].max())))
            if x1<x0 or y1<y0:continue
            a,b,c=tri
            denominator=(b[1]-c[1])*(a[0]-c[0])+(c[0]-b[0])*(a[1]-c[1])
            if abs(denominator)<1e-10:continue
            yy,xx=np.mgrid[y0:y1+1,x0:x1+1];xx=xx+.5;yy=yy+.5
            wa=((b[1]-c[1])*(xx-c[0])+(c[0]-b[0])*(yy-c[1]))/denominator
            wb=((c[1]-a[1])*(xx-c[0])+(a[0]-c[0])*(yy-c[1]))/denominator
            wc=1-wa-wb;z=wa*a[2]+wb*b[2]+wc*c[2]
            target=depth[y0:y1+1,x0:x1+1]
            mask=(wa>=-1e-8)&(wb>=-1e-8)&(wc>=-1e-8)&(z>target)
            target[mask]=z[mask]
            if smooth_shading:
                shades=vertex_colors[triangle_index]
                color=(wa[:,:,None]*shades[0]+wb[:,:,None]*shades[1]+wc[:,:,None]*shades[2])
                canvas[y0:y1+1,x0:x1+1][mask]=np.clip(color[mask],0,255).astype(np.uint8)
            else:
                canvas[y0:y1+1,x0:x1+1][mask]=color
        def strokes(polylines,color,always=False):
            for points in polylines:
                projected=project(points)
                for a,b in zip(projected[:-1],projected[1:]):
                    count=max(2,int(np.max(abs(b[:2]-a[:2])))+1)
                    if count>max(width,height)*3:continue
                    t=np.linspace(0,1,count);p=a[None,:]+t[:,None]*(b-a)[None,:]
                    ix=np.rint(p[:,0]).astype(int);iy=np.rint(p[:,1]).astype(int)
                    inside=(ix>=0)&(ix<width)&(iy>=0)&(iy<height);ix=ix[inside];iy=iy[inside];z=p[inside,2]
                    visible=np.ones(len(ix),dtype=bool) if always else z>=depth[iy,ix]-.12
                    canvas[iy[visible],ix[visible]]=color
        strokes(lines,[65,70,78])
        strokes(highlighted,[0,153,190],always=detail)
        return Image.fromarray(canvas)
    for suffix,normal,vertical,title in views:
        image=raster(normal,vertical,1700,1250)
        draw=ImageDraw.Draw(image)
        if show_inset:
            inset=raster(normal,vertical,500,390,True)
            image.paste(inset,(1170,825));draw.rectangle((1170,825,1669,1214),outline=(100,110,120),width=2)
            draw.text((1190,835),'Стык крупным планом',font=small,fill=(35,45,55))
        draw.text((40,24),title,font=font,fill=(35,45,55))
        path=root/'Views'/(basename+'-'+suffix+'.png');image.save(path);outputs.append(str(path))
        print('Rendered',path,flush=True)
    return outputs
