"""Temporary planar reconstruction of the original base/thumb transition."""
import json
import math
import FreeCAD as App
import Part


def build_guides(doc, root):
    source_path = root.parent/'Ergo-S-1'/'Ergo-S-1.FCStd'
    original = next((d for d in App.listDocuments().values() if d.FileName == str(source_path)), None)
    opened = original is None
    if opened:
        original = App.openDocument(str(source_path), True)
    pose = doc.Socket_T01.Placement
    inverse = pose.inverse()
    try:
        source = original.LeftKeywell.Shape.copy()
        source.Placement = original.Left.Placement.multiply(source.Placement)
        # Actual original junction points, measured in the T01 seating plane.
        bracket = [inverse.multVec(v.Point) for v in source.Faces[1190].Vertexes
                   if abs(inverse.multVec(v.Point).z) < 1e-6]
        assert len(bracket) == 1
        original_r = bracket[0]
        top_thumb = [inverse.multVec(v.Point) for v in source.Faces[1522].Vertexes
                     if abs(inverse.multVec(v.Point).z) < 1e-6]
        original_j = min(top_thumb, key=lambda p: p.y)
    finally:
        if opened:
            App.closeDocument(original.Name)
        App.setActiveDocument(doc.Name)

    volumes = [doc.Body.Shape.Volume, doc.ThumbBody.Shape.Volume]
    tips = [doc.Body.Tip,doc.ThumbBody.Tip]
    params = doc.MainParameters
    hx = params.TileWidth.Value/2
    xmax = hx+params.BridgeSag.Value
    front = -hx-params.EndExtension.Value
    depth = params.PlateDepth.Value
    top, bottom = {}, {}
    references = {
        'A': ('Socket_C5_R5', xmax, front),
        'B': ('Socket_C5_R5', xmax, hx),
        'B2': ('Socket_C5_R4', xmax, -hx),
        'C': ('Socket_C6_R4', -hx, front),
        'D': ('Socket_C6_R4', xmax, front),
        'E': ('Socket_C6_R4', xmax, hx),
    }
    for key, (name,x,y) in references.items():
        socket = doc.getObject(name)
        top[key] = socket.Placement.multVec(App.Vector(x,y,0))
        bottom[key] = socket.Placement.multVec(App.Vector(x,y,-depth))
    # End the temporary transition on the current outer thumb edge. The
    # original perimeter differs from today's compact planar plate.
    boundary = [inverse.multVec(v.Point) for v in doc.ThumbOutline.Shape.Vertexes]
    minimum_x = min(p.x for p in boundary)
    left = max((p for p in boundary if abs(p.x-minimum_x) < 1e-6), key=lambda p:p.y)
    maximum_y = max(p.y for p in boundary)
    upper = min((p for p in boundary if abs(p.y-maximum_y) < 1e-6), key=lambda p:p.x)
    edge = upper-left
    fraction = (original_j-left).dot(edge)/edge.dot(edge)
    assert 0 < fraction < 1
    local = {'L': App.Vector(left.x,left.y,0),
             'J': App.Vector(*(left+edge*fraction)),
             'U': App.Vector(upper.x,upper.y,0),
             'R': App.Vector(original_r.x,left.y,0)}
    for key, point in local.items():
        point.z = 0
        top[key] = pose.multVec(point)
        bottom[key] = pose.multVec(point-App.Vector(0,0,depth))

    # Original face 1699 is a warped four-corner surface. Keep a faceted
    # construction: select the diagonal giving the gentler planar break.
    variants = [[('L','J','D'),('L','D','C')], [('L','J','C'),('J','D','C')]]

    def triangle_normal(keys, points):
        a,b,c = [points[k] for k in keys]
        n = (b-a).cross(c-a)
        n.normalize()
        return n

    def diagonal_angle(triangles):
        angles = []
        for points in (top,bottom):
            n1,n2 = [triangle_normal(tri,points) for tri in triangles]
            angles.append(min(n1.getAngle(n2),n1.getAngle(-n2)))
        return max(angles)

    centre_triangles = min(variants,key=diagonal_angle)
    patches = [('C5Edge',('A','B','R'),'1191 / 1198'),
               ('Corner',('B','B2','C'),'408 / 407'),
               ('CornerToBrace',('B','C','R'),'1408 / 23'),
               ('BraceToThumb',('R','C','L'),'1525 / 22'),
               ('Centre1',centre_triangles[0],'1699 / 20'),
               ('Centre2',centre_triangles[1],'1699 / 20'),
               ('ThumbEdge',('J','U','D'),'1523 / 1568'),
               ('C6Edge',('D','U','E'),'1479 / 1570')]

    group = doc.getObject('BaseThumbOriginalGuides')
    if group is None:
        group = doc.addObject('App::DocumentObjectGroup','BaseThumbOriginalGuides')
    group.Label = 'Base–thumb — original transition, temporary faces'
    for prop,value in [('SourceFile',str(source_path)),
                       ('Description','Original transition topology fitted to current socket-rim edges. Surfaces only; no solid or fastener.'),
                       ('Thickness','Current MainParameters.PlateDepth; upper/lower socket rims retain their own normals.')]:
        if prop not in group.PropertiesList:
            group.addProperty('App::PropertyString',prop,'Reference')
        setattr(group,prop,value)
    normal = pose.Rotation.multVec(App.Vector(0,0,1))
    report = {'source':str(source_path),'representation':'temporary planar faces, no solids',
              'plate_depth_mm':depth,'dihedral_at_central_diagonal_deg':math.degrees(diagonal_angle(centre_triangles)),
              'original_thumb_bracket_point':list(original_r),
              'original_thumb_fan_point':list(original_j),
              'thumb_edge_fraction':fraction,'layers':{},'patches':[]}
    for layer,points,colour in [('Upper',top,(1.,.78,.28)),('Lower',bottom,(.28,.72,1.))]:
        subgroup = doc.getObject('BaseThumbGuides'+layer)
        if subgroup is None:
            subgroup = doc.addObject('App::DocumentObjectGroup','BaseThumbGuides'+layer)
        subgroup.Label = layer+' — temporary transition faces'
        group.addObject(subgroup)
        areas = []
        for key, vertices, source_faces in patches:
            name = 'BaseThumbGuide_'+layer+'_'+key
            obj = doc.getObject(name)
            if obj is None:
                obj = doc.addObject('Part::Feature',name)
            obj.Label = layer+' — '+key
            corners = [points[k] for k in vertices]
            shape = Part.Face(Part.makePolygon(corners+[corners[0]]))
            if (shape.normalAt(0,0).dot(normal)>0) != (layer=='Upper'):
                shape.reverse()
            assert shape.isValid() and isinstance(shape.Surface,Part.Plane)
            assert len(shape.Solids) == 0
            obj.Shape = shape
            subgroup.addObject(obj)
            for prop,value in [('OriginalFaces',source_faces),('BoundaryVertices',', '.join(vertices))]:
                if prop not in obj.PropertiesList:
                    obj.addProperty('App::PropertyString',prop,'Reference')
                setattr(obj,prop,value)
            if obj.ViewObject is not None:
                obj.ViewObject.ShapeColor = colour
                obj.ViewObject.LineColor = (.45,.31,.06) if layer=='Upper' else (.04,.28,.45)
                obj.ViewObject.Transparency = 45
                obj.ViewObject.LineWidth = 2.
                obj.ViewObject.DisplayMode = 'Flat Lines'
            obj.Visibility = True
            areas.append(shape.Area)
            report['patches'].append({'object':name,'vertices':list(vertices),
                                     'original_faces':source_faces,'area_mm2':shape.Area})
        subgroup.Visibility = True
        report['layers'][layer] = {'face_count':len(patches),'area_mm2':sum(areas),
                                  'vertices_world':{k:list(v) for k,v in points.items()}}
    group.Visibility = True
    doc.recompute()
    assert all(abs(a-b) < 1e-6 for a,b in zip(volumes,[doc.Body.Shape.Volume,doc.ThumbBody.Shape.Volume]))
    assert doc.Body.Tip == tips[0] and doc.ThumbBody.Tip == tips[1]
    (root/'base-thumb-original-guides.json').write_text(json.dumps(report,indent=2)+'\n')
    return report
