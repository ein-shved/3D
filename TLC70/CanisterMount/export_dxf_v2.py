"""Latest one-plate/middle-M6 variant: two1:1 DXFs in exports/dxf_v2.

Original exports and plate bodies untouched. Curves independently reconstructed
and compared with exact native planar boundaries before reporting success.
"""
from pathlib import Path
import os,math,json,ast,hashlib
import FreeCAD as App
import Part

ROOT=Path(__file__).resolve().parent
DXF=str(ROOT/'exports/dxf_v2');Path(DXF).mkdir(parents=True,exist_ok=True)
d=App.getDocument('CanisterMount') if 'CanisterMount' in App.listDocuments() else App.openDocument(str(ROOT/'CanisterMount.FCStd'))
assert d.getObject('UnifiedMiddleClamp'),'V2 middle clamp not present'
S=d.UnifiedParams
def v(k):return float(S.get(k))
old_files={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (ROOT/'exports/dxf_1to1').glob('*.dxf')}
for path,function in [(ROOT/'export_drawings.py','dxf_write'),(ROOT/'validate_model.py','boundary_signature')]:
 src=path.read_text();node=next(n for n in ast.parse(src).body if isinstance(n,ast.FunctionDef) and n.name==function)
 exec(compile(ast.get_source_segment(src,node),str(path),'exec'),globals())
cx=v('plate_centre');holes=[]
for sx in (-1,1):
 for sy in (-1,1):
  holes.append((sx*v('clamp_pitch')/2-cx,sy*v('clamp_y_offset'),v('clamp_hole'),0))
  holes.append((v('tube_span')+sx*v('clamp_pitch')/2-cx,sy*v('clamp_y_offset'),v('clamp_hole'),v('front_slot_allowance')))
  holes.append((v('middle_tube_x')+sx*v('middle_clamp_pitch')/2-cx,sy*v('middle_clamp_y_offset'),v('middle_clamp_hole'),v('middle_slot_allowance')))
for sx in (-1,1):
 holes.append((sx*v('mount_pitch')/2-cx,0,v('mount_hole'),0))
 holes.append((v('mount_spacing')+sx*v('mount_pitch')/2-cx,0,v('mount_hole'),v('mount_slot_allowance')))
assert len(holes)==16
dxf_write('01_UnifiedPlate_v2',v('plate_length'),v('plate_width'),holes,v('plate_corner_radius'))
# Exact old cutting file: this part was explicitly retained unchanged by owner.
(Path(DXF)/'02_MiddleLower_v2.dxf').write_bytes((ROOT/'exports/dxf_1to1/03_Lower.dxf').read_bytes())
specs=[('01_UnifiedPlate_v2.dxf',d.UnifiedPlate,App.Vector(-v('left_extent'),-v('plate_width')/2,v('plate_bottom')),17),
       ('02_MiddleLower_v2.dxf',d.Lower,App.Vector(-float(d.Params.get('lower_length'))/2,-float(d.Params.get('plate_width'))/2,0),5)]
checks={}
for filename,body,offset,count in specs:
 data=(Path(DXF)/filename).read_text().splitlines();pairs=list(zip(data[::2],data[1::2]));entities=[];cur=None
 for code,val in pairs:
  if code=='0':
   if cur:entities.append(cur)
   cur={'type':val}
  elif cur:cur[code]=val
 if cur:entities.append(cur)
 assert not any(e['type'] in ('TEXT','MTEXT','DIMENSION') for e in entities)
 edges=[]
 for e in entities:
  if e['type']=='LINE':edges.append(Part.makeLine(App.Vector(float(e['10']),float(e['20']),0),App.Vector(float(e['11']),float(e['21']),0)))
  elif e['type']=='CIRCLE':edges.append(Part.makeCircle(float(e['40']),App.Vector(float(e['10']),float(e['20']),0)))
  elif e['type']=='ARC':
   start,end=float(e['50']),float(e['51'])
   if end<=start:end+=360
   def point(angle):
    a=math.radians(angle);return App.Vector(float(e['10'])+float(e['40'])*math.cos(a),float(e['20'])+float(e['40'])*math.sin(a),0)
   edges.append(Part.Arc(point(start),point((start+end)/2),point(end)).toShape())
 wires=[Part.Wire(group) for group in Part.sortEdges(edges)]
 assert len(wires)==count and all(w.isClosed() for w in wires),(filename,len(wires),count)
 areas=sorted([Part.Face(w).Area for w in wires],reverse=True);area=areas[0]-sum(areas[1:])
 for edge in edges:edge.translate(offset)
 shape=body.Shape
 face=max([f for f in shape.Faces if f.BoundBox.ZLength<1e-7 and abs(f.BoundBox.ZMin-shape.BoundBox.ZMin)<1e-7],key=lambda f:f.Area)
 matches=boundary_signature(edges)==boundary_signature(face.Edges)
 assert matches and abs(area-face.Area)<1e-5,(filename,matches,area,face.Area)
 checks[filename]={'quantity':1,'closed_cut_contours':len(wires),'exact_native_boundary_matches':matches,
                   'area_difference_mm2':abs(area-face.Area),'sha256':hashlib.sha256((Path(DXF)/filename).read_bytes()).hexdigest()}
for name,digest in old_files.items():assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==digest,name
notes='''TLC70 — последняя версия V2: единая полоса + средний зажим М6.
Материал обеих деталей: AISI430, толщина4 мм. Размеры в миллиметрах, DXF1:1.

01_UnifiedPlate_v2.dxf — 673.355×66.85×4 мм —1 шт.
02_MiddleLower_v2.dxf — 86×64×4 мм —1 шт.
Вторая деталь совпадает с прежней03_Lower.dxf, её пазы не менялись.

Наружные углы R5. Зенковка не нужна. Контуры замкнуты, только слой CUT.
Компенсация ширины реза не внесена — задаётся изготовителем в CAM.
После резки удалить грат и притупить острые кромки0.3–0.5 мм.
Предложенный допуск профиля/отверстий±0.2 мм согласовать с исполнителем.

Крайние трубы:4 стремянки КЕРН M8×36, по2 на трубу.
Средняя труба:4 М6×60 ISO7380 с низкими головками и одной нижней пластиной.
Пазы М6 сверху и снизу6.6×10.6 мм, вдоль длины, сетка56×40 мм.
Центрального отверстия под заклёпку нет.
Передние пазы М8:9×29 мм. Задние отверстия М8:Ø9 мм.
XTR: задняя параØ11, передняя пара пазов11×31; межосевое маунтов370 мм.
М6 гайки/увеличенные шайбы устанавливаются снизу, без шайб под верхними головками.
Скобы и прочие метизы не входят в лазерный раскрой.

Оба DXF независимо сверены с нативными деталями FreeCAD.
Старый раскрой не изменялся. Эта папка содержит только последнюю геометрию.
Предыдущие оценки для полосы без среднего М6-зажима не описывают V2.
Сравнительный порядок разрушения XTR/багажника/крепежа не установлен.
'''
(Path(DXF)/'cutting_notes_v2.txt').write_text(notes)
manifest={'version':'V2','units':'mm','scale':1,'material':'AISI430','thickness_mm':4,
          'quantity_total':2,'profiles':checks,'middle_lower_unchanged':True,
          'small_centre_hole_removed':True,'middle_M6_slots_mm':[6.6,10.6],
          'original_cutting_files_unchanged':True,'assembly_file':'CanisterMount.FCStd'}
(Path(DXF)/'manifest_v2.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
print('V2 DXFs:',json.dumps(checks,ensure_ascii=False))
print('All old DXFs unchanged; lower DXF copied byte-for-byte')
