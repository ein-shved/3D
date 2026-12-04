"""Five-sheet PDF/PNG pack for latest unified plate + middle four-M6 clamp.

New V2 files/pages only. Existing revision03 drawings and cutting files retained.
Run in FreeCAD GUI after export_dxf_v2.py.
"""
from pathlib import Path
import ast,math,html,json
import FreeCAD as App
import FreeCADGui as Gui
from PySide6 import QtCore,QtGui,QtSvg,QtPrintSupport

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'exports/dxf_v2';SHEETS=OUT/'sheets';SHEETS.mkdir(exist_ok=True)
d=App.getDocument('CanisterMount');s=d.UnifiedParams
assert d.getObject('UnifiedMiddleClamp')
def v(k):return float(s.get(k))
src=(ROOT/'export_drawings.py').read_text()
helpers={'f','text','line','rect','rounded_rect','circle','slot','arrow','dimx','dimy','wrap'}
for n in ast.parse(src).body:
 if isinstance(n,ast.FunctionDef) and n.name in helpers:exec(compile(ast.get_source_segment(src,n),str(ROOT/'export_drawings.py'),'exec'),globals())
def shell(title,num,scale):
 return [rect(7,7,283,196),rect(7,7,283,17,'#eaf0f3'),text(12,14,'TLC70 / CANISTER MOUNT / V2',3.6),
         text(12,20,title,3.8),text(285,15,str(num)+' / 5 • '+scale,3,'end'),
         text(285,21,'КОМПЛЕКТ V2',3,'end'),line(7,185,290,185),
         text(12,192,'Единицы: мм. Размеры имеют приоритет над масштабом. X вдоль реек; Y вдоль труб.',2.6),
         text(12,198,'V2 • 05.12.2026 • Единая полоса + средний зажим 4 М6. Предыдущие варианты сохранены.',2.6)]
old=[o.Name for o in d.Objects if o.Name.startswith(('V2_Page_','V2_Template_','V2_View_'))]
for name in old:
 if d.getObject(name):d.removeObject(name)
group=d.getObject('V2Drawings') or d.addObject('App::DocumentObjectGroup','V2Drawings')
group.Label='Чертежи V2 • последняя версия • 5 листов'
documents=[]
def save(name,parts,template_parts=None,views=()):
 svg=wrap(parts);path=SHEETS/(name+'.svg');path.write_text(svg)
 printer=QtPrintSupport.QPrinter(QtPrintSupport.QPrinter.HighResolution)
 printer.setOutputFormat(QtPrintSupport.QPrinter.PdfFormat);printer.setOutputFileName(str(SHEETS/(name+'.pdf')))
 printer.setPageSize(QtGui.QPageSize(QtGui.QPageSize.A4));printer.setPageOrientation(QtGui.QPageLayout.Landscape);printer.setFullPage(True)
 renderer=QtSvg.QSvgRenderer(QtCore.QByteArray(svg.encode()));assert renderer.isValid()
 painter=QtGui.QPainter(printer);assert painter.isActive();renderer.render(painter,QtCore.QRectF(printer.pageRect(QtPrintSupport.QPrinter.DevicePixel)));painter.end()
 img=QtGui.QImage(1980,1400,QtGui.QImage.Format_ARGB32);img.fill(QtGui.QColor('white'))
 painter=QtGui.QPainter(img);renderer.render(painter);painter.end();assert img.save(str(SHEETS/(name+'.png')))
 page=d.addObject('TechDraw::DrawPage','V2_Page_'+name);page.Label='V2 • '+name
 template=d.addObject('TechDraw::DrawSVGTemplate','V2_Template_'+name)
 tpath=SHEETS/(name+'_template.svg');tpath.write_text(wrap(parts if template_parts is None else template_parts))
 template.Template=str(tpath);page.Template=template;group.addObject(page);page.Visibility=False
 for obj,x,y,scale in views:
  view=d.addObject('TechDraw::DrawViewPart','V2_View_'+name+'_'+obj.Name);view.Source=[obj]
  view.Direction=App.Vector(0,0,1);view.XDirection=App.Vector(1,0,0);view.ScaleType='Custom';view.Scale=scale;view.Caption=''
  page.addView(view);view.X=x;view.Y=210-y;view.LockPosition=True
 documents.append(path)

L,W,sc=v('plate_length'),v('plate_width'),.35
left,top=25,57;cx=left+L*sc/2;cy=top+W*sc/2
holes=[]
for sx in (-1,1):
 for sy in (-1,1):
  holes += [(sx*22,sy*25,9,0,'М8'),(580+sx*22,sy*25,9,10,'М8'),(290+sx*28,sy*20,6.6,2,'М6')]
for sx in (-1,1):holes += [(sx*v('mount_pitch')/2,0,11,0,'М10'),(370+sx*v('mount_pitch')/2,0,11,10,'М10')]
X=lambda world:left+(world+v('left_extent'))*sc
Y=lambda world:cy-world*sc
base=shell('Единая верхняя полоса • AISI430, 4 мм • 1 шт.',1,'0.35:1')
geom=[rounded_rect(left,top,L*sc,W*sc,5*sc,'#dae3eb'),line(left-2,cy,left+L*sc+2,cy,w=.12,dash='5 1')]
for x,y,diam,a,label in holes:geom.append(slot(X(x),Y(y),diam,diam+2*a,sc) if a else circle(X(x),Y(y),diam*sc/2))
ann=[dimx(left,left+L*sc,36,top,f(L)),dimy(top,top+W*sc,281,left+L*sc,f(W)),dimx(X(0),X(370),47,cy,'370 / XTR')]
for a,b in [(-v('left_extent'),0),(0,290),(290,580),(580,v('right_extent'))]:ann.append(dimx(X(a),X(b),95,top+W*sc,f(b-a)))
ann += [text(12,106,'Толщина 4; наружные углы R5. Зенковка не нужна. Удалить грат, притупить кромки 0.3–0.5.',2.8),
        text(12,113,'Все пазы вдоль X. Центрального отверстия под заклёпку нет. Профиль / отверстия: предложено ±0.2.',2.8),
        text(12,122,'ЦЕНТРЫ ОТВЕРСТИЙ ОТ ЛЕВОГО НИЖНЕГО УГЛА: X; Y / тип',2.8)]
for i,(x,y,diam,a,label) in enumerate(sorted(holes)):
 col=i//8;row=i%8
 label+=' '+('паз '+f(diam)+'×'+f(diam+2*a) if a else 'Ø'+f(diam))
 ann.append(text(12+142*col,131+6.2*row,f(x+v('left_extent'))+'; '+f(y+W/2)+' / '+label,2.7))
save('01_UnifiedPlate_v2',base+geom+ann,base+ann,[(d.UnifiedPlate,cx,cy,sc)])

base=shell('Средняя ответная пластина • прежняя деталь • 1 шт.',2,'1:1')
cx,cy,L,W=78,80,86,64
geom=[rounded_rect(cx-L/2,cy-W/2,L,W,5,'#dae3eb')]
for sx in (-1,1):
 for sy in (-1,1):geom.append(slot(cx+sx*28,cy-sy*20,6.6,10.6,1))
ann=[dimx(cx-L/2,cx+L/2,36,cy-W/2,'86'),dimy(cy-W/2,cy+W/2,138,cx+L/2,'64'),
     dimx(cx-28,cx+28,125,cy+20,'56'),text(150,47,'AISI430, толщина 4 мм; наружные углы R5.',2.8),
     text(150,57,'4 паза 6.6×10.6, вдоль X; сетка 56×40.',2.8),text(150,67,'Геометрия ответной пластины не изменена.',2.8),
     text(150,77,'Между болтами М6 по X — 50 мм; труба Ø35.',2.8),text(150,91,'Центры от левого нижнего угла (X; Y):',2.8)]
for i,(x,y) in enumerate([(15,12),(15,52),(71,12),(71,52)]):ann.append(text(150,101+7*i,f(x)+'; '+f(y),3))
ann += [text(12,146,'Зенковка не нужна. После резки удалить грат и притупить острые кромки 0.3–0.5 мм.',3),
        text(12,156,'Профиль / отверстия: предложено ±0.2 мм; согласовать с исполнителем.',2.8),
        text(12,167,'DXF идентичен прежнему 03_Lower.dxf. В последней сборке требуется одна такая пластина.',2.8)]
save('02_MiddleLower_v2',base+geom+ann,base+ann,[(d.Lower,cx,cy,1)])

base=shell('Листовая изоляция между трубой и пластинами • 4 шт.',3,'1:1')
cx,cy=75,80
geom=[rect(cx-12,cy-30,24,60,'#dce8df')]
ann=[dimx(cx-12,cx+12,42,cy-30,'24'),dimy(cy-30,cy+30,106,cx+12,'60'),
     text(131,48,'Плотный листовой силикон, без клея.',3),text(131,59,'Размер 24×60×1 мм до сжатия.',3),
     text(131,70,'На крайних трубах — только сверху: 2 шт.',2.8),text(131,81,'На средней трубе — сверху и снизу: 2 шт.',2.8),
     text(12,133,'Прокладки показаны плоскими, без сжатия. Они отделяют стальные пластины от алюминия.',2.8),
     text(12,145,'Контакт дуг стремянок с трубой и возможную тонкую обкладку согласовать по реальной скобе.',2.8),
     text(12,157,'Просвет скобы Ø36 вокруг трубы Ø35 оставляет лишь 0.5 мм на сторону для обкладки.',2.8),
     text(12,169,'Момент затяжки не назначен. Не затягивать стяжки до деформации алюминиевой трубы.',2.8)]
save('03_Isolation_v2',base+geom+ann,base+ann,[(d.Liner,cx,cy,1)])

base=shell('Покупные шайбы-проставки М10 • 8 шт. / 4 стопки',4,'2:1')
geom=[circle(80,75,20),circle(80,75,11),rect(150,70,40,8),line(150,74,190,74,w=.2)]
ann=[text(48,112,'Ø20 / Ø11, сквозное',3),dimy(70,78,220,190,'4'),
     text(12,133,'Покупные плоские шайбы M10 DIN125, нержавеющая сталь A2, толщина 2 мм.',3),
     text(12,144,'На каждый болт М10 — две шайбы-проставки; четыре болта, всего восемь шайб.',3),
     text(12,155,'Стопка заполняет зазор между верхом полосы и нижней плоскостью маунта: номинально 4 мм.',2.8),
     text(12,167,'Маунт должен опираться на рейки. Стопка не должна поднимать его или стягивать полосу вниз.',2.8)]
save('04_Spacers_v2',base+geom+ann,base+ann,[(d.Spacer,80,75,2)])

base=shell('Сборка V2 • единая полоса / 4 стремянки + средний зажим',5,'0.27:1')
sc=.27;X=lambda x:18+(x+200)*sc;Y=lambda y:68-y*sc
geom=[]
for side in (-1,1):
 y=34.425 if side>0 else -80.875
 geom.append(rect(X(-120),Y(y+46.45),820*sc,46.45*sc,'#d9dfe2'))
for x in (0,290,580):geom.append(rect(X(x-17.5),Y(130.875),35*sc,261.75*sc,'none'))
geom.append(rounded_rect(X(-v('left_extent')),Y(v('plate_width')/2),v('plate_length')*sc,v('plate_width')*sc,5*sc,'#eac58b'))
for x in (0,370):
 geom.append(circle(X(x),Y(0),57.97*sc,'none'))
 for sx in (-1,1):geom.append(circle(X(x+sx*v('mount_pitch')/2),Y(0),5.5*sc))
for x in (0,580):
 for sx in (-1,1):
  for sy in (-1,1):geom.append(circle(X(x+sx*22),Y(sy*25),4*sc,'#cf713d'))
for sx in (-1,1):
 for sy in (-1,1):geom.append(circle(X(290+sx*28),Y(sy*20),5.25*sc,'#cf713d'))
ann=[dimx(X(0),X(290),29,Y(0),'290'),dimx(X(290),X(580),29,Y(0),'290'),
     text(X(0),113,'2 стремянки M8',2.8,'middle'),text(X(290),113,'4 M6 + нижняя пластина',2.8,'middle'),text(X(580),113,'2 стремянки M8',2.8,'middle'),
     text(12,126,'Метизы: 4 стремянки КЕРН M8×36; 4 винта M6×60 ISO7380; 4 гайки и 4 увеличенные шайбы М6.',2.8),
     text(12,135,'М6: низкие головки сверху без шайб; снизу — прокладка / ответная пластина / шайбы / гайки.',2.8),
     text(12,144,'Проставки XTR: по 2 шайбы М10×2 мм на болт. Шайбы Ø25 и гайки под полосой — комплект XTR.',2.8),
     text(12,153,'Над головкой М6 в CAD: 0.7 мм до корпуса/маунта. Трубы Ø35, рейки 9 мм, межосевое XTR 370 мм.',2.8),
     text(12,162,'Концы стремянок в модели укорочены на 8 мм. Зазор под ручкой канистры подтверждён владельцем.',2.8),
     text(12,171,'Среднего отверстия под заклёпку нет. Нижняя пластина прежняя. Все продольные пазы направлены по X.',2.8),
     text(12,180,'Предыдущий расчёт без среднего зажима не описывает V2. Порядок разрушения XTR/багажника не установлен.',2.6)]
save('05_Assembly_v2',base+geom+ann)

printer=QtPrintSupport.QPrinter(QtPrintSupport.QPrinter.HighResolution)
printer.setOutputFormat(QtPrintSupport.QPrinter.PdfFormat);printer.setOutputFileName(str(OUT/'CanisterMount_v2.pdf'))
printer.setPageSize(QtGui.QPageSize(QtGui.QPageSize.A4));printer.setPageOrientation(QtGui.QPageLayout.Landscape);printer.setFullPage(True)
painter=QtGui.QPainter(printer);assert painter.isActive()
for i,path in enumerate(documents):
 if i:printer.newPage()
 renderer=QtSvg.QSvgRenderer(str(path));renderer.render(painter,QtCore.QRectF(printer.pageRect(QtPrintSupport.QPrinter.DevicePixel)))
painter.end()
d.recompute();d.save()
print('V2 document pack:5 native pages, combined PDF,5 individual PDFs and5 drawing PNGs in',OUT)
