"""Directional STATIC screens for the one-plate/four-U-bolt arrangement.

No CAD mutations. First yield is not rupture or whole assembly detachment.
Run with Python3 or FreeCAD's embedded Python; standard library only.
"""
from pathlib import Path
import math,json,html,hashlib
ROOT=Path(__file__).resolve().parent
G=json.loads((ROOT/'references/unified_plate_fit.json').read_text())
assert not G.get('middle_M6_clamp'), 'Archived two-station analysis: current V2 has a real middle M6 clamp and new slots; this script must be revised before recalculating it.'
L=580.;p=56.71;w=66.85;t=4.;g=9.81
steel={'name':'Assumed weak St3 family, not verified KERN material','Re_MPa':235.,'Rm_MPa':360.}
plate={'name':'AISI430, owner4mm; ASTM minimum-property screen','Re_MPa':205.,'Rm_MPa':450.}
As=36.6;droot=8-1.226869*1.25;Zroot=math.pi*droot**3/32
sources={
 'typical_Ubolt_material':'https://sp-rezerv.ru/opory-truboprovodov/kreplenie-truboprovodov/xomut-gost-24137-80.html',
 'St3_properties_GOST535_table5':'https://www.tecsna.ru/files/gost/gost535-88.pdf',
 '430_properties':'https://otke-cdn.outokumpu.com/-/media/files/products/moda/outokumpu-moda-range-datasheet.pdf',
 'curved_beam_equation':'https://courses.washington.edu/mengr354/jenkins/notes/chap4.pdf',
 'product':'https://www.vseinstrumenti.ru/product/homut-u-obraznyj-kern-komplekt-gost-24137-80-m8h36-2-gajki-2shajby-otsinkovannyj-10-komplektov-rku00080362010-21096272/'}
# Section voids: capsule centreX,centreY,radius,straight half-length.
voids=[(sx*22,sy*25,4.5,0) for sx in (-1,1) for sy in (-1,1)]
voids += [(580+sx*22,sy*25,4.5,10) for sx in (-1,1) for sy in (-1,1)]
voids += [(sx*p/2,0,5.5,0) for sx in (-1,1)]
voids += [(370+sx*p/2,0,5.5,10) for sx in (-1,1)]
voids += [(290,0,2.5,0)]
def section(x):
 intervals=[]
 for cx,cy,r,a in voids:
  dx=max(0,abs(x-cx)-a)
  if dx<r:
   b=math.sqrt(r*r-dx*dx);intervals.append((cy-b,cy+b))
 intervals.sort();merged=[]
 for lo,hi in intervals:
  if merged and lo<=merged[-1][1]:merged[-1][1]=max(hi,merged[-1][1])
  else:merged.append([lo,hi])
 b=w-sum(hi-lo for lo,hi in merged)
 Iz=t*w**3/12-sum(t*(hi**3-lo**3)/3 for lo,hi in merged)
 return b*t,b*t*t/6,Iz/(w/2),b
def green(x,a):
 if a<0:return a*(L*x/3-x*x/2+x*x*x/(6*L))
 if a>L:return green(L-x,L-a)
 b=L-a
 return b*x*(L*L-b*b-x*x)/(6*L) if x<=a else a*(L-x)*(L*L-a*a-(L-x)**2)/(6*L)
def beam(x,loads,middle=False):
 # Positive loads lift plate; reactions oppose them. Small-deflection1D beam.
 F=sum(v for a,v in loads);moment=sum(a*v for a,v in loads)
 rm=sum(v*green(290,a) for a,v in loads)/green(290,290) if middle else 0.
 rr=(moment-rm*290)/L;rl=F-rm-rr
 M=rl*max(x,0)+rm*max(x-290,0)+rr*max(x-L,0)-sum(v*max(x-a,0) for a,v in loads)
 return M,(rl,rm,rr)
def unit_loads(mount,axis):
 # Force at lower bearing plane Z26.5; strip neutral plane Z20.5, offset6.
 if axis=='z':return [(mount-p/2,.5),(mount+p/2,.5)]
 if axis=='x':return [(mount-p/2,6/p),(mount+p/2,-6/p)]
 raise ValueError(axis)
xs=sorted(set([-46.355+i*.25 for i in range(2694)]+[0.,22.,290.,370-p/2,370+p/2,558.,580.,602.]))
def principal(v,tau):
 Q=[[v[i]*v[j]+3*tau[i]*tau[j] for j in range(3)] for i in range(3)]
 q=list(v);norm=math.sqrt(sum(a*a for a in q));q=[a/norm for a in q]
 for _ in range(30):
  new=[sum(Q[i][j]*q[j] for j in range(3)) for i in range(3)]
  norm=math.sqrt(sum(a*a for a in new));q=[a/norm for a in new]
 lam=sum(q[i]*Q[i][j]*q[j] for i in range(3) for j in range(3))
 if q[2]<0:q=[-a for a in q]
 return math.sqrt(lam),q
plate_rows=[]
for mount in (0.,370.):
 for mid in (False,True):
  worst=None;axis_max={'x':0.,'y':0.,'z':0.}
  for x in xs:
   area,Zy,Zz,b=section(x)
   Mz,react=beam(x,unit_loads(mount,'z'),mid)
   Mx,_=beam(x,unit_loads(mount,'x'),mid)
   # Same planar lever for horizontal bending alongY; torsion is a conservative
   # full6mm offset through each section, rather than a solved warping restraint.
   tauY=3*6/(b*t*t)
   axis_max['z']=max(axis_max['z'],abs(Mz)/Zy)
   axis_max['y']=max(axis_max['y'],math.sqrt((Mz/Zz)**2+3*tauY*tauY))
   axis_max['x']=max(axis_max['x'],abs(Mx)/Zy+1/area)
   for sz in (-1,1):
    for sy in (-1,1):
     coef,vector=principal([1/area+sz*Mx/Zy,sy*Mz/Zz,sz*Mz/Zy],[0,tauY,0])
     if worst is None or coef>worst['equivalent_stress_per_N']:
      worst={'section_x_mm':x,'equivalent_stress_per_N':coef,'unit_force_XYZ':vector,
             'first_yield_force_N':plate['Re_MPa']/coef}
  _,reactions=beam(0,unit_loads(mount,'z'),mid)
  row={'mount_x_mm':mount,'ideal_middle_rivet_restraint':mid,
       'normal_unit_force_reactions':{'rear':reactions[0],'middle':reactions[1],'front':reactions[2]},
       'axis_first_yield_force_N':{a:plate['Re_MPa']/c for a,c in axis_max.items()},'weak_direction_first_yield':worst}
  plate_rows.append(row)
# Curved crown: a contact-width sensitivity, NOT a nonlinear contact solution.
# No horizontal force/moment from nut/plate restraint credited in this analogy.
crown=[]
for diameter in (8.,7.):
 R=22.;r=diameter/2;A=math.pi*r*r;rn=(R+math.sqrt(R*R-r*r))/2;e=R-rn
 ci=(rn/(R-r)-1)/(A*e)
 for beta_deg in (0,30,60,90):
  beta=math.radians(beta_deg);maxcoef=0.
  for k in range(901):
   theta=math.pi/2*k/900
   if beta and theta<=beta:
    M=R*(1-math.sin(theta)+(math.cos(beta-theta)-1)/math.sin(beta))
    N=(1-math.cos(beta)*math.cos(theta))/math.sin(beta)
   else:M=R*(1-math.sin(theta));N=math.sin(theta)
   maxcoef=max(maxcoef,abs(M)*ci+abs(N)/A)
  limit=steel['Re_MPa']/maxcoef
  crown.append({'bar_diameter_mm':diameter,'contact_half_angle_deg':beta_deg,
                'first_yield_leg_force_N':limit,'first_yield_total_Ubolt_N':2*limit,
                'axial_first_yield_Ubolt_including_threads_N':2*min(limit,As*steel['Re_MPa']),
                'per_leg_stress_coefficient_MPa_per_N':maxcoef,
                'extra_uplift_station_at_preload_N':{str(pre):max(0,4*(limit-pre)) for pre in (0,250,500)}})
thread={'stress_area_mm2':As,'pure_axial_first_yield_per_leg_N':As*steel['Re_MPa'],
        'ideal_axial_ultimate_per_leg_N':As*steel['Rm_MPa'],
        'ideal_axial_ultimate_per_Ubolt_N':2*As*steel['Rm_MPa'],
        'weaker_GOST294MPa_ultimate_per_leg_N':As*294.2,
        'meaning':'Section capacity only, assuming adequate nuts/engagement; not curved U-bolt or assembly rupture load.'}
shank=[]
for count in (2,4):
 for arm in (10.,18.5,25.):
  # One leading leg perU after contact with the tube. Cantilever sensitivity,
  # no friction credited. First yielding does not equal fracture.
  coeff=arm/Zroot;shear=1/As
  limit=steel['Re_MPa']/math.sqrt(coeff*coeff+3*shear*shear)
  shank.append({'leading_legs_sharing_force':count,'effective_bending_arm_mm':arm,
                'assumed_thread_root_diameter_mm':droot,'first_yield_total_Fx_N':count*limit,
                'gross_fully_plastic_moment_proxy_Nmm':steel['Re_MPa']*droot**3/6,
                'scope':'Post-slip cantilever analogy; actual pipe contact, end rotation and force sharing unknown; no rupture prediction.'})
net=min(section(x)[0] for x in xs)
tension={'minimum_net_area_mm2':net,'axial_first_yield_N':net*plate['Re_MPa'],
         'ideal_axial_net_section_ultimate_N':net*plate['Rm_MPa'],
         'meaning':'In-plane strip tension only; hole-edge tearout, local prying and plastic bending can govern first.'}
report={'status':'CONDITIONAL FIRST-YIELD SCREENS; NO WHOLE-ASSEMBLY RUPTURE THRESHOLD',
 'date':'2026-12-05','steel_assumption':steel,'plate_assumption':plate,
 'coordinates':{'X':'vehicle/rack longitudinal','Y':'across rack / along tubes','Z':'up'},
 'geometry':{'clamp_station_X_mm':[0,580],'mount_X_mm':[0,370],'Ubolts':4,
             'plate_width_mm':w,'plate_thickness_mm':t,'force_plane_Z_mm':26.5,'plate_neutral_Z_mm':20.5},
 'load_definition':'One force at either mount lower bearing plane; no additional CG moment, no gravity/preload subtraction in plate-direction table. Both mount loads superpose before yield.',
 'plate_direction_cases':plate_rows,'thread_axial_sections':thread,'crown_contact_sensitivity':crown,
 'longitudinal_shank_bending_sensitivity':shank,'strip_in_plane_tension':tension,
 'rack_support_section':{'width_mm':120,'thickness_mm':6,'weak_section_modulus_mm3':120*6**2/6,
                         'strong_section_modulus_mm3':6*120**2/6,'ratio':20,
                         'scope':'Alloy,height,bends,number of feet and attachments unknown; no capacity comparison.'},
 'limitations':[
 'St3 assumed by owner request; actual KERN steel, bend diameter and property class are unverified.',
 'Rupture after plastic deformation requires nonlinear geometry/contact, hardening/fracture and actual defects; yield numbers are not detachment loads.',
 'Unknown nut class/thread engagement may cause stripping; low-temperature toughness, fatigue and weld/rack strength omitted.',
 'Small rivet receives no strength credit by default; ideal restraint case shows sensitivity, not a confirmed4.8mm rivet capacity.',
 'Thin strip beam assumes spreading over the net width; washer contact/local prying/stress concentrations and clamp fixity need refined modelling.',
 'Straight U-bolt leg bending is a stated post-slip cantilever scenario, not a calibrated prediction of actual load sharing.',
 'Crown uniform radial contact angles are hypothetical; neither actual beta nor tightening preload is established.',
 'Point-force results are not accelerations of the canisters. Inertia at the CG also applies moments; rear/front orientation must be specified.'],
 'sources':sources,
 'verification':'Static equilibrium, symmetry, section areas, circle neutral-axis limit and material scaling checked.',
 'input_sha256':{'unified_geometry':hashlib.sha256((ROOT/'references/unified_plate_fit.json').read_bytes()).hexdigest()}}
report['normal_force_thread_section_limits_at_mounts']=[
 {'mount_x_mm':x,'largest_station_fraction':fraction,
  'ideal_thread_axial_first_yield_total_mount_force_N':4*As*steel['Re_MPa']/fraction,
  'ideal_thread_axial_ultimate_total_mount_force_N':4*As*steel['Rm_MPa']/fraction,
  'scope':'Four thread ends at most loaded station. No preload, unequal sharing, crown bending or nut stripping included.'}
 for x,fraction in [(0,1),(370,370/580)]]
report['ideal_pure_thread_shear_reference']={
 'assumed_ultimate_shear_to_tension_ratio':.6,
 'two_leading_legs_N':2*.6*steel['Rm_MPa']*As,
 'four_leading_legs_N':4*.6*steel['Rm_MPa']*As,
 'eight_legs_N':8*.6*steel['Rm_MPa']*As,
 'eight_legs_equivalent_g_for40kg':8*.6*steel['Rm_MPa']*As/(40*9.81),
 'formula_source':'https://eurocodes.jrc.ec.europa.eu/sites/default/files/2022-06/06_Eurocodes_Steel_Workshop_WALD.pdf',
 'scope':'Illustrative gross shear reference only. Long projecting legs can bend well before this value; not an assembly forward-force limit.'}
report['rivet_force_at_plate_B_first_yield_N']=plate_rows[3]['normal_unit_force_reactions']['middle']*plate_rows[3]['axis_first_yield_force_N']['z']
assert abs(section(558)[0]-195.4)<1e-5
assert 150<net<195.4  # Rear M10 and M8 cuts overlap in X, reducing net width further.
assert abs(Zroot-math.pi*droot**3/32)<1e-10
for mount in (0.,370.):
 for middle in (False,True):
  for axis in ('x','z'):
   loads=unit_loads(mount,axis);_,(a,b,c)=beam(0,loads,middle)
   assert abs(a+b+c-sum(v for x,v in loads))<1e-10
   assert abs(b*290+c*L-sum(x*f for x,f in loads))<1e-8
   assert abs(beam(627,loads,middle)[0])<1e-8
for x,a in [(100,370),(290,398.355),(20,28.355)]:
 assert abs(green(x,a)-green(a,x))<1e-8
assert plate_rows[2]['weak_direction_first_yield']['first_yield_force_N'] <= plate_rows[2]['axis_first_yield_force_N']['z']
assert crown[0]['first_yield_total_Ubolt_N']<thread['ideal_axial_ultimate_per_Ubolt_N']
(ROOT/'unified_failure_results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
for row in plate_rows:print('PLATE',json.dumps(row))
print('THREAD',thread);print('CROWN',crown[0]);print('SHANK',[x for x in shank if x['effective_bending_arm_mm']==18.5]);print('STRIP',tension)
def esc(v):return html.escape(str(v))
table=''.join('<tr><td>%s</td><td>%s</td><td>%.0f</td><td>%.0f</td><td>%.0f</td></tr>'%(esc(x['mount_x_mm']), 'идеальная опора' if x['ideal_middle_rivet_restraint'] else 'не учитывается',*[x['axis_first_yield_force_N'][a] for a in ('x','y','z')]) for x in plate_rows)
contact=''.join('<tr><td>%.0f</td><td>%.0f</td><td>%.0f</td></tr>'%(x['bar_diameter_mm'],x['contact_half_angle_deg'],x['axial_first_yield_Ubolt_including_threads_N']) for x in crown)
body='''<!doctype html><meta charset="utf-8"><title>TLC70 — единая лента и стремянки</title>
<style>body{font:17px/1.6 system-ui;max-width:1050px;margin:40px auto;padding:0 20px;color:#183047}table{border-collapse:collapse;width:100%%}td,th{border:1px solid #bbc9d0;padding:8px}th{background:#edf1f4}</style>
<h1>Единая лента и четыре стремянки: направление нагрузки</h1>
<p>Ст3 условно: текучесть235, прочность360МПа; КЕРН эту марку не подтверждает.
Лента AISI430 66.85×4мм: текучесть205МПа, растяжение450МПа по минимальным свойствам ASTM.
Трубы X=0/580, маунты X=0/370. Нагрузки приложены к нижней плоскости маунта Z26.5.
Расчёт статический, без коэффициента запаса. Начало пластической деформации не означает разрыв.</p>
<h2>Лента: начало остаточного изгиба, Н</h2>
<p>Одна сила в одном маунте. X вдоль машины, Y поперёк, Z вверх. Балочная модель
на крайних трубах. Колонка с идеальной средней опорой — чувствительность к заклёпке;
её фактическая прочность и податливость неизвестны. Вниз могут добавляться опоры
рейками/средней трубой, поэтому отрицательноеZ не симметрично отрыву.</p>
<table><tr><th>Маунт X,мм</th><th>Заклёпка</th><th>ВдольX</th><th>ПоперёкY</th><th>ВверхZ</th></tr>%s</table>
<p>Наименьшая сила начала изгиба в модели почти вертикальна вверх у маунтаB.
Нормы и компоненты худшего вектора сохранены в JSON. После изгиба меняются опоры,
появляется мембранное натяжение: нельзя подставить предел прочности вместо текучести
и назвать полученное число нагрузкой отрыва.</p>
<h2>Стремянки</h2>
<p>Площадь резьбы M8×1.25 —36.6мм². Идеальный осевой разрыв одного конца при360МПа —
13.18кН, обоих концов одной скобы —26.35кН. Это свойства сечения, без изгиба дуги,
срыва резьбы гайки и неравномерности. Сумма таких чисел не является прочностью сборки.</p>
<p>При продольной нагрузке после выбора зазора ножка получает изгиб у контакта с трубой.
В аналогии консоли с плечом18.5мм и диаметром впадин6.466мм начало текучести получается
около0.67кН при двух нагруженных ножках либо1.35кН при четырёх. Это чувствительность
к контакту и распределению, не установленная сила разрыва. Прижим и трение изменяют путь нагрузки.</p>
<p>Дуга отдельно: радиус по оси22мм. Условные варианты радиального контакта с трубой;
таблица — сила на ОДНУ скобу до начала текучести, без предварительной затяжки.</p>
<table><tr><th>Пруток,мм</th><th>Полуугол контакта,°</th><th>Начало текучести скобы,Н</th></tr>%s</table>
<p>В каждой строке проверяется и резьба на растяжение. Точечный контакт даёт наибольший изгиб. Опора по дуге разгружает изгиб;
фактический угол контакта не измерен. Диаметр7мм показан как чувствительность:
обозначение M8 само по себе не подтверждает диаметр гладкой дуги.</p>
<h2>Разрыв ленты растяжением вдоль плоскости</h2>
<p>Минимальное простое нетто-сечение %.2fмм²: начало текучести %.2fкН,
идеальное разрушение растяжением %.2fкН. Вырыв у отверстий, смятие, изгиб и
маунт могут ограничить соединение раньше; это не нагрузка отделения.</p>
<h2>Границы ответа</h2><ul>%s</ul><h2>Источники</h2><ul>%s</ul>'''
document=body%(table,contact,net,tension['axial_first_yield_N']/1000,tension['ideal_axial_net_section_ultimate_N']/1000,''.join('<li>'+esc(v)+'</li>' for v in report['limitations']),''.join('<li><a href="'+esc(v)+'">'+esc(k)+'</a></li>' for k,v in sources.items()))
(ROOT/'unified_failure_report.html').write_text(document)
