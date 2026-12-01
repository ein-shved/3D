"""Pure longitudinal braking screen, not crash failure / detachment prediction.
Run with Python 3 or embedded FreeCAD Python. Does not alter geometry.
"""
import json, math, html, hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parent
P=json.loads((ROOT/'parameters.json').read_text())
I=json.loads((ROOT/'bolt_strength_inputs.json').read_text())
mass=I['mass_kg'];g=9.81;weight=mass*g
L=(P['canister_mount_outer_span']+P['canister_mount_inner_span'])/2
cgx=L*I['cg_x_fraction_between_mounts']
span=P['tube_pitch'];pitch=P['mount_outer_span']-P['mount_bolt_diameter']
x1=L-span-pitch/2;x2=x1+pitch
Z=P['plate_width']*P['plate_thickness']**2/6
Znet=(P['plate_width']-P['mount_hole'])*P['plate_thickness']**2/6
# Moment per unit total vertical force, two equal M10 point forces.
rl=(span-(x1+x2)/2)/span
moment_factor=max(rl*x1,(1-rl)*(span-x2))
stress_factor=moment_factor/Znet
rows=[];thresholds=[]
for h in I['cg_heights_above_rails_mm']:
    # Evaluate both vehicle directions; no unverified choice of which end is front.
    for rear in ('A','B'):
        gravity_rear_fraction=(L-cgx)/L if rear=='A' else cgx/L
        for decel in (.8,1,2,4,8,15,20):
            H=weight*decel;transfer=H*h/L
            signed_rear=transfer-weight*gravity_rear_fraction
            signed_front=-weight-signed_rear
            assert abs(signed_rear+signed_front+weight)<1e-8
            q=max(0,signed_rear)
            # Pure axial comparison only; not a post-slip bolt bending check.
            tube_share=1 if rear=='A' else rl
            bolt_total=I['initial_total_bolt_preload_per_tube_N']/4+2*q*tube_share/4
            rows.append({'h_mm':h,'rear_mount':rear,'deceleration_g':decel,
                'horizontal_force_N':H,'mount_reaction_transfer_N':transfer,
                'rear_uplift_N':q,'front_signed_vertical_N':signed_front,
                'B_pin_beam_gross_stress_MPa':q*moment_factor/Z if rear=='B' else None,
                'B_pin_beam_simple_net_stress_MPa':q*stress_factor if rear=='B' else None,
                'ideal_axial_force_per_M6_N':bolt_total,
                'note':'No assumed simultaneous upward jolt. Horizontal bearing, bolt bending after slip, XTR and rack failure not checked.'})
        for fy in I['steel_yield_sensitivity_MPa']:
            qyield=fy/stress_factor
            thresholds.append({'h_mm':h,'rear_mount':rear,'plate_Rp02_MPa':fy,
                'rear_uplift_starts_g':gravity_rear_fraction*L/h,
                'B_pin_beam_first_net_yield_g':(gravity_rear_fraction+qyield/weight)*L/h if rear=='B' else None,
                'meaning':'Conditional first-yield proxy only, no safety factor, preload stress or notch peak; not separation, not a permitted acceleration.'})

pulses=[]
for dv in (5,10,20,60):
    for duration in (.05,.1,.2):
        mean=(dv/3.6)/(g*duration)
        pulses.append({'delta_v_kmh':dv,'duration_s':duration,'mean_deceleration_g':mean,
                       'triangular_pulse_peak_g':2*mean})

friction=[]
for mu in (.1,.2,.3):
    for retention in (.5,1):
        pre=I['initial_total_bolt_preload_per_tube_N']*retention
        for active in (1,3):
            friction.append({'assumed_mu':mu,'retained_preload_fraction':retention,
                'tube_stations_sharing_horizontal_load':active,
                'initial_friction_capacity_N':2*pre*mu*active,
                'initial_slip_g':2*pre*mu*active/weight,
                'meaning':'Two contact faces per tube; simplified before uplift, with assumed load sharing. Initial slip only, not failure; actual contact forces and moment can change this.'})

report={'status':'NO WHOLE-ASSEMBLY DETACHMENT THRESHOLD ESTABLISHED',
 'material':P['plate_material'],'mass_kg':mass,'geometry':{
    'mount_spacing_mm':L,'plate_B_span_mm':span,'B_force_to_net_stress_MPa_per_N':stress_factor,
    'nominal_lateral_rail_stop_travel_mm':(P['rail_gap']-P['plate_width'])/2,
    'nominal_longitudinal_M6_to_metal_tube_gap_mm':(P['clamp_pitch']-P['clamp_diameter']-P['tube_diameter'])/2},
 'pure_longitudinal_braking':rows,'conditional_first_yield_proxies':thresholds,
 'illustrative_pulses_not_crash_predictions':pulses,'initial_friction_slip_sensitivity':friction,
 'unknowns_blocking_detachment_prediction':[
    'Actual retained clamp preload and wet/dry contact friction; no safe tightening force assigned.',
    'M6 shear and bending after longitudinal slip and tube contact; actual hardware strength and head geometry.',
    'XTR plastic body, spindle/extension and canister pull-through strength; not available as rated data.',
    'Aluminium tube wall, local bearing, welds and rack/roof attachments.',
    'Plate/bolt nonlinear deformation, load redistribution, fatigue and actual crash pulse.',
    'AISI430 supply standard and mill certificate; low-temperature impact behaviour not characterised.'],
 'sources':{
    '430_properties':I['sources']['AISI430_material_properties'],
    'crash_pulse': 'https://www.nhtsa.gov/sites/nhtsa.gov/files/real-world_perceptions_of_emerging_edr_technologies.pdf',
    'emergency_braking_example': 'https://www.nhtsa.gov/es/nhtsa-interpretation-file-search?book=&page=50&search_api_fulltext='},
 'verification':'Signed vertical equilibrium checked for every case; delta-v integrated analytically for constant/triangular pulses.',
 'input_sha256':{name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
                 for name in ('parameters.json','bolt_strength_inputs.json')}}
(ROOT/'braking_results.json').write_text(json.dumps(report,indent=2,ensure_ascii=False))

chosen=[r for r in rows if r['h_mm']==180 and r['rear_mount']=='B']
tab=''.join('<tr><td>%g</td><td>%.0f</td><td>%.0f</td><td>%.0f</td></tr>'%
    (r['deceleration_g'],r['horizontal_force_N'],r['rear_uplift_N'],r['B_pin_beam_simple_net_stress_MPa']) for r in chosen)
th=''.join('<tr><td>%g</td><td>%.2f</td><td>%.2f</td><td>%.2f</td></tr>'%
    (h,*[next(t['B_pin_beam_first_net_yield_g'] for t in thresholds if t['rear_mount']=='B' and t['h_mm']==h and t['plate_Rp02_MPa']==fy) for fy in (205,260,280)])
    for h in I['cg_heights_above_rails_mm'])
pt=''.join('<tr><td>%g</td><td>%.1f</td><td>%.1f</td></tr>'%
    (p['delta_v_kmh'],p['mean_deceleration_g'],p['triangular_pulse_peak_g']) for p in pulses if p['duration_s']==.1)
document='''<!doctype html><meta charset="utf-8"><title>TLC70 — торможение и ДТП</title>
<style>body{font:17px/1.6 system-ui;max-width:1000px;margin:40px auto;padding:0 24px;color:#183047}table{border-collapse:collapse;width:100%%}td,th{border:1px solid #bbc9d0;padding:8px}th{background:#e8eff3}h1{font-size:30px}</style>
<h1>Что можно сказать о торможении и срыве канистр</h1>
<p><b>Точный порог отделения сборки и скорость ДТП не установлены.</b> Расчёт растяжения M6 не проверяет все пути разрушения. Пластическая деформация пластины, начальное скольжение и полный отрыв — разные события.</p>
<p>Известно: масса до 40 кг, пластины AISI430 4 мм, 4 M6 на каждую из трёх труб. Текущий крепёж в CAD — габарит ISO7380; STARFIX SMZ1-77280-10 пока кандидат без подтверждённых класса прочности и размеров головки.</p>
<p>Свойства 430 при 20 °C по Outokumpu: минимальный Rp0,2 по ASTM A240 — 205 МПа, по EN10088-2 — 260 МПа горячий или 280 МПа холодный прокат. Это альтернативные нормы поставки, а не случайный диапазон одного листа. Сертификата конкретной стали нет.</p>
<h2>Чистое фронтальное замедление</h2>
<p>Горизонтальная сила H=ma. Продольное опрокидывание переносит реакцию ΔR=Hh/L; L=370 мм, центр масс для оценки посередине маунтов. Чистая удерживающая сила заднего маунта Q=max(0,ΔR−mg/2). Одновременно вертикальный удар вверх не добавляется.</p>
<p>При h=180 мм отрыв начинается около 1,03g. Таблица для направления движения, в котором длинная пластина B находится сзади. Если сзади A, эти напряжения на B не переносятся — нужно проверять короткий узел и нижнюю планку.</p>
<table><tr><th>Замедление, g</th><th>H для 40 кг, Н</th><th>Отрыв заднего маунта, Н</th><th>B: простая балка / сечение без ширины паза, МПа</th></tr>%s</table>
<p><b>Только ориентир начала остаточного изгиба B</b> в этой балочной аналогии, без коэффициента запаса, концентрации у пазов, преднапряжения и без подтверждения опорной жёсткости:</p>
<table><tr><th>h, мм</th><th>430 по ASTM, 205 МПа: g</th><th>EN горячий, 260 МПа: g</th><th>EN холодный, 280 МПа: g</th></tr>%s</table>
<p>Порог изгиба не является порогом «канистры улетят» и не гарантирует, что иной элемент выдержит до него. Реакции опор, геометрия XTR и жёсткость стяжек меняют распределение нагрузок. При 1g фронтального замедления и h=180 мм эта схема не даёт заметного отрыва маунта; это не подтверждает весь горизонтальный силовой путь.</p>
<h2>Почему по скорости ДТП порог назвать нельзя</h2>
<p>Среднее замедление равно Δv/(gT). Для примера при длительности импульса 0,10 с:</p>
<table><tr><th>Изменение скорости Δv, км/ч</th><th>Среднее, g</th><th>Пик треугольного импульса, g</th></tr>%s</table>
<p>Δv — изменение скорости именно этой машины, а не скорость сближения. Длительность и форма импульса здесь иллюстративные. Даже небольшая Δv при коротком импульсе может дать несколько g; это не оценка повреждений машины или травм людей.</p>
<h2>Возможная последовательность событий</h2>
<p>Недостаточный или потерянный прижим может сначала дать смещение. По X болты охватывают трубу: номинальный зазор до металлической трубы 7,5 мм, при допуске шага минимум 2,5 мм. После выбора зазора болты и труба получают контактную нагрузку, включая изгиб винтов. По Y верхние пластины встретят рейки примерно через __RAIL_STOP__ мм. Прочность контактов не рассчитана.</p>
<p>Далее возможны остаточный изгиб пластины, изгиб винта, местное смятие трубы или повреждение XTR. Для полного отделения должны утратиться удерживающие связи либо разрушиться канистра/маунт/багажник. Их предельные свойства неизвестны, поэтому вычислять скорость полного срыва по прочности одного M6 нельзя.</p>
<p>Нет основания гарантировать «при любой обычной езде удержится, сорвёт только в тяжёлом ДТП», пока не проверены силовой путь после смещения и покупной XTR. Для количественного порога всей сборки нужны документированные свойства либо стендовые испытания собранного узла; для ударного режима — испытание с заданным импульсом.</p>
<p>Исходные значения и все направления/высоты сохранены в <code>braking_results.json</code>. Основная геометрия и DXF не изменены этим расчётом.</p>
<p><a href="https://www.outokumpu.com/en/products/product-ranges/-/media/files/products/moda/outokumpu-moda-range-datasheet.pdf">Outokumpu: свойства 430</a> · <a href="https://www.nhtsa.gov/sites/nhtsa.gov/files/real-world_perceptions_of_emerging_edr_technologies.pdf">NHTSA: изменение скорости и импульс столкновения</a></p>'''%(tab,th,pt)
document=document.replace('__RAIL_STOP__',f"{report['geometry']['nominal_lateral_rail_stop_travel_mm']:g}")
(ROOT/'braking_report.html').write_text(document,encoding='utf-8')
print('Pure braking, h180, rear B:')
for r in chosen:print(r['deceleration_g'],'g:',round(r['horizontal_force_N']),'N horizontal,',round(r['rear_uplift_N']),'N uplift,',round(r['B_pin_beam_simple_net_stress_MPa']),'MPa B beam')
print('Conditional B first net yield, not detachment:')
for t in thresholds:
    if t['rear_mount']=='B':print(t['h_mm'],t['plate_Rp02_MPa'],round(t['B_pin_beam_first_net_yield_g'],2),'g')
