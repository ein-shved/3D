"""Repeatable static strength SCREEN of M6 and surrounding joints, stdlib only.

No FEM, calibrated contact law, verified preload, fatigue analysis or load rating.
Run with Python 3 or FreeCAD's embedded Python. Does not edit the CAD model.
"""
from pathlib import Path
import json, math, html, hashlib

ROOT = Path(__file__).resolve().parent
P = json.loads((ROOT/'parameters.json').read_text())
I = json.loads((ROOT/'bolt_strength_inputs.json').read_text())
mg = I['mass_kg']*9.81
spacing = (P['canister_mount_outer_span']+P['canister_mount_inner_span'])/2
cgx = spacing*I['cg_x_fraction_between_mounts']
# XTR bears on the rails. For roll, a downward rail reaction at y=-a
# and an upward restraint through M10 at y=0 form a couple. Use the inner
# rail edge for a; do not assume the reference circular rim carries farther out.
roll_arm = P['rail_gap']/2
rail_stop_travel = (P['rail_gap']-P['plate_width'])/2
assert roll_arm > 0
station_shares = []
pitch = P['mount_outer_span']-P['mount_bolt_diameter']
for error in (-P['tube_pitch_tolerance'], P['tube_pitch_tolerance']):
    span = P['tube_pitch']+error
    for offset in (-P['mount_slot_allowance'], P['mount_slot_allowance']):
        centre = spacing+error/2+offset
        for mount_fraction in (0.3, 0.5, 0.7):
            effective_x = centre+(1-2*mount_fraction)*pitch/2
            left = (2*P['tube_pitch']+error-effective_x)/span
            right = 1-left
            assert 0 < left < 1 and abs(left+right-1) < 1e-12
            station_shares.append((left,right))

As = I['bolt_stress_area_mm2']
capacities = {}
for material in ('stainless_50','stainless_70','steel_bolt_10_9'):
    data = I[material]
    capacities[material] = {
        'thread_Rp02_force_N': As*data['Rp02_min_MPa'],
        'head_minimum_ultimate_force_N': As*data['Rm_min_MPa']*I['head_ultimate_load_factor'],
        'screen_total_axial_limit_N': min(As*data['Rp02_min_MPa']/I['thread_yield_margin_target'],
            As*data['Rm_min_MPa']*I['head_ultimate_load_factor']/I['head_ultimate_margin_target'])}

def mount_forces(vertical, hx, hy, height, share_a):
    # Signed vertical demands BEFORE local roll reaction, positive uplift.
    rb = (vertical*cgx-hx*height)/spacing
    ra = vertical-rb
    ma,mb = hy*height*share_a,hy*height*(1-share_a)
    ca,cb = abs(ma)/roll_arm,abs(mb)/roll_arm
    assert abs(ra+rb-vertical) < 1e-8
    assert abs(rb*spacing+hx*height-vertical*cgx) < 1e-6
    assert abs(ma+mb-hy*height) < 1e-6
    # Compression into rails need not go through the hold-down plates.
    qa,qb = max(0,ra+ca),max(0,rb+cb)
    assert qa+1e-7 >= ra+ca and qb+1e-7 >= rb+cb
    return qa,qb

rows=[]
for scenario in I['scenarios']:
    for height in I['cg_heights_above_rails_mm']:
        for share_a in I['horizontal_load_fractions_at_A']:
            worst={'tube_uplift_N':-1}
            slip={str(retention):0.0 for retention in I['preload_retention_fractions']}
            V=mg*scenario['net_uplift_g']; H=mg*scenario['horizontal_resultant_g']
            for angle in range(360):
                hx,hy=H*math.cos(math.radians(angle)),H*math.sin(math.radians(angle))
                qa,qb=mount_forces(V,hx,hy,height,share_a)
                for left,right in station_shares:
                    loads=[qa,qb*left,qb*right]
                    for index,q in enumerate(loads):
                        if q>worst['tube_uplift_N']:
                            worst={'tube_uplift_N':q,'tube':index,'horizontal_angle_deg':angle,
                                'A_mount_uplift_N':qa,'B_mount_uplift_N':qb,
                                'B_left_fraction':left}
                    # Check initial frictional motion ALONG tubes (Y). The upper
                    # plate meets the rail after rail_stop_travel; this
                    # calculation does NOT assess that stop's bearing strength.
                    # Two contacts per tube. Conservative scalar loss of top
                    # contact compression; ignore the increase of bottom force.
                    lateral=[abs(hy)*share_a,abs(hy)*(1-share_a)*left,
                             abs(hy)*(1-share_a)*right]
                    for retention in I['preload_retention_fractions']:
                        preload=I['initial_total_bolt_preload_per_tube_N']*retention
                        normal=[preload+max(0,preload-q) for q in loads]
                        mu=max(I['friction_load_factor']*shear/n for shear,n in zip(lateral,normal))
                        slip[str(retention)]=max(slip[str(retention)],mu)
            for count in I['bolt_counts_per_tube']:
                preload=I['initial_total_bolt_preload_per_tube_N']/count
                for factor in I['extra_bolt_load_factors']:
                    # All added external demand credited to bolts: no beneficial
                    # joint stiffness ratio. Factor 2 is a sensitivity allowance
                    # for unequal sharing / prying, NOT a proven upper bound.
                    added=factor*worst['tube_uplift_N']/count
                    total=preload+added
                    checks={}
                    for material,cap in capacities.items():
                        checks[material]={
                            'thread_yield_margin':cap['thread_Rp02_force_N']/total,
                            'head_ultimate_margin':cap['head_minimum_ultimate_force_N']/total,
                            'passes_selected_static_axial_screen':total<=cap['screen_total_axial_limit_N']}
                    rows.append({'scenario':scenario['name'],'cg_height_mm':height,
                        'horizontal_fraction_at_A':share_a,'bolts_per_tube':count,
                        'extra_bolt_load_factor':factor,'preload_per_bolt_N':preload,
                        'added_external_per_bolt_N':added,'total_axial_per_bolt_N':total,
                        'worst':worst,'checks':checks,'required_mu_along_tube':slip})

# A coarse beam analogy warns against interpreting bolt tensile strength as a
# permissible tightening force. Full plate width assumes favourable spreading;
# diagonal loading, local washer bending, slots and tube ovalization are omitted.
Z=P['plate_width']*P['plate_thickness']**2/6
lower=[]
for halfwidth in I['tube_contact_halfwidth_sensitivity_mm']:
    arm=P['clamp_pitch']/2-halfwidth
    lower.append({'contact_halfwidth_mm':halfwidth,'effective_arm_mm':arm,
        'gross_section_modulus_mm3':Z,
        'preload_only_stress_MPa':I['initial_total_bolt_preload_per_tube_N']/2*arm/Z,
        'first_yield_total_bolt_force_per_tube_N':{
            str(fy):2*fy*Z/arm for fy in I['steel_yield_sensitivity_MPa']}})

# Compare plain vertical uplift against the existing long-plate beam model.
# No horizontal roll effect credited here: that can increase hold-down demand.
beam=[]
for n in (1,3,5):
    F=mg*n/2;L=P['tube_pitch'];x1=spacing-P['tube_pitch']-pitch/2;x2=x1+pitch
    rl=F*(L-(x1+x2)/2)/L
    M=max(rl*x1,(F-rl)*(L-x2))
    beam.append({'net_uplift_g':n,'B_force_N':F,'moment_Nmm':M,
        'gross_stress_MPa':M/Z,
        'simple_slot_net_width_stress_MPa':M/((P['plate_width']-P['mount_hole'])*P['plate_thickness']**2/6)})

combined_beam=[]
for height in (100.0,180.0):
    qa,F=mount_forces(mg,0,mg,height,.5)
    L=P['tube_pitch'];x1=spacing-P['tube_pitch']-pitch/2;x2=x1+pitch
    rl=F*(L-(x1+x2)/2)/L
    M=max(rl*x1,(F-rl)*(L-x2))
    combined_beam.append({'net_uplift_g':1,'lateral_g':1,'cg_height_mm':height,
        'lateral_fraction_at_B':.5,'B_hold_down_force_N':F,
        'gross_stress_MPa':M/Z,
        'simple_slot_net_width_stress_MPa':M/((P['plate_width']-P['mount_hole'])*P['plate_thickness']**2/6)})

# Independent numerical checks: symmetry, mass scaling, zero-roll axial case.
qa,qb=mount_forces(mg*3,0,0,180,.5)
assert abs(qa-mg*1.5)<1e-8 and abs(qb-mg*1.5)<1e-8
q1=mount_forces(300,100,200,180,.75)
q2=mount_forces(600,200,400,180,.75)
assert all(abs(b-2*a)<1e-7 for a,b in zip(q1,q2))
assert abs(As*700*.8-11256)<1e-7
assert Z > 0 and rail_stop_travel > 0
for r in rows:
    if r['bolts_per_tube']==4:
        twin=next(x for x in rows if x['bolts_per_tube']==2 and all(x[k]==r[k]
            for k in ('scenario','cg_height_mm','horizontal_fraction_at_A','extra_bolt_load_factor')))
        assert abs(2*r['total_axial_per_bolt_N']-twin['total_axial_per_bolt_N'])<1e-7

report={'status':I['status'],'inputs':I,'geometry':{
    'mount_spacing_mm':spacing,'roll_contact_arm_conservative_mm':roll_arm,
    'plate_width_mm':P['plate_width'],'nominal_lateral_rail_stop_travel_mm':rail_stop_travel,
    'B_tube_fraction_range':[min(a for a,b in station_shares),max(a for a,b in station_shares)]},
    'capacities':capacities,'cases':rows,'lower_plate_beam_sensitivity':lower,
    'upper_B_vertical_only_beam':beam,'upper_B_combined_roll_beam':combined_beam,
    'limitations':[
        'Accelerations and safety factors are explicit screening choices, not a road/off-road design standard.',
        'Net uplift g is AFTER gravity; 3g net uplift corresponds to about 4g downward rack acceleration.',
        'CG heights are sensitivity values, not measurements; 250 mm is not an established bound.',
        'A2 alone does not establish class 70. Actual selected product marking/certificate is required.',
        'The 80 percent factor limits ultimate head load; it is not applied to thread proof/yield properties.',
        'Factor 2 for prying/unequal sharing is an assumed sensitivity, not a validated bound.',
        'Four bolts halve ideal per-bolt load at equal TOTAL preload; no doubled clamp force is assumed.',
        f'Initial frictional slip is not gross detachment: a lateral rail stop exists at nominal {rail_stop_travel:g} mm. Stop strength is unverified. Friction and retained preload are unmeasured.',
        'No tightening torque is prescribed: bolt capacity alone does not establish a safe torque for 4 mm plates or aluminium tube.',
        'Flat-plate beam estimates are not a contact/plate FEM and cannot certify plate strength.',
        'Combined shear/bending after slip, torsion, fatigue, welds, XTR plastic and rack rating remain outside this axial screen.'],
    'verification':'Equilibrium, mass scaling, zero-horizontal limit and 2/4 bolt load scaling passed.',
    'input_sha256':{name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
                    for name in ('parameters.json','bolt_strength_inputs.json')}}
(ROOT/'bolt_strength_results.json').write_text(json.dumps(report,indent=2,ensure_ascii=False))

selected=[r for r in rows if r['extra_bolt_load_factor']==2 and r['horizontal_fraction_at_A']==1
          and (r['scenario'],r['cg_height_mm']) in [
              ('uplift_1g_and_horizontal_1g',180),
              ('uplift_3g_and_horizontal_1g',180),
              ('uplift_5g_and_horizontal_2g',250)]]
for r in selected:
    print(r['scenario'],r['bolts_per_tube'],'bolts',round(r['total_axial_per_bolt_N']),
          'N; A2-70 margins',r['checks']['stainless_70'])
print('Lower beam preload screen:',lower)
print('Upper B combined bending screen:',combined_beam)
print('Mu requirement at 3g up / 1g horizontal, height180, all lateral to A:',
      next(r for r in selected if r['scenario']=='uplift_3g_and_horizontal_1g')['required_mu_along_tube'])

def esc(s):return html.escape(str(s))
table=''.join('<tr><td>%s</td><td>%d</td><td>%.0f</td><td>%.2f</td><td>%.2f</td></tr>'%
    (esc(r['scenario']),r['bolts_per_tube'],r['total_axial_per_bolt_N'],
     r['checks']['stainless_70']['thread_yield_margin'],r['checks']['stainless_70']['head_ultimate_margin']) for r in selected)
sources=''.join('<li><a href="%s">%s</a></li>'%(esc(url),esc(name)) for name,url in I['sources'].items())
document='''<!doctype html><meta charset="utf-8"><title>TLC70 — проверка M6</title>
<style>body{font:17px/1.6 system-ui;max-width:1000px;margin:40px auto;padding:0 24px;color:#183047}table{border-collapse:collapse;width:100%%}td,th{border:1px solid #bbc9d0;padding:8px}th{background:#e8eff3}code{background:#edf1f4}h1{font-size:30px}</style>
<h1>TLC70: сравнение 2 и 4 стяжек M6 на трубу</h1>
<p>Расчётный экран от 01.12.2026. Масса 40 кг; владелец выбрал дорогу и умеренное бездорожье.
Это проверка конкретных сценариев, а не назначенная допустимая нагрузка сборки.</p>
<p><b>Вывод:</b> четыре M6 на каждом из трёх зажимов уменьшают идеальную осевую нагрузку на винт вдвое при одинаковом суммарном преднатяге. Даже в тяжёлом рассмотренном сценарии M6 класса A2-70 проходят выбранный осевой экран. Прочность пластин и удержание трением этим не подтверждены.</p>
<p>Для M6: As = 20,1 мм². У класса 70: Rp0,2 = 450 МПа, Rm = 700 МПа.
Сила при Rp0,2 резьбы 9045 Н; минимальная разрушающая сила низкой головки с коэффициентом 0,8 — 11256 Н.
Это предельные характеристики, не рабочие нагрузки. Критерии экрана: запас 1,5 по Rp0,2 и 2 по разрушению головки.</p>
<p>Таблица включает преднатяг: суммарно 2000 Н на трубу, то есть 1000 Н на винт при двух и 500 Н при четырёх.
Умножитель 2 для неравномерности и отгиба — чувствительность, не доказанная верхняя граница.
Вся горизонтальная нагрузка и её момент направлены в короткий узел A; перебраны все направления в плоскости крыши.</p>
<table><tr><th>Сценарий</th><th>M6 на трубу</th><th>Полная осевая сила на винт, Н</th><th>Запас Rp0,2</th><th>Запас головки</th></tr>%s</table>
<p>Для первых двух пар строк высота центра масс 180 мм, для последней — 250 мм над рейками.
Высоты не измерены. 3g вверх — чистая отрывная сила после учёта тяжести: это примерно 4g ускорения багажника вниз.
Сценарий 5g вверх + 2g горизонтально является тяжёлой проверкой чувствительности, не требованием умеренного бездорожья.</p>
<p><b>Схема сил.</b> Межосевое маунтов 370 мм. Вертикальная сила и момент от продольной инерции дают реакции A и B.
При боковом крене маунт опирается на рейку; её реакция и центральное крепление M10 образуют пару с плечом не менее принятого 34,425 мм.
В расчёте удерживающая сила маунта: <code>Q=max(0,R+|My_roll|/a)</code>.
Для B силы распределены по двум трубам статикой балки, учтены пролёт 280–300 мм, сдвиг XTR ±10 мм и распределение M10 30/70–70/30.
Увеличение осевой силы винта целиком принято от внешней силы, полезная жёсткость стыка не учитывается.</p>
<p><b>Прижим и скольжение.</b> До начала движения вдоль труб Y удержание обеспечивается трением.
Геометрический упор есть — верхняя пластина касается внутренней стороны рейки после номинального смещения __RAIL_STOP__ мм.
Прочность этого упора не рассчитана. Начальное скольжение не равно отделению канистр.
В JSON приведён требуемый коэффициент трения с коэффициентом 1,5 для остаточного преднатяга 100%% и 50%%.
Коэффициент силикон/алюминий, его изменение от воды и фактический остаточный преднатяг неизвестны.
Количество болтов само по себе этого не решает.</p>
<p><b>Проверка пластин.</b> __LOWER_PLATE_SUMMARY__
Эта модель допускает благоприятное распределение усилий на всю ширину, не моделирует прорези, перекос и локальный контакт.
__UPPER_B_SUMMARY__
Владелец уточнил материал: AISI 430, 4 мм. У Outokumpu минимальный Rp0,2 при 20 °C равен 205 МПа по ASTM A240, либо 260/280 МПа для горячего/холодного проката по EN10088-2.
Сертификата конкретного листа нет; пересчитана чувствительность по всем трём значениям. Эта модель не подтверждает все сочетания нагрузок для такого листа.
Условия защемления, реальная опора маунта и контакт не установлены, поэтому это сигнал к уточнению модели, а не доказанная нагрузка разрушения.
Увеличение числа болтов при том же суммарном прижиме не увеличивает сечение и жёсткость длинной полосы.</p>
<p><b>Практическое решение.</b> Симметричный вариант по четыре M6 предпочтительнее по нагрузке на винт и расположению.
Требуется подтверждённый класс A2-70 или другой рассчитанный класс, полноценное зацепление самоконтрящейся гайки и сохранение прижима.
Преднатяг 2000 Н на трубу — вход сценария, не инструкция по затяжке. Момент не назначен: должны учитываться пластины, труба и подкладка.</p>
<p>Границы проверки, все 480 комбинаций, численные результаты и исходные значения сохранены в <code>bolt_strength_results.json</code> и <code>bolt_strength_inputs.json</code>.
Проверены равновесие, линейность по массе, предел без горизонтальной нагрузки и соотношение нагрузок для 2/4 винтов.</p>
<ul>%s</ul>'''%(table,sources)
document=document.replace('__RAIL_STOP__',f'{rail_stop_travel:g}')
stresses=[r['preload_only_stress_MPa'] for r in lower]
document=document.replace('__LOWER_PLATE_SUMMARY__',
    f"Для нижней планки {P['plate_width']:g}×{P['plate_thickness']:g} мм Z={Z:.2f} мм³. "
    f"При суммарном преднатяге {I['initial_total_bolt_preload_per_tube_N']:g} Н аналогия балки даёт "
    f"{min(stresses):.0f}–{max(stresses):.0f} МПа ещё без внешней нагрузки, в зависимости от ширины контакта.")
beam_summary=' '.join(f"При {r['net_uplift_g']:g}g вертикального отрыва B: {r['gross_stress_MPa']:.0f} МПа брутто / {r['simple_slot_net_width_stress_MPa']:.0f} МПа с вычетом ширины паза." for r in beam if r['net_uplift_g'] in (3,5))
beam_summary+=' '+' '.join(f"При 1g отрыва + 1g боковой силы, распределении 50/50, h={r['cg_height_mm']:g} мм: {r['gross_stress_MPa']:.0f}/{r['simple_slot_net_width_stress_MPa']:.0f} МПа." for r in combined_beam)
document=document.replace('__UPPER_B_SUMMARY__',beam_summary)
(ROOT/'bolt_strength_report.html').write_text(document,encoding='utf-8')
print('Saved bolt_strength_results.json and bolt_strength_report.html')
