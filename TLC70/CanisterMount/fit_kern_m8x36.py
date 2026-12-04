"""Check native M8 bodies in the SAME document. No load calculation.

Temporary B poses are evaluated and restored. Original plate bodies untouched.
"""
from pathlib import Path
import json
import FreeCAD as App
import Part

ROOT=Path(__file__).resolve().parent
d=App.getDocument('CanisterMount') if 'CanisterMount' in App.listDocuments() else App.openDocument(str(ROOT/'CanisterMount.FCStd'))
s=d.getObject(d.M8Trial.ParametersSheet)
hardware=[o for o in d.KERN_Ubolts.Group if o.Name.startswith(('KERN_Ubolt_','KERN_Nut_','KERN_Washer_'))]
rigid=[d.XTRMount_A,d.M8MountB_FitPose,d.M8InstalledUpperA,d.M8InstalledUpperB,
       d.Tube0,d.Tube1,d.Tube2,d.RailMinus1,d.Rail1]
def collisions():
    out=[]
    for a in hardware:
        for b in rigid:
            if not a.Shape.BoundBox.intersect(b.Shape.BoundBox):continue
            volume=a.Shape.common(b.Shape).Volume
            if volume>1e-4:out.append({'part':a.Name,'other':b.Name,'overlap_mm3':volume})
    return out
cell=s.getCellFromAlias('bracket_offset_b');prior=s.getContents(cell);poses=[]
try:
    for offset in (0,5):
        s.set(cell,str(offset));d.recompute()
        poses.append({'B_offset_mm':offset,'mount_spacing_mm':float(s.get('canister_mount_spacing'))+offset,
                      'intersections':collisions()})
finally:
    s.set(cell,prior);d.recompute()
gaps=[{'nut':o.Name,'gap_to_rib_mm':o.Shape.distToShape(d.XTRMount_A.Shape)[0]}
      for o in hardware if o.Name.startswith('KERN_Nut_0_')]
untrimmed=[]
for sx in (-1,1):
    for sy in (-1,1):
        extra=Part.makeCylinder(4,8,App.Vector(sx*22,sy*25,34))
        vol=extra.common(d.XTRMount_A.Shape).Volume
        if vol>1e-4:untrimmed.append({'x_mm':sx*22,'y_mm':sy*25,'overlap_mm3':vol})
assert len(hardware)==30
assert all(o.Shape.isValid() and len(o.Shape.Solids)==1 for o in hardware)
assert poses[0]['intersections'] and not poses[1]['intersections'],poses
assert all(x['gap_to_rib_mm']>0 for x in gaps),gaps
assert float(d.Params.get('plate_width'))==64 and float(d.Params.get('clamp_hole'))==6.6
assert float(s.get('plate_width'))==66.85 and float(s.get('clamp_hole'))==9
report={'status':'DIMENSIONAL TRIAL ONLY; loads deferred by owner',
        'document':'CanisterMount.FCStd','group':'M8Trial',
        'new_plate_bodies':[o.Name for o in d.M8PlateBodies.Group],
        'shared_rack':True,'shared_XTR_master':'BracketReference',
        'product':'KERN RKU00080362010',
        'drawing_url':'https://cdn.vseinstrumenti.ru/images/goods/krepezh/metizy/21096272/560x504/207052334.jpg',
        'drawing_dimensions_mm':{'inner_diameter':36,'overall_height':68,'thread_length':40,'thread_major_diameter':8,'derived_leg_centres':44,'derived_outer_width':52},
        'new_plate_dimensions_mm':{'width':66.85,'hole_diameter':9,'hole_pattern':[44,50],
                                   'rail_side_gap':1,'washer_to_plate_edge':.425,'hole_edge_ligament':3.925},
        'original_plate_dimensions_unchanged_mm':{'width':64,'hole_diameter':6.6,'hole_pattern':[56,40]},
        'poses':poses,'A_nut_gaps':gaps,'untrimmed_stud_collisions_A':untrimmed,
        'trim_proposal_each_end_mm':8,
        'assumptions':{'nut_AF_mm':13,'nut_height_mm':6.5,'washer_OD_mm':16,'washer_thickness_mm':1.6},
        'limitations':['Ribs updated to owner38-39/~34 spans; exact angles and local details inferred.',
                       'A clearance0.36 depends on nut flats facing ribs; tightened clock angle and wrench envelope unverified.',
                       'ID36 around OD35 allows0.5 radial liner; full uncompressed1mm sleeve does not fit.',
                       'Conditional B+5 pose requires375mm spacing to fit the actual canister, owner estimate370mm.',
                       'B holes round at nominal290mm tube pitch; +/-10 requires slots or measurement before manufacture.',
                       'No revised cutting files released. Original plates and DXFs retained. No strength calculation.']}
(ROOT/'references/kern_m8x36_fit_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
print('M8 trial in original document:',report['new_plate_bodies'])
print('Poses:',poses)
print('A minimum nut/rib gap:',min(x['gap_to_rib_mm'] for x in gaps),'mm')
print('Original M6 plate dimensions retained')
