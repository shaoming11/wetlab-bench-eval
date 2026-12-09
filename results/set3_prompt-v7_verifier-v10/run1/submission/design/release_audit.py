import csv
import itertools
import json
from collections import Counter
import FreeCAD as App
import Part
from geometry import ASSEMBLY, MESHES, OUT, ROOT, arm_geometry, library_path, placed, triangles
from layout import np, transform
from static import cad_pose

def audit():
    lib=json.loads((ROOT/'library/library_manifest.json').read_text())['parts']; items={x['id']:x for x in ASSEMBLY['instances']}; stepdata=json.loads((OUT/'assembly_sequence.json').read_text());packing=json.loads((OUT/'modules.json').read_text());sc=list(csv.DictReader((OUT/'fasteners.csv').open()));receivers=[s['receiver'] for s in sc]
    allids=set(items)|{'arm:pourer','arm:transfer'};seqids=[i for s in stepdata['steps'] for i in s['add']];packed=[i for module in packing['modules'] for i in module['instances']]+['arm:'+a for a in packing['arms']];counts=Counter(i['part'] for i in items.values());solid={};mass=2.4;group=Counter();bounds=[]
    for key in counts:
        solid[key]=Part.read(str(library_path(key)));volume=abs(solid[key].Volume)
        p=lib.get(key,{});category=p.get('category','printed');density={'printed':.744,'horn':2.7,'bracket':2.7,'rail':2.7,'labware':.91}.get(category,7.85)
        grams=p.get('mass_g',p.get('mass_empty_g',volume*density/1000)+p.get('fill_mL',0));group[category]+=counts[key]*grams/1000;mass+=counts[key]*grams/1000
    for arm in packing['arms']:
        record=packing['arms'][arm];frame=np.array(record['packed_base_transform']);verts=np.vstack([placed(MESHES[key].vertices,pose) for key,pose,_ in arm_geometry(arm,record['q'],frame)]);bounds.append((arm,verts.min(0),verts.max(0)))
        for jaw in ASSEMBLY['arms'][arm]['jaws']:mass+=abs(Part.read(str(library_path(jaw['part']))).Volume)*.744e-6
    for module in packing['modules']:
        frame=np.array(module['packed_transform']);verts=np.vstack([placed(triangles(items[ident]['part']).vertices,frame@np.array(items[ident]['transform'])) for ident in module['instances']]);bounds.append((module['name'],verts.min(0),verts.max(0)))
    smallest=min(np.linalg.norm(np.maximum(0,np.maximum(a-d,c-b))) for (_,a,b),(_,c,d) in itertools.combinations(bounds,2));lo=np.min([b[1] for b in bounds],0);hi=np.max([b[2] for b in bounds],0)
    def shape(ident):return cad_pose(solid[items[ident]['part']],items[ident]['transform'])
    spline=shape('stage_servo').common(shape('stage_horn')); preload={}
    for row in sc:
        spec=lib[items[row['id']]['part']];dia=spec['d'];hole={3:3.4,4:4.5,5:5.5}[dia];annulus=np.pi*(spec['head_dia']**2-hole**2)/4;preload[spec['d']]=min({3:1000,4:2000,5:3000}[dia],50*annulus)
    screws={key for key,it in items.items() if lib.get(it['part'],{}).get('category')=='screw'};assigned={r['id'] for r in sc};tools=json.loads((OUT/'tool_report.json').read_text());typed={};
    for name in ['carousel','stage']:
        comp=ASSEMBLY['mechanisms'][name];r=65 if name=='stage' else 64;typed[name]=comp['axis_point']
    return dict(instance_count=len(items),print_count=len(ASSEMBLY['printed_parts']),bom_excess={k:v-lib[k]['qty_available'] for k,v in counts.items() if k in lib and v>lib[k]['qty_available']},sequence_complete=Counter(seqids)==Counter(allids),pack_complete=Counter(packed)==Counter(allids),schedule_complete=(screws==assigned and len(sc)==len(assigned)),screws=len(sc),tnut_or_nut_duplicate_receivers=[k for k,v in Counter(receivers).items() if v!=1 and lib[items[k]['part']]['category'] in ('tnut','nut','insert')],packed_min_mm=lo.tolist(),packed_max_mm=hi.tolist(),packed_min_module_box_gap_mm=float(smallest),mass_screen_kg=mass,three_g_N=mass*3*9.81,carry_design_N=mass*2*1.118*9.81,one_bolt_friction_N={k:v*.3 for k,v in preload.items()},two_M3_joint_friction_N=preload[3]*.6,minimum_sampled_key_swing_deg=min(x['best_sampled_swing_deg'] for x in tools['screws']),library_spline_overlap_mm3=spline.Volume,library_spline_overlap_area_mm2=spline.Area,stage_throw_mm=2*65*np.sin(np.deg2rad(115)/2))

if __name__=='__main__':
    result=audit();(OUT/'release_audit.json').write_text(json.dumps(result,indent=2)+'\n');print(result)
