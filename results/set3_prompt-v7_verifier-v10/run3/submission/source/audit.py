import csv
import json
from collections import Counter,defaultdict
from pathlib import Path
import numpy as np


def main():
    root=Path(__file__).resolve().parents[2];out=root/'submission';assembly=json.loads((out/'assembly.json').read_text());modules=json.loads((out/'modules.json').read_text());sequence=json.loads((out/'assembly_sequence.json').read_text());manifest=json.loads((root/'library/library_manifest.json').read_text())['parts'];static=json.loads((out/'evidence/static.json').read_text());rows=list(csv.DictReader((out/'fasteners.csv').open()));seats=list(csv.DictReader((out/'located.csv').open()));entries={entry['id']:entry for entry in assembly['instances']};quantities=Counter(entry['part'] for entry in entries.values());preloads={};mass_kg=2.4;receiver_counts=Counter();worst_rigidity=0.
    for arm in assembly['arms'].values():
        for jaw in arm['jaws']:mass_kg+=static['printed'][jaw['part']]['volume']*.744e-6
    for name,entry in entries.items():
        key=entry['part'];rotation=np.array(entry['transform'])[:3,:3];worst_rigidity=max(worst_rigidity,np.linalg.norm(rotation.T@rotation-np.eye(3)),abs(np.linalg.det(rotation)-1))
        if key not in manifest:mass_kg+=static['printed'][key]['volume']*.744e-6;continue
        part=manifest[key]
        if 'mass_g' in part:mass_kg+=part['mass_g']/1000;continue
        if 'beaker_' in key:mass_kg+=.12;continue
        if 'erlenmeyer' in key:mass_kg+=.25+part['volume_mm3']*2.5e-6;continue
        density=(.94 if 'funnel' in key else 2.70 if key.startswith('frame/') or 'horn' in key else 7.85);mass_kg+=part['volume_mm3']*density*1e-6
    for row in rows:
        spec=manifest[entries[row['id']]['part']];diameter=spec['d'];hole={3:3.4,4:4.5,5:5.5}[diameter];preload=min({3:1000,4:2000,5:3000}[diameter],50*np.pi*(spec['head_dia']**2-hole**2)/4);preloads[row['id']]=preload;receiver_counts[row['receiver']]+=1
    screw_ids={name for name,entry in entries.items() if manifest.get(entry['part'],{}).get('category')=='screw'};expected=set(entries)|{'arm:'+name for name in assembly['arms']};added=Counter(ident for step in sequence['steps'] for ident in step['add']);packed=Counter(ident for group in modules['modules'] for ident in group['instances']);packed.update(['arm:'+name for name in modules['arms']]);screw_ids_csv=Counter(row['id'] for row in rows);glass={name for name,entry in entries.items() if entry['part'].startswith('labware/')};usage=defaultdict(list)
    for row in rows:
        for part in row['clamped'].split(';'):usage[part].append(row['id'])
    capacities={part:.3*sum(preloads[ident] for ident in ids) for part,ids in usage.items()};loads=dict(total_mass_estimate_kg=mass_kg,gross_3g_N=mass_kg*3*9.81,gross_2_times_1p118g_N=mass_kg*2*1.118*9.81,preload_friction_by_clamped_part_N=capacities,min_total_friction_N=min(capacities.values()),notes='Direct shear screen only. No proof of local cantilever moments or insert pullout. Each screw credited once per part listed, not per contact face.')
    result=dict(instance_count=len(entries),print_design_count=len(assembly['printed_parts']),screw_count=len(rows),max_rigid_rotation_error=worst_rigidity,sequence_exact=(set(added)==expected and max(added.values())==1),packing_exact=(set(packed)==expected and max(packed.values())==1),screws_exact=(set(screw_ids_csv)==screw_ids and max(screw_ids_csv.values())==1),non_tapped_receiver_counts_ok=all(receiver_counts[row['receiver']]==1 for row in rows if row['receiver_type']!='tapped'),all_glassware_accounted=not(glass-{row['part'] for row in seats}),bom={key:dict(used=number,available=manifest[key]['qty_available']) for key,number in quantities.items() if key in manifest},direct_shear_screen=loads)
    (out/'evidence/audit.json').write_text(json.dumps(result,indent=2));print('Coverage:',{key:value for key,value in result.items() if key not in ['bom','direct_shear_screen']},'mass:',mass_kg,'capacity:',min(capacities.values()))


if __name__=='__main__':main()
