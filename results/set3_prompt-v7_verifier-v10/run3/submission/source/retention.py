from cadbase import *


def main():
    assembly=json.loads((out/'assembly.json').read_text());entries={entry['id']:entry for entry in assembly['instances']};locations=list(csv.DictReader((out/'located.csv').open()));cache={};placed={};results={}
    for row in locations:
        for ident in [row['part'],row['locating_part']]:
            if ident in placed:continue
            entry=entries[ident];key=entry['part'];path=(root/'library'/next(filename for filename in manifest[key]['files'] if filename.endswith('.step'))) if key in manifest else out/'parts'/f'{key}.step'
            if key not in cache:cache[key]=Part.read(str(path))
            placed[ident]=transform(cache[key],np.array(entry['transform']))
        ident=row['part'];seat=placed[row['locating_part']];moving=placed[ident];load_axes={'right':(1,0),'left':(-1,0),'rear':(0,1),'front':(0,-1)};lift=np.fromstring(row['lift_out_direction'],sep=' ');baseline=max(abs(solid.common(seat).Volume) for solid in moving.Solids);directional={}
        for name,(lateral,longitudinal) in load_axes.items():
            gravity=np.array([.5*lateral,.5*longitudinal,-np.sqrt(.75)]);shifted=transform(moving,pose(2*lateral,2*longitudinal));volume=max(abs(solid.common(seat).Volume) for solid in shifted.Solids);directional[name]=dict(gravity_dot_lift=float(gravity@lift),overlap_after_2mm_mm3=volume,stopped_within_2mm=bool(volume>baseline+.02))
        results[ident]=dict(seat=row['locating_part'],baseline_mm3=baseline,samples=directional)
    (out/'evidence/retention.json').write_text(json.dumps(results,indent=2));print('not stopped at initial seating height:',[(ident,name) for ident,case in results.items() for name,row in case['samples'].items() if not row['stopped_within_2mm']],flush=True)


if __name__=='__main__':main()
