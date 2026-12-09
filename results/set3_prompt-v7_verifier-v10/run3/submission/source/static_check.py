import itertools
import tempfile
from collections import Counter
from cadbase import *


def examine():
    design=json.loads((out/'assembly.json').read_text()); cache=Path(tempfile.gettempdir())/'wetbench_geometry';cache.mkdir(exist_ok=True)
    shapes={}; bodies={}; bounds={}; entries={item['id']:item for item in design['instances']}; meshes={}; evidence={}; categories={}
    for key in sorted(set(item['part'] for item in entries.values())|set(design['printed_parts'])):
        path=(root/'library'/next(path for path in manifest[key]['files'] if path.endswith('.step'))) if key in manifest else out/'parts'/f'{key}.step'
        shape=Part.read(str(path));shapes[key]=shape;points,triangles=shape.tessellate(.045);mesh=trimesh.Trimesh([[pt.x,pt.y,pt.z] for pt in points],triangles);mesh.export(cache/(key.replace('/','_')+'.stl'));meshes[key]=mesh
        if key in design['printed_parts']:
            built=trimesh.load(out/'parts'/f'{key}_print.stl'); expected=np.ptp(mesh.vertices@design['printed_parts'][key]['print_up']); evidence[key]=dict(volume_error_pct=100*abs(built.volume/shape.Volume-1),height_delta_mm=abs(built.extents[2]-expected),watertight=bool(built.is_watertight),extent=built.extents.tolist(),volume=shape.Volume)
    counts=Counter(item['part'] for item in entries.values());over={key:count-manifest[key]['qty_available'] for key,count in counts.items() if key in manifest and count>manifest[key]['qty_available']}
    for ident,item in entries.items():
        key=item['part'];mat=np.array(item['transform']);bodies[ident]=transform(shapes[key],mat);pts=meshes[key].vertices@mat[:3,:3].T+mat[:3,3];bounds[ident]=np.stack([pts.min(0),pts.max(0)]);categories[ident]=manifest.get(key,{}).get('category','printed')
    sites={ident:box.tolist() for ident,box in bounds.items() if categories[ident]!='clamp' and 'clamp' not in ident and (box[0,0]<-914.501 or box[1,0]>914.501 or box[0,1]<-301.001 or box[0,2]<-.001)}
    receivers={tuple(sorted([row['id'],row['receiver']])) for row in csv.DictReader((out/'fasteners.csv').open())};fail=[];checked=0
    for first,second in itertools.combinations(entries,2):
        classes={categories[first],categories[second]};keys=[entries[ident]['part'] for ident in (first,second)];
        if tuple(sorted([first,second])) in receivers or 'labware' in classes or classes=={'horn','servo'} or any('T-nut_' in key for key in keys) and any('extrusion' in key for key in keys):continue
        if np.min(np.minimum(bounds[first][1],bounds[second][1])-np.maximum(bounds[first][0],bounds[second][0]))<1e-5:continue
        checked+=1; common=bodies[first].common(bodies[second]);vol=common.Volume;thickness=2*vol/common.Area if vol>0 and common.Area>0 else 0
        if vol>1 and thickness>.3:fail.append([first,second,round(vol,3),round(thickness,4)])
    result=dict(printed=evidence,pairs_tested_after_broadphase=checked,penetrations=fail,over_inventory=over,site_violations=sites);(out/'evidence').mkdir(exist_ok=True);(out/'evidence/static.json').write_text(json.dumps(result,indent=2));print('static',fail,'qty',over,'site',sites,flush=True)


if __name__=='__main__':examine()
