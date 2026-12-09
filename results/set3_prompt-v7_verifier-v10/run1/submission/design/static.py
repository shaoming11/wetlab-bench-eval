import csv
import itertools
import json
from collections import Counter
import FreeCAD as App
import Part
from geometry import ASSEMBLY, CACHE, library_path, triangles, OUT, np, trimesh

def cad_pose(shape,pose):
    matrix=App.Matrix();matrix.A=np.asarray(pose).ravel().tolist()
    shape=shape.copy();shape.Placement=App.Placement(matrix).multiply(shape.Placement)
    return shape

def main():
    src={}; shapes={}; bounds={}; parts={}; stats={}; print_results={}
    for item in ASSEMBLY['instances']:
        key=item['part']; ident=item['id']
        if key not in src:src[key]=Part.read(str(library_path(key)));triangles(key)
        shape=cad_pose(src[key],item['transform']);shapes[ident]=shape;box=shape.BoundBox
        bounds[ident]=np.array([[box.XMin,box.YMin,box.ZMin],[box.XMax,box.YMax,box.ZMax]])
        parts[ident]=key
    for key,data in ASSEMBLY['printed_parts'].items():
        mesh=trimesh.load(OUT/'parts'/(key+'_print.stl')); local=triangles(key); volume=float(np.load(CACHE/(key+'.npz'))['volume']); ext=np.ptp(local.vertices@data['print_up'])
        print_results[key]=dict(watertight=bool(mesh.is_watertight),relative_volume_error=abs(mesh.volume-volume)/volume,height_error=abs(mesh.extents[2]-ext),extent=mesh.extents.tolist())
    stats['prints']=print_results
    bolts={frozenset([r['id'],r['receiver']]) for r in csv.DictReader((OUT/'fasteners.csv').open())}
    overlaps=[]; examined=0
    for a,b in itertools.combinations(shapes,2):
        if frozenset([a,b]) in bolts:continue
        pk=[parts[a],parts[b]]
        if any(k.startswith('labware/') for k in pk):continue
        if any('T-nut' in k for k in pk) and any('extrusion' in k for k in pk):continue
        if all(k.startswith('actuators/') for k in pk) and any('horn' in k for k in pk):continue
        if np.min(np.minimum(bounds[a][1],bounds[b][1])-np.maximum(bounds[a][0],bounds[b][0]))<.001:continue
        examined+=1; common=shapes[a].common(shapes[b]);vol=common.Volume
        if vol>1 and common.Area>0 and 2*vol/common.Area>.3:overlaps.append([a,b,round(vol,3),round(2*vol/common.Area,3)])
    xyz=np.stack([v for k,v in bounds.items() if 'clamp_' not in k]);stats['site_bounds']=[xyz[:,0].min(0).tolist(),xyz[:,1].max(0).tolist()]
    stats.update(overlaps=overlaps,exact_pair_tests=examined)
    (OUT/'static_report.json').write_text(json.dumps(stats,indent=2)+'\n');print('common volumes:',overlaps)

if __name__=='__main__':main()
