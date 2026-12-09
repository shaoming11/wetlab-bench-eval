from pathlib import Path
import csv
import json
import numpy as np
import FreeCAD as App
import Part
import trimesh
from layout import pose, Rotation

V=App.Vector
root=Path(__file__).resolve().parents[2]
out=root/'submission'
manifest=json.loads((root/'library/library_manifest.json').read_text())['parts']
instances={}; printed={}; steps=[]; schedule=[]; located=[]; mechanisms={}; arms={}
plate_holes={}; seat_holes={}


def block(xmin,xmax,ymin,ymax,zmin,zmax):
    return Part.makeBox(xmax-xmin,ymax-ymin,zmax-zmin,V(xmin,ymin,zmin))


def cylinder(rad,low,high,x=0,y=0): return Part.makeCylinder(rad,high-low,V(x,y,low))


def ring(outer,inner,low,high,x=0,y=0): return cylinder(outer,low,high,x,y).cut(cylinder(inner,low-1,high+1,x,y))


def prism(points,low,high):
    corners=[V(x,y,low) for x,y in points]; return Part.Face(Part.makePolygon(corners+corners[:1])).extrude(V(0,0,high-low))


def join(*pieces): return pieces[0].multiFuse(list(pieces[1:])).removeSplitter() if len(pieces)>1 else pieces[0]


def transform(shape,mat):
    result=shape.copy(); result.Placement=App.Placement(App.Matrix(*np.asarray(mat).flatten().tolist())).multiply(result.Placement); return result


def rz(yaw): return pose(yaw=yaw)


def rotation(axis,angle):
    result=np.eye(4); result[:3,:3]=Rotation.from_rotvec(np.asarray(axis)*np.radians(angle)).as_matrix(); return result


def part(ident,shape,up=(0,0,1),material='PLA',fill=60):
    shape=shape.removeSplitter(); assert len(shape.Solids)==1 and shape.isValid(),(ident,len(shape.Solids),shape.isValid()); shape.exportStep(str(out/'parts'/f'{ident}.step'))
    rotation_mat=App.Rotation(V(*up),V(0,0,1)); printable=shape.copy(); printable.Placement=App.Placement(V(),rotation_mat).multiply(shape.Placement)
    verts,faces=printable.tessellate(.032); mesh=trimesh.Trimesh([[v.x,v.y,v.z] for v in verts],faces,process=True); mesh.remove_unreferenced_vertices(); mesh.apply_translation(-mesh.bounds[0]); assert mesh.is_watertight and abs(mesh.volume/shape.Volume-1)<.02,(ident,mesh.is_watertight,mesh.volume,shape.Volume); mesh.export(out/'parts'/f'{ident}_print.stl'); assert max(mesh.extents)<=256,(ident,mesh.extents); printed[ident]=dict(material=material,infill_pct=fill,print_up=list(up))


def add(ident,key,mat):
    assert ident not in instances and (key in printed or key in manifest),(ident,key)
    instances[ident]=dict(id=ident,part=key,transform=np.round(mat,10).tolist()); return ident


def made(ident,shape,mat,up=(0,0,1),fill=60):
    part(ident,shape,up,fill=fill);return add(ident,ident,mat)


def step(name,ids=(),scope='bench',mount=None,dirs=None):
    entry=dict(name=name,scope=scope,add=list(ids),insert_dir=dirs or {});
    if mount: entry['mount']=mount
    steps.append(entry)


def locate(ident,seat,feature='pocket',transport='removed',direction='0 0 1'):
    located.append(dict(part=ident,locating_part=seat,feature=feature,lift_out_direction=direction,transport=transport))


def fasten(name,dia,length,mat,receiver,kind,clamped,ret='n/a',button=False):
    key=('BHCS_ISO7380_' if button else 'SHCS_ISO4762_')+f'M{dia}x{length}'; add(name,'fasteners/'+key,mat);schedule.append(dict(id=name,receiver=receiver,receiver_type=kind,clamped=';'.join(clamped),nut_retention=ret));return name


def rail_bolts(ident,points,length=8):
    nuts=[]; screws=[]
    for index,(x,y) in enumerate(points):
        name=f'{ident}_rail_{index+1}'; nut=name+'_tn'; nuts.append(add(nut,'fasteners/T-nut_2020_drop-in_M5',pose(x,y,18.2))); screws.append(fasten(name,5,length,pose(x,y,20+length-5.6),nut,'tnut',[ident]));
    return nuts,screws


def screwcuts(shape,points,length=8,offset=(0,0,0)):
    for wx,wy in points:
        x,y=wx-offset[0],wy-offset[1]; seat=20+length-5.6-offset[2];shape=shape.cut(cylinder(2.75,-100,300,x,y)).cut(cylinder(5.3,seat,300,x,y))
    return shape


def register_drive(name,base,moving,point,axis=(0,0,1)):
    mechanisms[name]=dict(type='revolute',base=base,axis_point=list(point),axis_dir=list(axis),moving=moving)


def save():
    for name,obj in [('assembly',dict(units='mm',printed_parts=printed,instances=list(instances.values()),arms=arms,mechanisms=mechanisms)),('assembly_sequence',dict(steps=steps))]: (out/(name+'.json')).write_text(json.dumps(obj,indent=2))
    for name,rows in [('fasteners',schedule),('located',located)]:
        with (out/(name+'.csv')).open('w') as stream:
            writer=csv.DictWriter(stream,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)
