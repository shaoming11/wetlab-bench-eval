import csv
import json
import math

import FreeCAD as App
import Part
import MeshPart
import numpy as np
from scipy.spatial.transform import Rotation

from layout import LIB,OUT

manifest=json.loads((LIB/'library_manifest.json').read_text())['parts']
parts={}; instances={}; sequence=[]; screws=[]; located=[]; mechanisms={}; arms={}
scope='bench'
V=App.Vector
UP=(0,0,1)


def box(x,y,z,dx,dy,dz):
    return Part.makeBox(dx,dy,dz,V(x,y,z))


def cylinder(x,y,z,radius,height):
    return Part.makeCylinder(radius,height,V(x,y,z))


def plate(x1,y1,x2,y2,z1,z2):
    return box(x1,y1,z1,x2-x1,y2-y1,z2-z1)


def unite(*shapes):
    return shapes[0].multiFuse(list(shapes[1:])).removeSplitter() if len(shapes)>1 else shapes[0]


def subtract(shape,*cutters):
    return shape.cut(list(cutters)).removeSplitter() if cutters else shape


def hole(x,y,radius):
    return cylinder(x,y,-300,radius,600)


def polygon(points,z,depth):
    vertices=[V(x,y,z) for x,y in points];return Part.Face(Part.makePolygon(vertices+vertices[:1])).extrude(V(0,0,depth))


def hexagon(x,y,z,flats,depth):
    radius=flats/math.sqrt(3)
    return polygon([(x+radius*math.cos(i*math.pi/3),y+radius*math.sin(i*math.pi/3)) for i in range(6)],z,depth)


def transform(x=0,y=0,z=0,yaw=0,rot=None):
    matrix=np.eye(4); matrix[:3,3]=[x,y,z];matrix[:3,:3]=Rotation.from_euler('z',yaw,degrees=True).as_matrix() if rot is None else rot
    return matrix


def oriented(pos,direction,long=None):
    normal=np.array(direction,dtype=float);normal/=np.linalg.norm(normal)
    if long is None:long=[1,0,0] if abs(normal[0])<.9 else [0,1,0]
    tangent=np.array(long)-np.dot(long,normal)*normal;tangent/=np.linalg.norm(tangent)
    return transform(*pos,rot=np.column_stack((tangent,np.cross(normal,tangent),normal)))


def printed(name,shape,up=UP,material='PLA',infill=60):
    shape=shape.removeSplitter()
    if not shape.isValid() or len(shape.Solids)!=1:raise ValueError((name,'invalid or disconnected',len(shape.Solids)))
    folder=OUT/'parts';shape.exportStep(str(folder/f'{name}.step'))
    orient=App.Rotation(V(*up),V(0,0,1));copy=shape.copy();copy.Placement=App.Placement(V(),orient).multiply(copy.Placement)
    bounds=copy.BoundBox;copy.translate(V(-bounds.XMin,-bounds.YMin,-bounds.ZMin));mesh=MeshPart.meshFromShape(Shape=copy,LinearDeflection=.035,AngularDeflection=.12,Relative=False)
    mesh.write(str(folder/f'{name}_print.stl'));parts[name]=dict(material=material,infill_pct=infill,print_up=list(up))


def place(id,part,matrix,direction=(0,0,-1)):
    if id in instances:raise ValueError(id)
    if part not in manifest and part not in parts:raise KeyError(part)
    instances[id]=dict(id=id,part=part,transform=np.asarray(matrix).round(10).tolist());step(id,direction);return id


def step(id,direction=(0,0,-1)):
    sequence.append(dict(name='Install '+id,scope=scope,add=[id],insert_dir={id:list(direction)}))


def mount(name,direction=(0,0,-1)):
    sequence.append(dict(name='Fit '+name,scope='bench',mount=name,add=[],insert_dir={name:list(direction)}))


def keypart(suffix):
    return next(key for key in manifest if key.endswith('/'+suffix))


def held(item,fixture,feature='pocket',travel='restrained'):
    located.append([item,fixture,feature,'0 0 1',travel])


def screw(id,dia,length,at,normal,receiver,kind,clamped,ret='n/a'):
    place(id,keypart(f'SHCS_ISO4762_M{dia}x{length}'),oriented(at,normal),-np.array(normal));screws.append([id,receiver,kind,';'.join(clamped),ret])


def tnut(id,dia,length,at,normal,stack,clamped,rail_dir):
    normal=np.array(normal);at=np.array(at);nut=id+'_T';pos=at-(1.8+stack)*normal
    place(nut,keypart(f'T-nut_2020_drop-in_M{dia}'),oriented(pos,normal,np.cross(rail_dir,normal)),-normal)
    screw(id,dia,length,at,normal,nut,'tnut',clamped)


def nutted(id,dia,length,at,normal,stack,clamped,lock=False):
    normal=np.array(normal);at=np.array(at);nut=id+'_N'
    place(nut,keypart(('nyloc_nut_DIN985_' if lock else 'hex_nut_ISO4032_')+f'M{dia}'),oriented(at-stack*normal,-normal),normal)
    screw(id,dia,length,at,normal,nut,'nyloc' if lock else 'nut',clamped,'pocket')


def drive(name,base,point,direction,moving):
    mechanisms[name]=dict(type='revolute',base=base,axis_point=list(point),axis_dir=list(direction),moving=moving)


def save():
    def default(value):return value.item() if isinstance(value,np.generic) else value.tolist()
    for file,obj in [('assembly',dict(units='mm',printed_parts=parts,instances=list(instances.values()),arms=arms,mechanisms=mechanisms)),('assembly_sequence',dict(steps=sequence))]:
        (OUT/f'{file}.json').write_text(json.dumps(obj,indent=1,default=default))
    for file,header,rows in [('fasteners','id,receiver,receiver_type,clamped,nut_retention',screws),('located','part,locating_part,feature,lift_out_direction,transport',located)]:
        with (OUT/f'{file}.csv').open('w',newline='') as stream:
            writer=csv.writer(stream);writer.writerow(header.split(','));writer.writerows(rows)
