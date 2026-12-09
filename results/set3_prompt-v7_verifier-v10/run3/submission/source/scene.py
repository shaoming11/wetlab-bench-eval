import json
import tempfile
import xml.etree.ElementTree as ET
from functools import lru_cache
from scipy.spatial import ConvexHull
import trimesh
from kinematics import *
from layout import Rotation,pose

out=root/'submission'
design=json.loads((out/'assembly.json').read_text())
entries={item['id']:item for item in design['instances']}
cache=Path(tempfile.gettempdir())/'wetbench_geometry'


@lru_cache(None)
def mesh(key): return trimesh.load(cache/(key.replace('/','_')+'.stl'))


@lru_cache(None)
def hull(key):
    vertices=mesh(key).vertices;return np.asarray(vertices[ConvexHull(vertices).vertices])


def apply(mat,vertices):return np.asarray(vertices)@mat[:3,:3].T+mat[:3,3]


@lru_cache(None)
def links():
    document=ET.parse(root/'library/so101_arm/so101_new_calib.xml');result={}
    for body in document.findall('.//worldbody//body'):
        name=body.get('name'); parts=[]
        for geom in body.findall('geom'):
            key=geom.get('mesh');
            if geom.get('class')!='visual' or key in ('moving_jaw_so101_v1','wrist_roll_follower_so101_v1'):continue
            solid=trimesh.load(root/f'library/so101_arm/assets/{key}.stl');pos=np.fromstring(geom.get('pos','0 0 0'),sep=' ');quat=np.fromstring(geom.get('quat','1 0 0 0'),sep=' ');solid.vertices=1000*(Rotation.from_quat(np.roll(quat,-1)).apply(solid.vertices)+pos);parts.append(solid)
        for jaw in design['arms']['pourer']['jaws']:
            if jaw['link']==name or (jaw['link']=='moving_jaw' and name=='moving_jaw_so101_v1'):
                solid=mesh(jaw['part']).copy();solid.apply_transform(jaw['transform']);parts.append(solid)
        if parts:result[name]=trimesh.util.concatenate(parts)
    return result


@lru_cache(None)
def skeleton():return {name:np.asarray(body.vertices[ConvexHull(body.vertices).vertices]) for name,body in links().items()}


def fk(joints,base=None):
    data.qpos[:]=joints;mj.mj_kinematics(model,data); result={}
    for name in skeleton():
        body=data.body(name);mat=np.eye(4);mat[:3,:3]=body.xmat.reshape(3,3);mat[:3,3]=body.xpos*1000;result[name]=mat if base is None else base@mat
    return result


def folded_vertices(joints):return np.vstack([apply(mat,skeleton()[name]) for name,mat in fk(joints).items()])
