import json
from pathlib import Path
import numpy as np
import trimesh
from layout import DATA, MODEL, OUT, ROOT, mujoco, transform

CACHE=Path('/tmp/wetlab-scratch/part-cache')
CACHE.mkdir(parents=True,exist_ok=True)
ASSEMBLY=json.loads((OUT/'assembly.json').read_text())
MESHES={}

def library_path(key):
    return ROOT/'library'/(key+'.step') if '/' in key else OUT/'parts'/(key+'.step')

def triangles(key):
    if key not in MESHES:
        path=library_path(key); cache=CACHE/(path.stem+'.npz')
        if not cache.exists() or cache.stat().st_mtime < path.stat().st_mtime:
            import FreeCAD
            import Part
            shape=Part.read(str(path)); points,faces=shape.tessellate(.05)
            np.savez(cache,verts=np.array([tuple(v) for v in points]),faces=np.asarray(faces),volume=shape.Volume)
        with np.load(cache) as archive: MESHES[key]=trimesh.Trimesh(archive['verts'],archive['faces'],process=False)
    return MESHES[key]

def placed(points,pose):return points@pose[:3,:3].T+pose[:3,3]

def arm_geometry(arm,q,world,full=False):
    DATA.qpos[:]=q;mujoco.mj_kinematics(MODEL,DATA)
    result=[]
    for geom in range(MODEL.ngeom):
        if MODEL.geom_group[geom]!=2:continue
        index=MODEL.geom_dataid[geom];name=MODEL.mesh(index).name
        if 'wrist_roll_follower' in name or 'moving_jaw' in name:continue
        key='robot:'+name
        if key not in MESHES:
            verts=MODEL.mesh_vert[MODEL.mesh_vertadr[index]:MODEL.mesh_vertadr[index]+MODEL.mesh_vertnum[index]].copy()*1000
            faces=MODEL.mesh_face[MODEL.mesh_faceadr[index]:MODEL.mesh_faceadr[index]+MODEL.mesh_facenum[index]].copy()
            MESHES[key]=trimesh.Trimesh(verts,faces,process=False)
        pose=world@transform(DATA.geom_xpos[geom]*1000,DATA.geom_xmat[geom].reshape(3,3))
        result.append((key,pose,MODEL.geom_bodyid[geom]))
    for jaw in ASSEMBLY['arms'][arm]['jaws']:
        key=jaw['part'];triangles(key)
        index=MODEL.body('gripper' if jaw['link']=='gripper' else 'moving_jaw_so101_v1').id
        pose=world@transform(DATA.xpos[index]*1000,DATA.xmat[index].reshape(3,3))@np.array(jaw['transform'])
        result.append((key,pose,index))
    return result

def points_of_arm(arm,q):
    return np.vstack([placed(MESHES[key].vertices,pose) for key,pose,_ in arm_geometry(arm,q,np.eye(4))])
