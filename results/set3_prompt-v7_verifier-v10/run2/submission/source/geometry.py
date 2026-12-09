import json
from functools import lru_cache
from pathlib import Path

import mujoco as mj
import numpy as np
import trimesh
from scipy.spatial import ConvexHull

from layout import LIB,OUT
from motion import model,data

scratch=Path('/tmp/bench');assembly=json.loads((OUT/'assembly.json').read_text());manifest=json.loads((LIB/'library_manifest.json').read_text())['parts']
entries={item['id']:item for item in assembly['instances']}


def transformed(points,matrix):return points @ matrix[:3,:3].T+matrix[:3,3]


@lru_cache(None)
def mesh(part):
    path=LIB/next(name for name in manifest[part]['files'] if name.endswith('.stl')) if part in manifest else scratch/(part+'.stl');return trimesh.load_mesh(path)


def arm_meshes(q):
    data.qpos[:]=q;mj.mj_forward(model,data);links=[]
    for index in range(model.ngeom):
        if model.geom_group[index]!=2:continue
        mid=model.geom_dataid[index];name=model.mesh(mid).name
        if name.startswith(('moving_jaw','wrist_roll_follower')):continue
        verts=model.mesh_vert[model.mesh_vertadr[mid]:model.mesh_vertadr[mid]+model.mesh_vertnum[mid]]*1000
        faces=model.mesh_face[model.mesh_faceadr[mid]:model.mesh_faceadr[mid]+model.mesh_facenum[mid]]
        matrix=np.eye(4);matrix[:3,:3]=data.geom_xmat[index].reshape(3,3);matrix[:3,3]=data.geom_xpos[index]*1000
        links.append((str(index),model.body(model.geom_bodyid[index]).name,verts,faces,matrix))
    for part,body in [('fixed_cheek','gripper'),('swing_cheek','moving_jaw_so101_v1')]:
        link=data.body(body);matrix=np.eye(4);matrix[:3,:3]=link.xmat.reshape(3,3);matrix[:3,3]=link.xpos*1000
        links.append((part,body,mesh(part).vertices,mesh(part).faces,matrix))
    return links


@lru_cache(None)
def hull(part):
    vertices=mesh(part).vertices;return vertices[ConvexHull(vertices).vertices]
