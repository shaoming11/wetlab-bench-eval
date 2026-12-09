import json
import math

import numpy as np
from scipy.spatial.transform import Rotation

from geometry import arm_meshes,entries,mesh,scratch
from layout import OUT
from motion import base
from replay import Collider,gap


def check():
    process=json.loads((OUT/'process.json').read_text());event=next(item for item in process['events'] if item['step']=='s3' and item['type']=='grasp');arm='pourer';track=np.loadtxt(OUT/'trajectories/s3_pourer.csv',delimiter=',',skiprows=1);q=track[round(event['t']*50),1:];cup=entries['dev'];shape=mesh(cup['part']);fixture=Collider('dev',shape.vertices,shape.faces,np.array(cup['transform']));values=[]
    for dx,dy,yaw in [(0,0,0)]+[(dx,dy,yaw) for dx in [-2,2] for dy in [-2,2] for yaw in [-.5,.5]]:
        mount=base(arm);mount[:2,3]+=[dx,dy];mount[:3,:3]=Rotation.from_euler('z',yaw,degrees=True).as_matrix()@mount[:3,:3];record=dict(dx=dx,dy=dy,yaw=yaw)
        for name,body,vertices,faces,matrix in arm_meshes(q):
            if not name.endswith('cheek'):continue
            jaw=Collider(name,vertices,faces,mount@matrix);record[name]=gap(jaw,fixture)
        values.append(record)
    (scratch/'offset.json').write_text(json.dumps(values,indent=2));print(values)


if __name__=='__main__':check()
