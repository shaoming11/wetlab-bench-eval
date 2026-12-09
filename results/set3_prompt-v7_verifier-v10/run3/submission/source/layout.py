import numpy as np
from scipy.spatial.transform import Rotation


def pose(x=0, y=0, z=0, yaw=0):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_euler('z', yaw, degrees=True).as_matrix()
    result[:3, 3] = [x,y,z]
    return result


bases = {'pourer':pose(155,350,50,-90), 'transfer':pose(-167,350,36,-90)}
scale = np.array([0.,114.,76.7])
carousel = np.array([-240.,42.,0.])
pick = carousel + [0,54,78]
rack = np.array([[194.,50.,47.],[350.,34.,47.],[316.,106.,47.]])
stage = np.array([63.,-52.,0.])
fill = stage + [0,70,64]
funnel_z = fill[2] + 148 - 39 + 104
grip_height = 48.
grip_offset = np.array([0.,0.,-107.])
roll_home = .04868


def near_direction(name,point):
    pivot=(bases[name]@np.array([38.8353,0,0,1]))[:2];vector=pivot-np.array(point)[:2];return vector/np.linalg.norm(vector)
