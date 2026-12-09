from pathlib import Path
import numpy as np
import mujoco
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'submission'
MODEL = mujoco.MjModel.from_xml_path(str(ROOT / 'library/so101_arm/so101_new_calib.xml'))
DATA = mujoco.MjData(MODEL)
BODY = MODEL.body('gripper').id
SITE = MODEL.site('gripperframe').id
CENTRE = np.array([0., 0., -100.])
UP_ROLL = np.pi/2 + np.arcsin(.0486602912)
GRIP_H = 44.

def transform(position, rot=None):
    result = np.eye(4)
    result[:3, 3] = position
    if rot is not None:
        result[:3,:3] = rot
    return result

def rz(degrees):
    return Rotation.from_euler('z',degrees,degrees=True).as_matrix()

BASE = {arm:transform([side,363.8353,34.4],rz(-90)) for arm, side in [('transfer',-145),('pourer',145)]}
PICK = np.array([-203.,55.,88.])
SCALE = np.array([-45.,58.,72.])
DEV = np.array([200.,51.,50.])
WATER = np.array([281.,75.,50.])
SOAP = np.array([377.,67.,50.])
FILL = np.array([350.,185.,83.])
FUNNEL = FILL + [0,0,212.]

def forward(arm, joints):
    DATA.qpos[:] = joints
    mujoco.mj_kinematics(MODEL, DATA)
    return BASE[arm] @ transform(DATA.xpos[BODY]*1000,DATA.xmat[BODY].reshape(3,3))

def solve(arm, target, roll=UP_ROLL, jaw=.45, lip=False, guess=None, pitch=0.):
    local_point = CENTRE.copy()
    if lip:
        local_point += [-28., -(74.-GRIP_H), 0.]
    def unpack(angles):
        return np.r_[angles,pitch-angles[1]-angles[2],roll,jaw]
    def residual(angles):
        pose = forward(arm,unpack(angles))
        return pose[:3,:3] @ local_point + pose[:3,3] - target
    best = least_squares(residual, np.array([0.,-.4,.9]) if guess is None else guess[:3],xtol=1e-12,gtol=1e-10,ftol=1e-12)
    joints = unpack(best.x)
    if np.linalg.norm(best.fun)>.05 or (joints < MODEL.jnt_range[:,0]).any() or (joints > MODEL.jnt_range[:,1]).any():
        raise ValueError((arm,target,joints,best.fun))
    return joints

if __name__ == '__main__':
    for arm, places in [('transfer',[PICK,SCALE]),('pourer',[SCALE,DEV,WATER])]:
        for place in places:
            for rise in (GRIP_H, GRIP_H+95):
                print(arm, place+ [0,0,rise],solve(arm,place+[0,0,rise]).round(3))
    for place in [SCALE+[0,0,74], FUNNEL]:
        for tilt in [0,45,90,112]:
            print('pour',place,tilt,solve('pourer',place+[0,0,35],roll=UP_ROLL-np.deg2rad(tilt),lip=True).round(3))
