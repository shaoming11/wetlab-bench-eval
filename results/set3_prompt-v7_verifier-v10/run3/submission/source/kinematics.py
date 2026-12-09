from pathlib import Path
import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from layout import bases, scale, pick, rack, fill, funnel_z, grip_height, grip_offset, roll_home

root = Path(__file__).resolve().parents[2]
model = mj.MjModel.from_xml_path(str(root/'library/so101_arm/so101_new_calib.xml'))
data = mj.MjData(model)
limits = model.jnt_range.copy()


def forward(arm, joints):
    data.qpos[:] = joints
    mj.mj_kinematics(model, data)
    body = data.body('gripper')
    frame = np.eye(4)
    frame[:3,:3] = body.xmat.reshape(3,3)
    frame[:3,3] = 1000*body.xpos
    return bases[arm] @ frame


def ik(arm, xyz, pitch=0, roll=roll_home, jaw=.45, point=grip_offset, strict=True):
    def residual(values):
        pan,lift,elbow = values
        transform = forward(arm, [pan,lift,elbow,pitch-lift-elbow,roll,jaw])
        return transform[:3,:3] @ point+transform[:3,3]-xyz
    solution = least_squares(residual, [0,-.55,1.05], xtol=1e-11, gtol=1e-11, ftol=1e-11)
    if abs(solution.x[2])>1.69:
        for seed in [[0,-1.1,1.4],[0,.2,1.4],[0,-1,1.0]]:
            attempt=least_squares(residual,seed,xtol=1e-11,gtol=1e-11,ftol=1e-11)
            if np.linalg.norm(residual(attempt.x))<.01 and abs(attempt.x[2])<1.69:solution=attempt;break
    pan,lift,elbow = solution.x
    joints = np.array([pan,lift,elbow,pitch-lift-elbow,roll,jaw]); joints[:4]=(joints[:4]+np.pi)%(2*np.pi)-np.pi
    error = np.linalg.norm(residual(solution.x)); margin = np.min(np.minimum(joints-limits[:,0],limits[:,1]-joints))
    if strict and (error > .01 or margin < 0):
        raise ValueError((arm, np.round(xyz,1), np.round(joints,2), error, margin))
    return joints,error,margin


if __name__ == '__main__':
    for arm, points in [('pourer',[scale,*rack[:2],fill]),('transfer',[scale,pick])]:
        for xyz in points:
            for h in ([funnel_z-fill[2]+30] if xyz is fill else [grip_height,grip_height+60,grip_height+115]):
                modes = [(pitch, ik(arm,xyz+[0,0,h],pitch=pitch,strict=False)) for pitch in [0,-.3,.3,-.6,.6]]
                print(arm,xyz,h,[(pitch, np.round(ans[1:],2).tolist()) for pitch,ans in modes])
