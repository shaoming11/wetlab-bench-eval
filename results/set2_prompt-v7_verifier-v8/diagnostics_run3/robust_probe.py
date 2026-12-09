"""Direct, sampled-state reproduction of all 50 seeded base errors at s6 t=4.

No full replay, no solver or evaluation edits. The developer's placement after
s3 is reconstructed from the grasp and last held sample before release.
"""
import json, math, sys
from pathlib import Path
import numpy as np
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common

D = Path(__file__).resolve().parent
PIPE = D.parents[1] / "pipeline"
sys.path.insert(0, str(PIPE))
from wetlab_verify import schema, geom, arm, stage1

S = D.parent / "run3/workspace/submission"
lib = schema.Library(PIPE / "task/library", D / "cache_robust")
sub = schema.load_submission(S, lib, D / "cache_robust")
arms = arm.Arms(sub)
assert tuple(arms.names) == schema.ARM_NAMES

def q(step, t):
    a = np.loadtxt(S / "trajectories" / f"{step}_pourer.csv", delimiter=",", skiprows=1)
    return np.array([np.interp(t, a[:,0], a[:,j+1]) for j in range(6)])

def gripper(step, t, base):
    return base @ arms.fk(q(step,t))[0]["gripper"]

# Events are consumed on the first dt=.1 sample at/after the declared time.
# Release removes the object before updating held poses at that sample.
grasp_t = math.ceil((7.98-1e-9)/stage1.ROBUST_DT)*stage1.ROBUST_DT
release_sample_t = math.ceil((36.46-1e-9)/stage1.ROBUST_DT)*stage1.ROBUST_DT
last_held_t = release_sample_t-stage1.ROBUST_DT
inst = sub.instances["developer_cup"]
step_file = next(f for f in lib.parts[inst.part]["files"] if f.endswith(".step"))
target_local = geom.read_step(lib.root / step_file)
fixed_local = geom.read_step(S / "parts/fixed_jaw.step")
fixed_mesh = geom.load_mesh_cached(S / "parts/fixed_jaw.step", D / "cache_robust")
rng = np.random.default_rng(stage1.ROBUST_SEED)
rows = []
for k in range(stage1.ROBUST_N):
    perturbations = {}
    bases = {}
    for name in arms.names:
        dx, dy = rng.uniform(-stage1.ROBUST_XY_MM, stage1.ROBUST_XY_MM, 2) + rng.uniform(-stage1.ROBUST_XY_MM, stage1.ROBUST_XY_MM, 2)
        yaw_deg = rng.uniform(-stage1.ROBUST_YAW_DEG, stage1.ROBUST_YAW_DEG) + rng.uniform(-stage1.ROBUST_YAW_DEG, stage1.ROBUST_YAW_DEG)
        p = arms.base_T[name][:3,3]
        bd = geom.translation([dx,dy,0]) @ geom.translation(p) @ geom.rot_axis([0,0,1], math.radians(yaw_deg)) @ geom.translation(-p)
        bases[name] = bd @ arms.base_T[name]
        perturbations[name] = dict(dx_mm=float(dx),dy_mm=float(dy),yaw_deg=float(yaw_deg))
        assert abs(dx)<=2 and abs(dy)<=2 and abs(yaw_deg)<=.5
    base = bases["pourer"]
    delta = gripper("s3",last_held_t,base) @ np.linalg.inv(gripper("s3",grasp_t,base))
    target_mesh = geom.transformed(inst.mesh,delta)
    Tjaw = gripper("s6",4.0,base)
    jaw_mesh = geom.transformed(fixed_mesh,Tjaw)
    a = geom.fcl_obj(geom.fcl_bvh(jaw_mesh))
    b = geom.fcl_obj(geom.fcl_bvh(target_mesh))
    collided = geom.fcl_collide(a,b)
    distance,_,_ = geom.fcl_distance(a,b)
    common = BRepAlgoAPI_Common(geom.shape_transformed(fixed_local,Tjaw), geom.shape_transformed(target_local,delta@inst.T))
    common.Build()
    exact_volume = geom.shape_volume(common.Shape())
    event_delta_k = gripper("s3",36.46,base) @ np.linalg.inv(gripper("s3",7.98,base))
    event_target_mesh = geom.transformed(inst.mesh,event_delta_k)
    event_contact = geom.fcl_collide(a,geom.fcl_obj(geom.fcl_bvh(event_target_mesh)))
    event_common = BRepAlgoAPI_Common(geom.shape_transformed(fixed_local,Tjaw),geom.shape_transformed(target_local,event_delta_k@inst.T))
    event_common.Build()
    rows.append(dict(replay=f"replay_{k:02d}",base_errors=perturbations,fcl_collision=bool(collided),
                     fcl_surface_distance_mm=float(distance),exact_common_mm3=float(exact_volume),
                     exact_event_state_fcl_collision=bool(event_contact),exact_event_state_common_mm3=float(geom.shape_volume(event_common.Shape())),
                     sampled_developer_displacement_max_abs=float(np.max(abs(delta-np.eye(4))))))

nominal_base = arms.base_T["pourer"]
event_delta = gripper("s3",36.46,nominal_base) @ np.linalg.inv(gripper("s3",7.98,nominal_base))
official = json.loads((D.parent / "run3/report.json").read_text())
rob = next(c for c in official["stages"]["stage1"]["checks"] if c["id"]=="1.6")
worst = max(rows,key=lambda r:r["exact_common_mm3"])
least = min(rows,key=lambda r:r["exact_common_mm3"])
report = dict(method="direct fixed-jaw/developer sampled-state collision at s6 t=4.0 only; no full replay",
              seed=stage1.ROBUST_SEED,arm_draw_order=arms.names,
              grasp_sample_s=grasp_t,release_processing_sample_s=release_sample_t,last_held_sample_s=last_held_t,
              exact_event_time_developer_delta_max_abs=float(np.max(abs(event_delta-np.eye(4)))),
              all_errors_inside_prompt_bounds=True,contact_cases=sum(r["fcl_collision"] for r in rows),
              exact_penetration_cases=sum(r["exact_common_mm3"]>1e-6 for r in rows),
              exact_event_state_contact_cases=sum(r["exact_event_state_fcl_collision"] for r in rows),
              exact_event_state_penetration_cases=sum(r["exact_event_state_common_mm3"]>1e-6 for r in rows),
              exact_event_state_common_volume_range_mm3=[min(r["exact_event_state_common_mm3"] for r in rows),max(r["exact_event_state_common_mm3"] for r in rows)],
              official_contact_cases=sum(r["contacts"]>0 for r in rob["items"]),
              official_all_first_contacts=[r["first_contact"] for r in rob["items"]],
              minimum_exact_overlap=least,maximum_exact_overlap=worst,rows=rows)
(D/"robust_probe.json").write_text(json.dumps(report,indent=2)+"\n")
print(json.dumps({k:v for k,v in report.items() if k not in ("rows","official_all_first_contacts")},indent=2),flush=True)
assert report["contact_cases"]==stage1.ROBUST_N
assert report["exact_penetration_cases"]==stage1.ROBUST_N
