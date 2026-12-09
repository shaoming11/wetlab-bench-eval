"""Fit the public SO-101 MuJoCo model to the reference CAD arms (as-built pose) and derive the planner -> URDF map.

Run:  cd <repo> && .venv/bin/python -m adapter.arm_fit
Writes work/arm/arm_fit.json (all lengths mm, all angles rad unless the key says _deg; frames are the REFERENCE
world frame unless the key says otherwise).

Method
------
1. Parts.  Every visual mesh of the MuJoCo model is paired by name with the CAD solids of the same part (GEOM_CAD).
   A coarse chain pose is found without any prior fit (base yaw scan on the CAD base, then one joint at a time by a
   scan over its URDF range); from it every mesh is registered freely (6 DoF, unsigned point-to-surface distance,
   soft-L1) onto its own CAD part.  Printed parts register to ~0.005 mm, i.e. the parts are the same.
2. Base and q_asbuilt.  world_from_base = registered pose of the base moulding (MJCF `base` body = model root, mm).
   Joints 1-4 = rotation of each CAD link about the model's joint axis relative to its CAD parent.  Joint 5 = roll of
   the gripper mounting pose (step 4).  Joint 6 = convention (step 4).  The CAD stacks the links differently from the
   public model (offsets along the joint axes, 0.5 deg tilts), so no joint angles reproduce the CAD arm exactly; the
   residuals at the chain pose, the inter-link differences and the joint-axis comparison (model vs the planner's
   AXES_A vs CAD bores) are reported.  A free 11-parameter fit is computed and rejected (it tilts the base).
3. Planner model and sign map.  The planner kinematics (not in the bundle) are reconstructed as rotations about the
   AXES_A lines; the rotation senses are found by trying all 32 combinations on the pick stations.  The signs of the
   literal map q_urdf = q_asbuilt + sign * q_planner are found the same way with MuJoCo FK.  Station errors are given
   for the reconstruction, the literal map and the position-IK corrected map.
4. Custom gripper.  Mounting pose of the URDF `gripper` link (roll axis on the planner roll axis, jaw axis parallel to
   the GR-02 pivot bore), transforms of GR-01/GR-02/GR-03 relative to the `gripper` / `moving_jaw_so101_v1` links,
   jaw-axis offset from the GR-02 bore, closing direction, gripper-joint offset convention.
"""
from __future__ import annotations
import os
for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ.setdefault(_v, "1")          # small-array numerics: BLAS threads only add contention
import itertools
import json
import re
import sys
import tomllib
import numpy as np
import trimesh
from scipy.optimize import least_squares, minimize_scalar
from scipy.spatial.transform import Rotation

from adapter import refmodel
from adapter.armlib import (Arm, SurfDist, sample_mesh, T_from, inv, apply, JOINTS, BODIES, REF, WORK, XML,
                            TASK_FROM_REF)
from wetlab_verify import geom

SEED = 20261207
N_FIT = 1200          # STL surface samples per mesh during optimisation
N_EVAL = 4000         # STL surface samples per mesh for the reported residuals
LOSS_SCALE = 0.5      # mm, soft-L1 scale

# (MuJoCo body, MuJoCo mesh) -> regex on the CAD occurrence name below "SO101 Assembly v4"
GEOM_CAD = {
    ("base", "base_so101_v2"): r"^Base_SO101 v12",
    ("base", "base_motor_holder_so101_v1"): r"^Base_08p v18",
    ("base", "waveshare_mounting_plate_so101_v2"): r"^WaveShare_Mounting_Plate",
    ("base", "sts3215_03a_v1"): r"^ST3215 Servo v2 \(1\)",
    ("shoulder", "sts3215_03a_v1"): r"^ST3215 Servo v2 \(2\)",
    ("shoulder", "motor_holder_so101_base_v1"): r"^Motor_holder_SO101_Base",
    ("shoulder", "rotation_pitch_so101_v1"): r"^Rotation_Pitch_SO101",
    ("upper_arm", "sts3215_03a_v1"): r"^ST3215 Servo v2 \(3\)",
    ("upper_arm", "upper_arm_so101_v1"): r"^Upper_arm_SO101",
    ("lower_arm", "under_arm_so101_v1"): r"^Under_arm_SO101",
    ("lower_arm", "motor_holder_so101_wrist_v1"): r"^Motor_holder_SO101_Wrist",
    ("lower_arm", "sts3215_03a_v1"): r"^ST3215 Servo v2 \(4\)",
    ("wrist", "sts3215_03a_no_horn_v1"): r"^ST3215 Servo v2 \(5\)",
    ("wrist", "wrist_roll_pitch_so101_v2"): r"^Wrist_Roll_Pitch_SO100",
    ("gripper", "sts3215_03a_v1"): r"^ST3215 Servo v2 \(6\)",
}
# body moved by each arm joint (joint i sets the pose of CHAIN[i+1] relative to CHAIN[i])
CHAIN = ["base", "shoulder", "upper_arm", "lower_arm", "wrist", "gripper"]
ARMS = {"A": dict(role="pourer", prefix="REF-SO101-STOCK-A:1+", pan_xy=(397.5, 599.62)),
        "B": dict(role="transfer", prefix="REF-SO101-STOCK-B:1+", pan_xy=(604.9, 599.62))}
# planner joint axes at the as-built pose, copied from assembly/_source/arm_axes.py (old base position, pan at 330, 525.7)
AXES_A = [((330.0, 525.7, 47.3), (0, 0, 1)), ((351.2, 494.3, 139.4), (1, 0, 0)), ((352.7, 606.8, 168.4), (1, 0, 0)),
          ((354.8, 472.3, 172.5), (1, 0, 0.017)), ((337.2, 448.9, 172.0), (0, 1, 0)), ((318.1, 387.2, 191.4), (1, 0, 0))]
AXES_A_PAN = np.array([330.0, 525.7, 0.0])
# stations (reference frame, mm): REFERENCE.md / ASSEMBLY_README.md / layout_final.md Update 13
STATIONS = {
    "carousel_pick": dict(xy=(807.9 + 84.0 * np.cos(np.radians(220.6)), 523.5 + 84.0 * np.sin(np.radians(220.6))), bottom_z=61.7),
    "scale": dict(xy=(620.0, 406.7), bottom_z=63.7),
    "rack1_developer": dict(xy=(192.3, 394.6), bottom_z=60.2),
    "rack2_soap": dict(xy=(134.6, 477.1), bottom_z=60.2),
    "rack3_warm_water": dict(xy=(108.5, 574.4), bottom_z=60.2),
    "funnel": dict(xy=(450.0, 282.0), rim_z=233.0),
}
BEAKER_H, BEAKER_R = 74.0, 28.0


def log(*a):
    print(*a, flush=True)


# ----------------------------------------------------------------------------------------------------------------
# CAD side
# ----------------------------------------------------------------------------------------------------------------
def cad_for_arm(insts, tag):
    pre = ARMS[tag]["prefix"]
    out = {}
    for key, rx in GEOM_CAD.items():
        sel = [i for i in insts if i["path"].startswith(pre) and re.match(rx, i["path"].split("+")[2])]
        if not sel:
            raise RuntimeError(f"no CAD occurrence for {key} on arm {tag}")
        out[key] = dict(insts=sel, mesh=trimesh.util.concatenate([refmodel.mesh(i) for i in sel]))
    return out


def gripper_parts(insts, tag):
    def one(name):
        sel = [i for i in insts if i["path"].startswith(name)]
        if len(sel) != 1:
            raise RuntimeError(f"expected exactly one occurrence {name!r}, got {len(sel)}")
        return sel[0]
    return dict(GR01=one(f"GR-01 gripper body ({tag})"), GR02=one(f"GR-02 moving jaw ({tag})"),
                GR03_fixed=one(f"GR-03 fin-ray finger TPU ({tag} fixed)"),
                GR03_moving=one(f"GR-03 fin-ray finger TPU ({tag} moving)"))


# ----------------------------------------------------------------------------------------------------------------
# fit
# ----------------------------------------------------------------------------------------------------------------
class Fitter:
    def __init__(self, arm: Arm, cad, n_pts, seed):
        self.arm = arm
        self.items = []        # (geom id, body, mesh name, STL samples in geom frame, SurfDist of the CAD part)
        for k, (g, body, mname) in enumerate(arm.geoms):
            if (body, mname) not in cad:
                continue
            P = sample_mesh(arm.geom_mesh(g), n_pts, seed + k)
            self.items.append(dict(g=g, body=body, mesh=mname, P=P, key=(body, mname)))
        self.cad = cad
        self.sd = {key: SurfDist(c["mesh"], spacing=0.5, seed=seed) for key, c in cad.items()}

    def residuals(self, T_wb, q5, bodies=None, per_item=False):
        _, geoms, _, _ = self.arm.fk(list(q5) + [0.0])
        out = []
        for it in self.items:
            if bodies is not None and it["body"] not in bodies:
                continue
            Pw = apply(T_wb @ geoms[it["g"]], it["P"])
            d = self.sd[it["key"]].query(Pw)
            out.append(d)
        return out if per_item else np.concatenate(out)


def unpack(x):
    return T_from(x[0:3], x[3:6]), x[6:11]


def fit_arm(arm: Arm, cad, tag):
    fz = Fitter(arm, cad, N_FIT, SEED)
    # --- start: base. Pan-servo output axis of the model is at x = 38.8353 mm in the base frame (shoulder body).
    b0, _, anchors0, _ = arm.fk([0] * 6)
    pan_local = anchors0[0]
    servo1 = cad[("base", "sts3215_03a_v1")]["mesh"].bounds
    base_cad = cad[("base", "base_so101_v2")]["mesh"].bounds
    best = None
    for yaw_deg in range(0, 360, 15):
        Rz = Rotation.from_euler("z", yaw_deg, degrees=True)
        # put the base mesh AABB centre on the CAD base AABB centre
        g_base = [it for it in fz.items if it["key"] == ("base", "base_so101_v2")][0]
        _, geoms, _, _ = arm.fk([0] * 6)
        Pb = apply(geoms[g_base["g"]], g_base["P"])
        Pr = Rz.apply(Pb)
        t = base_cad.mean(axis=0) - (Pr.min(axis=0) + Pr.max(axis=0)) / 2
        T = T_from(Rz.as_rotvec(), t)
        c = float(np.mean(fz.residuals(T, [0] * 5, bodies=["base"])))
        if best is None or c < best[0]:
            best = (c, yaw_deg, T)
    log(f"[{tag}] base yaw scan: best {best[1]} deg, mean residual {best[0]:.2f} mm")
    x = np.concatenate([Rotation.from_matrix(best[2][:3, :3]).as_rotvec(), best[2][:3, 3], np.zeros(5)])

    def solve(x0, free, bodies):
        free = np.array(free)

        def fun(p):
            xx = x0.copy()
            xx[free] = p
            T, q = unpack(xx)
            return fz.residuals(T, q, bodies=bodies)
        r = least_squares(fun, x0[free], loss="soft_l1", f_scale=LOSS_SCALE, diff_step=1e-4,
                          x_scale=np.where(free < 3, 0.01, np.where(free < 6, 1.0, 0.01)), max_nfev=60)
        xx = x0.copy()
        xx[free] = r.x
        return xx
    x = solve(x, list(range(6)), ["base"])
    T, q = unpack(x)
    log(f"[{tag}] base-only fit: mean {np.mean(fz.residuals(T, q, bodies=['base'])):.3f} mm")
    # --- joints one at a time: scan the URDF range, then refine
    scan = {}
    for j in range(5):
        child = CHAIN[j + 1]
        lo, hi = arm.limits[j]
        grid = np.arange(np.ceil(np.degrees(lo) / 3) * 3, np.degrees(hi) + 1e-9, 3.0)
        costs = []
        for a in grid:
            xx = x.copy()
            xx[6 + j] = np.radians(a)
            T, q = unpack(xx)
            costs.append(float(np.mean(fz.residuals(T, q, bodies=[child]))))
        order = np.argsort(costs)
        x[6 + j] = np.radians(grid[order[0]])
        x = solve(x, [6 + j], [child])
        T, q = unpack(x)
        c = float(np.mean(fz.residuals(T, q, bodies=[child])))
        # second-best separated minimum (uniqueness of the scan)
        second = next((costs[o] for o in order[1:] if abs(grid[o] - grid[order[0]]) > 9), None)
        scan[JOINTS[j]] = dict(scan_best_deg=float(grid[order[0]]), refined_deg=float(np.degrees(x[6 + j])),
                               mean_mm=c, next_best_separate_minimum_mean_mm=second)
        log(f"[{tag}] joint {JOINTS[j]}: scan best {grid[order[0]]:.0f} deg -> {np.degrees(x[6 + j]):.3f} deg, "
            f"child-link mean {c:.3f} mm (next separate minimum {second:.2f} mm)")
    # --- exact targets: free 6-DoF registration of every mesh onto its CAD part, starting from the coarse chain pose
    T, q = unpack(x)
    bod, geoms, _, _ = arm.fk(list(q) + [0.0])
    reg = {}
    for k, (g, body, mname) in enumerate(arm.geoms):
        key = (body, mname)
        if key not in cad:
            continue
        P = sample_mesh(arm.geom_mesh(g), 2500, SEED + 50 + k)
        sd = SurfDist(cad[key]["mesh"], spacing=0.3, seed=SEED)
        D, dist = register(sd, apply(T @ geoms[g], P))
        reg[g] = dict(key=key, P=P, target=apply(D @ T @ geoms[g], P), T_world_geom=D @ T @ geoms[g],
                      T_world_body=D @ T @ bod[body],
                      mean=float(dist.mean()), max=float(dist.max()), median=float(np.median(dist)))
    printed = [g for g, r in reg.items() if not r["key"][1].startswith("sts3215")]

    def chain_res(xx, use):
        Tm, qq = unpack(xx)
        _, gm, _, _ = arm.fk(list(qq) + [0.0])
        return np.concatenate([(apply(Tm @ gm[g], reg[g]["P"]) - reg[g]["target"]).ravel() for g in use])

    def rms(v):
        return float(np.sqrt(np.mean(np.sum(v.reshape(-1, 3) ** 2, axis=1))))
    xs = [0.01] * 3 + [1.0] * 3 + [0.01] * 5
    kw = dict(xtol=1e-13, ftol=1e-13, gtol=1e-13)
    # (rejected) all 11 parameters against all printed parts: the base tilts to absorb the link stack-up differences
    r_all = least_squares(lambda xx: chain_res(xx, printed), x, x_scale=xs, **kw)
    T_all, q_all = unpack(r_all.x)
    # (adopted) base = registered pose of the base moulding (base_so101_v2, the part bolted to the rails).  The other two
    # base-link parts are reported against it (the CAD carries the WaveShare plate ~1 mm off the model's position).
    base_g = [g for g in printed if reg[g]["key"][0] == "base"]
    T_base = [r["T_world_body"] for r in reg.values() if r["key"] == ("base", "base_so101_v2")][0]
    xb = x.copy()
    xb[:3] = Rotation.from_matrix(T_base[:3, :3]).as_rotvec()
    xb[3:6] = T_base[:3, 3]
    # joints shoulder_pan .. wrist_flex: rotation of each CAD link about the model's joint axis relative to its CAD parent
    # (twist part of the relative pose of the registered printed parts; see interlink_report).  The CAD link stack-up
    # differs from the model (offsets along the joint axes, 0.5 deg tilts), which no joint angle can reproduce.
    inter, _ = interlink_report(arm, reg)
    for j in range(4):
        xb[6 + j] = np.radians(inter[j]["joint_angle_deg"])
    dist_g = [g for g in printed if reg[g]["key"][0] != "base"]

    def fq(p):
        return chain_res(xb, dist_g)

    def fb(p):
        return chain_res(xb, base_g)

    class _R:      # keep the names used below
        pass
    rb, rq = _R(), _R()
    rb.x, rq.x = xb[:6], xb[6:10]
    T, q = unpack(xb)
    q = q.copy()
    q[4] = 0.0     # wrist_roll entry is set in gripper_block (from the gripper mounting pose)
    tilt_all = float(np.degrees(np.arccos(np.clip((T_all[:3, :3].T @ T[:3, :3])[2, 2], -1, 1))))
    info = dict(base_rms_mm=rms(fb(rb.x)), links_rms_mm=rms(fq(rq.x)),
                rejected_11_parameter_fit=dict(
                    note="base + 5 joints fitted to all printed parts at once; rejected because the base leaves the CAD base",
                    point_rms_mm=rms(r_all.fun), base_tilt_from_adopted_deg=tilt_all,
                    base_rotation_from_adopted_deg=float(np.degrees(np.linalg.norm(Rotation.from_matrix(T_all[:3, :3].T @ T[:3, :3]).as_rotvec()))),
                    base_origin_shift_mm=[float(v) for v in (T_all[:3, 3] - T[:3, 3])],
                    q_deg=[float(v) for v in np.degrees(q_all)]))
    log(f"[{tag}] base-link printed parts: point RMS {info['base_rms_mm']:.4f} mm; links 1-4 printed parts: point RMS "
        f"{info['links_rms_mm']:.3f} mm, q = {np.degrees(q[:4]).round(4)} deg; rejected 11-parameter fit: RMS "
        f"{rms(r_all.fun):.3f} mm with the base tilted {tilt_all:.2f} deg")
    return T, q, scan, reg, info


def kabsch(src, dst):
    """Rigid transform (4x4) that best maps points src onto dst in the least-squares sense."""
    cs, cd = src.mean(axis=0), dst.mean(axis=0)
    U, _, Vt = np.linalg.svd((src - cs).T @ (dst - cd))
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = cd - R @ cs
    return T


def register(sd, Pw, iters=10, f_scale=LOSS_SCALE):
    """Free rigid registration of world points Pw onto the surface behind `sd`. Returns (4x4 increment, distances)."""
    D_tot = np.eye(4)
    for _ in range(iters):
        c0 = Pw.mean(axis=0)

        def fun(p):
            R = Rotation.from_rotvec(p[:3]).as_matrix()
            return sd.query((Pw - c0) @ R.T + c0 + p[3:], k=4)
        r = least_squares(fun, np.zeros(6), loss="soft_l1", f_scale=f_scale, diff_step=1e-5,
                          x_scale=[0.01] * 3 + [1.0] * 3, max_nfev=100)
        R = Rotation.from_rotvec(r.x[:3]).as_matrix()
        D = np.eye(4)
        D[:3, :3] = R
        D[:3, 3] = c0 + r.x[3:] - R @ c0
        Pw = apply(D, Pw)
        D_tot = D @ D_tot
        if np.linalg.norm(r.x[3:]) < 1e-4 and np.linalg.norm(r.x[:3]) < 2e-6:
            break
    return D_tot, sd.query(Pw, k=6)


def residual_report(arm: Arm, cad, T_wb, q5, reg):
    """Per mesh: STL->CAD and CAD->STL surface distances at the chain pose, the STL->CAD distance after the free
    6-DoF registration of that mesh alone, and how far the chain pose is from that free pose."""
    _, geoms, _, _ = arm.fk(list(q5) + [0.0])
    rows = []
    for k, (g, body, mname) in enumerate(arm.geoms):
        key = (body, mname)
        if key not in cad:
            rows.append(dict(body=body, mesh=mname, cad=None, note="hidden in the CAD (replaced by the custom gripper)"))
            continue
        stl = arm.geom_mesh(g)
        P = sample_mesh(stl, N_EVAL, SEED + 100 + k)
        sd = SurfDist(cad[key]["mesh"], spacing=0.3, seed=SEED)
        T0 = T_wb @ geoms[g]
        d = sd.query(apply(T0, P), k=6)
        stl_w = stl.copy()
        stl_w.apply_transform(T0)
        sd_stl = SurfDist(stl_w, spacing=0.3, seed=SEED)
        Pc = sample_mesh(cad[key]["mesh"], N_EVAL, SEED + 200 + k)
        dr = sd_stl.query(Pc, k=6)
        D = reg[g]["T_world_geom"] @ inv(T0)            # chain pose -> free pose
        c = apply(T0, P).mean(axis=0)
        n = [i["path"].split("+")[2] for i in cad[key]["insts"]]
        rows.append(dict(
            body=body, mesh=mname, cad=n[0] + (" (%d solids)" % len(n) if len(n) > 1 else ""),
            used_in_chain_solve=bool(not mname.startswith("sts3215") or body == "gripper"),
            stl_to_cad_mm=dict(mean=float(d.mean()), median=float(np.median(d)), p95=float(np.percentile(d, 95)), max=float(d.max())),
            cad_to_stl_mm=dict(mean=float(dr.mean()), median=float(np.median(dr)), p95=float(np.percentile(dr, 95)), max=float(dr.max())),
            free_registration=dict(stl_to_cad_mean_mm=reg[g]["mean"], stl_to_cad_median_mm=reg[g]["median"],
                                   stl_to_cad_max_mm=reg[g]["max"],
                                   chain_to_free_shift_at_centroid_mm=float(np.linalg.norm(apply(D, c) - c)),
                                   chain_to_free_shift_xyz_mm=[float(v) for v in (apply(D, c) - c)],
                                   chain_to_free_rotation_deg=float(np.degrees(np.linalg.norm(Rotation.from_matrix(D[:3, :3]).as_rotvec()))))))
    links = {}
    for body in CHAIN:
        for label, sel in (("printed_parts", lambda r: not r["mesh"].startswith("sts3215")), ("all_meshes", lambda r: True)):
            rr = [r for r in rows if r["body"] == body and r.get("cad") and sel(r)]
            if rr:
                links.setdefault(body, {})[label] = dict(
                    stl_to_cad_mean_mm=float(np.mean([r["stl_to_cad_mm"]["mean"] for r in rr])),
                    stl_to_cad_max_mm=float(np.max([r["stl_to_cad_mm"]["max"] for r in rr])),
                    cad_to_stl_mean_mm=float(np.mean([r["cad_to_stl_mm"]["mean"] for r in rr])),
                    cad_to_stl_max_mm=float(np.max([r["cad_to_stl_mm"]["max"] for r in rr])),
                    meshes=[r["mesh"] for r in rr])
    return rows, links


# ----------------------------------------------------------------------------------------------------------------
# joint axes: model vs planner vs CAD bores
# ----------------------------------------------------------------------------------------------------------------
def line_line(p, d, q, e):
    """angle (deg, as undirected lines) and distance between line (p,d) and the point q's projection: distance from q
    to the line (p,d), plus shortest distance between the two lines."""
    d = d / np.linalg.norm(d)
    e = e / np.linalg.norm(e)
    ang = np.degrees(np.arccos(min(1.0, abs(float(d @ e)))))
    w = q - p
    return ang, float(np.linalg.norm(w - (w @ d) * d))


def axes_report(arm: Arm, T_wb, q5, tag, insts):
    _, _, anchors, axes = arm.fk(list(q5) + [0.0])
    aw = apply(T_wb, anchors)
    dw = axes @ T_wb[:3, :3].T
    shift = np.array([ARMS[tag]["pan_xy"][0], ARMS[tag]["pan_xy"][1], 0.0]) - AXES_A_PAN
    # CAD cylinders of this arm's structural parts, horns and custom gripper
    pre = ARMS[tag]["prefix"]
    cyl = []
    for i in insts:
        p = i["path"]
        if p.startswith(pre):
            seg = p.split("+")[2]
            if not (re.match(r"^(Base_SO101|Base_08p|Rotation_Pitch|Motor_holder|Upper_arm|Under_arm|Wrist_Roll_Pitch)", seg) or "舵盘" in p):
                continue
        elif not p.startswith((f"GR-01 gripper body ({tag})", f"GR-02 moving jaw ({tag})")):
            continue
        for r, pt, dr, area in refmodel.cylinders(geom.read_brep(i["brep"])):
            cyl.append((r, pt, dr / np.linalg.norm(dr), area, p.split("+")[-1]))
    rows = []
    for j in range(6):
        pp = np.array(AXES_A[j][0]) + shift
        pd = np.array(AXES_A[j][1], float)
        pd /= np.linalg.norm(pd)
        ang, dist = line_line(aw[j], dw[j], pp, pd)
        # nearest CAD bore to the model axis (parallel within 3 deg)
        best = None
        for r, pt, dr, area, name in cyl:
            a, dd = line_line(aw[j], dw[j], pt, dr)
            if a < 3.0 and (best is None or dd < best[0]):
                best = (dd, a, r, name)
        # nearest CAD bore to the planner axis (parallel within 3 deg; arm_axes.py uses |cos| > 0.998 = 3.6 deg)
        bestp = None
        for r, pt, dr, area, name in cyl:
            a, dd = line_line(pp, pd, pt, dr)
            if a < 3.0 and (bestp is None or dd < bestp[0]):
                bestp = (dd, a, r, name)
        rows.append(dict(joint=JOINTS[j], model_axis_point_mm=aw[j].tolist(), model_axis_dir=dw[j].tolist(),
                         planner_axis_point_mm=pp.tolist(), planner_axis_dir=pd.tolist(),
                         model_vs_planner=dict(angle_deg=ang, planner_point_to_model_axis_mm=dist,
                                               dir_dot=float(dw[j] @ pd)),
                         model_vs_nearest_cad_bore=None if best is None else dict(
                             distance_mm=best[0], angle_deg=best[1], bore_radius_mm=best[2], part=best[3]),
                         planner_vs_nearest_cad_bore=None if bestp is None else dict(
                             distance_mm=bestp[0], angle_deg=bestp[1], bore_radius_mm=bestp[2], part=bestp[3])))
    return rows


def interlink_report(arm: Arm, reg):
    """How the CAD places each link relative to its parent, compared with the public model's joint: the part of the
    relative pose that a rotation about the model's joint axis cannot produce."""
    primary = {"base": "base_so101_v2", "shoulder": "rotation_pitch_so101_v1", "upper_arm": "upper_arm_so101_v1",
               "lower_arm": "under_arm_so101_v1", "wrist": "wrist_roll_pitch_so101_v2", "gripper": "sts3215_03a_v1"}
    W = {r["key"][0]: r["T_world_body"] for r in reg.values() if primary[r["key"][0]] == r["key"][1]}
    b0, _, _, _ = arm.fk([0] * 6)
    rows = []
    for j in range(5):
        par, ch = CHAIN[j], CHAIN[j + 1]
        E = inv(inv(b0[par]) @ b0[ch]) @ (inv(W[par]) @ W[ch])       # = Rz(q) for a perfect match
        quat = Rotation.from_matrix(E[:3, :3]).as_quat()
        qz = 2 * np.arctan2(quat[2], quat[3])
        Rres = Rotation.from_euler("z", -qz).as_matrix() @ E[:3, :3]
        rows.append(dict(joint=JOINTS[j], child=ch, child_pose_source=primary[ch] + (" (servo; +-0.3 mm, +-0.5 deg)" if ch == "gripper" else ""),
                         joint_angle_deg=float(np.degrees(qz)),
                         off_axis_rotation_deg=float(np.degrees(np.linalg.norm(Rotation.from_matrix(Rres).as_rotvec()))),
                         offset_along_joint_axis_mm=float(E[2, 3]),
                         offset_perpendicular_to_joint_axis_mm=float(np.hypot(E[0, 3], E[1, 3]))))
    return rows, W


def planner_axes(tag):
    shift = np.array([ARMS[tag]["pan_xy"][0], ARMS[tag]["pan_xy"][1], 0.0]) - AXES_A_PAN
    return [dict(joint=JOINTS[j], point_mm=(np.array(AXES_A[j][0]) + shift).tolist(),
                 dir=(np.array(AXES_A[j][1], float) / np.linalg.norm(AXES_A[j][1])).tolist(), sense=None) for j in range(6)], shift


def grip_frame(shift):
    """Planner gripper frame (layout/grip_frames.json, arm A entry at the old base) moved with the arm base."""
    gf = json.load(open(REF / "layout/grip_frames.json"))["A"]
    gd = json.load(open(REF / "layout/gripper_design.json"))
    gp = np.array(gf["gp"]) + shift
    e1, e2, g = np.array(gf["e1"]), np.array(gf["e2"]), np.array(gf["g"])
    c2 = gd["grip"]["56"]["centre2d"]
    zmid = float(np.mean(gd["Z"]))
    return dict(gp=gp, e1=e1, e2=e2, g=g, centre2d=c2, zmid=zmid, design=gd)


def gripper_block(arm: Arm, tag, insts, T_wb, q5, W_reg, pax, gfr, anim):
    """Mounting pose of the custom gripper on the URDF `gripper` link, the wrist_roll entry of q_asbuilt, the part
    transforms and the gripper-joint map."""
    parts = gripper_parts(insts, tag)
    b0, g0, anc0, ax0 = arm.fk([0] * 6)
    ja_l = apply(inv(b0["gripper"]), anc0[5])                 # jaw (gripper joint) axis point in the gripper link
    jd_l = b0["gripper"][:3, :3].T @ ax0[5]                   # ... and direction
    roll_p, roll_d = np.array(pax[4]["point_mm"]), np.array(pax[4]["dir"])
    # GR-02 pivot bore: the CAD cylinder of GR-02 closest to the planner's jaw axis
    piv_p, piv_d = np.array(pax[5]["point_mm"]), np.array(pax[5]["dir"])
    best = None
    for r, pt, dr, area in refmodel.cylinders(geom.read_brep(parts["GR02"]["brep"])):
        ang, dd = line_line(piv_p, piv_d, pt, dr / np.linalg.norm(dr))
        if ang < 3.0 and (best is None or dd < best[0]):
            best = (dd, ang, r, pt, dr / np.linalg.norm(dr))
    bore_p, bore_d = best[3], best[4]
    # orientation of the link as mounted: link z = roll axis, link jaw axis = GR-02 bore direction (senses taken
    # from the chain pose so that nothing flips)
    Tc = T_wb @ arm.body_pose(list(q5) + [0.0], "gripper")
    zc = Tc[:3, 2]
    z = roll_d * np.sign(roll_d @ zc)
    jc = Tc[:3, :3] @ jd_l
    jw = bore_d * np.sign(bore_d @ jc)
    jw = jw - (jw @ z) * z
    jw /= np.linalg.norm(jw)
    # R maps link axes (z_l, jd_l, z_l x jd_l) onto (z, jw, z x jw)
    A = np.column_stack([[0, 0, 1.0], jd_l, np.cross([0, 0, 1.0], jd_l)])
    B = np.column_stack([z, jw, np.cross(z, jw)])
    R = B @ np.linalg.inv(A)
    # origin on the planner roll axis, placed along it so that the model's jaw axis sits at the bore's station
    G = np.eye(4)
    G[:3, :3] = R
    G[:3, 3] = roll_p + (((bore_p - roll_p) @ z) - (R @ ja_l) @ z) * z
    # wrist_roll entry of q_asbuilt: the roll angle that brings the chain's gripper link closest to G
    Rrel = Tc[:3, :3].T @ G[:3, :3]
    quat = Rotation.from_matrix(Rrel).as_quat()
    q5 = np.array(q5, float)
    q5[4] = 2 * np.arctan2(quat[2], quat[3])
    Tc = T_wb @ arm.body_pose(list(q5) + [0.0], "gripper")
    d_chain = G[:3, 3] - Tc[:3, 3]
    # model jaw axis (as mounted) against the GR-02 bore
    jaw_pt = apply(G, ja_l)
    ang_j, dist_j = line_line(jaw_pt, G[:3, :3] @ jd_l, bore_p, bore_d)
    spacing_model = float(np.linalg.norm(ja_l[:2] - (ja_l[:2] @ jd_l[:2]) * jd_l[:2]))   # jaw axis to roll axis (link z)
    w = bore_p - roll_p
    spacing_cad = float(abs(w @ np.cross(z, jw)))
    # servo-6 registration as a cross-check of G
    Wg = W_reg["gripper"]
    cross = dict(origin_difference_mm=[float(v) for v in (Wg[:3, 3] - G[:3, 3])],
                 rotation_difference_deg=float(np.degrees(np.linalg.norm(Rotation.from_matrix(G[:3, :3].T @ Wg[:3, :3]).as_rotvec()))),
                 note="free registration of the gripper-link servo mesh (sts3215_03a_v1) onto CAD servo (6); servo meshes "
                      "differ from the CAD servos (median 0.14 mm) so this is only good to about 0.3 mm / 0.5 deg")
    # --- gripper joint: convention q_urdf = OFFSET + q6
    bp = tomllib.load(open(REF / "layout/bench_params.toml", "rb"))
    off = np.radians(float(bp["gripper"]["cad_to_mj_offset_deg"]))
    q6_open, q6_close = float(anim["open"][tag]), float(anim["close"][tag])

    def jaw_pose(theta):          # world pose of the moving-jaw link with the gripper link mounted at G
        b, _, _, _ = arm.fk([0, 0, 0, 0, 0, theta])
        return G @ inv(b["gripper"]) @ b["moving_jaw_so101_v1"]
    J0 = jaw_pose(off)
    M_grip, M_jaw = inv(G), inv(J0)
    # --- closing direction and finger gaps against an ideal 56 mm beaker at the planner's side-grasp centre
    c_side = gfr["gp"] + gfr["centre2d"][0] * gfr["e1"] + gfr["centre2d"][1] * gfr["e2"] + gfr["zmid"] * gfr["g"]
    fmov = refmodel.mesh(parts["GR03_moving"])
    ffix = refmodel.mesh(parts["GR03_fixed"])
    # dense surface samples (plus the vertices) of the two fingers, world frame at the as-built pose
    S_mov = np.vstack([sample_mesh(fmov, 40000, SEED + 7), np.asarray(fmov.vertices)])
    S_fix = np.vstack([sample_mesh(ffix, 40000, SEED + 8), np.asarray(ffix.vertices)])

    def gap(V, c, axis, half_len):
        r = V - c
        ax = r @ axis
        rad = np.linalg.norm(r - np.outer(ax, axis), axis=1)
        sel = np.abs(ax) <= half_len
        return float((rad[sel] - BEAKER_R).min()) if sel.any() else None
    closing = {}
    for sgn in (+1, -1):
        Vm = apply(jaw_pose(off + sgn * q6_close) @ M_jaw, S_mov)
        closing["sign %+d" % sgn] = dict(moving_finger_gap_to_56mm_beaker_mm=gap(Vm, c_side, gfr["g"], 17.0),
                                         urdf_gripper_deg=float(np.degrees(off + sgn * q6_close)))
    sign6 = +1 if abs(closing["sign +1"]["moving_finger_gap_to_56mm_beaker_mm"]) < abs(closing["sign -1"]["moving_finger_gap_to_56mm_beaker_mm"]) else -1
    # error of riding on the model's jaw axis instead of the CAD pivot, at close and open
    def cad_pivot_T(angle):       # rotation about the GR-02 bore, same sense as the model joint
        d = G[:3, :3] @ jd_l
        E = np.eye(4)
        E[:3, :3] = Rotation.from_rotvec(d * angle).as_matrix()
        E[:3, 3] = bore_p - E[:3, :3] @ bore_p
        return E
    ride = {}
    for nm, q6 in (("close", q6_close), ("open", q6_open)):
        Vm_model = apply(jaw_pose(off + sign6 * q6) @ M_jaw, fmov.vertices)
        Vm_cad = apply(cad_pivot_T(sign6 * q6), fmov.vertices)
        ride[nm] = dict(moving_finger_max_displacement_vs_cad_pivot_mm=float(np.linalg.norm(Vm_model - Vm_cad, axis=1).max()),
                        moving_finger_gap_to_56mm_beaker_side_grasp_mm=gap(apply(jaw_pose(off + sign6 * q6) @ M_jaw, S_mov), c_side, gfr["g"], 17.0),
                        with_cad_pivot_gap_mm=gap(apply(cad_pivot_T(sign6 * q6), S_mov), c_side, gfr["g"], 17.0))
    fixed_gap = gap(S_fix, c_side, gfr["g"], 17.0)

    def finger_gaps(c, axis, lo, hi):
        """Radial gap (mm, negative = overlap) between the rigid CAD fingers and an ideal 56 mm beaker wall whose axis passes
        through c along `axis` and spans lo..hi along it (as-built frame), with the jaw at the planner's close and open."""
        def g2(V):
            r = V - c
            ax = r @ axis
            rad = np.linalg.norm(r - np.outer(ax, axis), axis=1)
            sel = (ax >= lo) & (ax <= hi)
            return float((rad[sel] - BEAKER_R).min()) if sel.any() else None
        return dict(fixed_finger_mm=g2(S_fix),
                    moving_finger_at_close_mm=g2(apply(jaw_pose(off + sign6 * q6_close) @ M_jaw, S_mov)),
                    moving_finger_at_open_mm=g2(apply(jaw_pose(off + sign6 * q6_open) @ M_jaw, S_mov)),
                    method="minimum over 40 000 surface samples per finger of (distance to the beaker axis - 28 mm), for samples "
                           "inside the beaker's height; fingers rigid as modelled in the CAD; negative = overlap")
    # --- hidden stock jaw (manifest bbox) -> URDF angle of the STOCK jaw at the as-built pose (cross-check only)
    man = json.load(open(REF / "assembly/assembly_manifest.json"))
    stock = None
    for o in man["occurrences"]:
        if o["path"].startswith(ARMS[tag]["prefix"]) and "Moving_Jaw_SO101" in o["path"] and o["bodies"]:
            bb = np.array([o["bodies"][0]["bbox_mm"]["min"], o["bodies"][0]["bbox_mm"]["max"]])
            gj = [g for g, b, mn in arm.geoms if b == "moving_jaw_so101_v1"][0]
            V = np.asarray(arm.geom_mesh(gj).vertices)
            ths = np.radians(np.arange(-10, 100.001, 0.25))
            cs = []
            for th in ths:
                b, gm, _, _ = arm.fk([0, 0, 0, 0, 0, th])
                v = apply(G @ inv(b["gripper"]) @ gm[gj], V)
                cs.append(np.abs(np.array([v.min(axis=0), v.max(axis=0)]) - bb).max())
            k = int(np.argmin(cs))
            stock = dict(urdf_gripper_deg=float(np.degrees(ths[k])), worst_bbox_face_mismatch_mm=float(cs[k]),
                         note="angle at which the model's stock moving-jaw mesh best fills the bounding box that the manifest "
                              "records for the hidden stock jaw (ARM%s-gripper = 0). Not used for the map." % tag)
    def part(inst, M, link):
        return dict(occurrence=inst["path"], rides_on=link,
                    link_from_world_asbuilt=M.tolist(), link_from_occurrence=(M @ inst["T_occ"]).tolist(),
                    note="translations in mm. p_link = link_from_world_asbuilt @ p (p = world-frame BRep of the occurrence as "
                         "exported); link_from_occurrence = link_from_world_asbuilt @ T_occ (pose of the occurrence frame in the link)")
    out = dict(
        mounting=dict(
            definition="pose G of the URDF `gripper` link (reference frame, as-built) at which the custom gripper is taken to be "
                       "mounted: link z on the planner wrist-roll axis, the link's gripper-joint axis parallel to the GR-02 pivot "
                       "bore and at the bore's station along the roll axis. All part transforms and the tool point use G.",
            world_from_gripper_link_asbuilt=G.tolist(),
            chain_fk_at_q_asbuilt_to_mounting_offset_mm=[float(v) for v in d_chain],
            chain_fk_at_q_asbuilt_to_mounting_distance_mm=float(np.linalg.norm(d_chain)),
            chain_fk_at_q_asbuilt_to_mounting_rotation_deg=float(np.degrees(np.linalg.norm(Rotation.from_matrix(Tc[:3, :3].T @ G[:3, :3]).as_rotvec()))),
            servo6_registration_cross_check=cross),
        gr02_pivot_bore=dict(point_mm=bore_p.tolist(), dir=bore_d.tolist(), radius_mm=float(best[2]),
                             distance_to_planner_jaw_axis_mm=float(best[0]), angle_to_planner_jaw_axis_deg=float(best[1])),
        model_jaw_axis_vs_gr02_bore=dict(distance_mm=dist_j, angle_deg=ang_j,
                                         jaw_axis_to_roll_axis_spacing_model_mm=spacing_model,
                                         jaw_axis_to_roll_axis_spacing_cad_mm=spacing_cad,
                                         effect=ride),
        parts=dict(GR01_body=part(parts["GR01"], M_grip, "gripper"),
                   GR03_fixed_finger=part(parts["GR03_fixed"], M_grip, "gripper"),
                   GR02_moving_jaw=part(parts["GR02"], M_jaw, "moving_jaw_so101_v1"),
                   GR03_moving_finger=part(parts["GR03_moving"], M_jaw, "moving_jaw_so101_v1")),
        gripper_joint=dict(
            map="q_urdf_gripper = q_asbuilt_gripper + sign * q6_planner",
            q_asbuilt_gripper_rad=float(off), q_asbuilt_gripper_deg=float(np.degrees(off)), sign=int(sign6),
            offset_source="layout/bench_params.toml [gripper] cad_to_mj_offset_deg (the reference team's modelling convention; "
                          "the stock jaw is hidden in the CAD, so the as-built value of the URDF gripper joint is a gauge choice: "
                          "the moving-jaw part transforms above are computed for this value)",
            planner_open_rad=q6_open, planner_close_rad=q6_close,
            urdf_open_rad=float(off + sign6 * q6_open), urdf_close_rad=float(off + sign6 * q6_close),
            urdf_open_deg=float(np.degrees(off + sign6 * q6_open)), urdf_close_deg=float(np.degrees(off + sign6 * q6_close)),
            urdf_limits_deg=[float(v) for v in np.degrees(arm.limits[5])],
            closing_direction_test=closing, fixed_finger_gap_to_56mm_beaker_side_grasp_mm=fixed_gap,
            hidden_stock_jaw_cross_check=stock))
    return out, G, q5, c_side, finger_gaps


def sign_test(arm: Arm, T_wb, q5, G, tests):
    """All 32 sign combinations of the five arm joints, literal map, MuJoCo FK of the tool point against stations."""
    Gi = inv(G)
    rows = []
    for sg in itertools.product([1, -1], repeat=5):
        sg = np.array(sg, float)
        errs, ax_ok, in_lim = [], [], True
        for t in tests:
            qu = q5 + sg * np.array(t["q"])
            in_lim &= bool(np.all(qu >= arm.limits[:5, 0]) and np.all(qu <= arm.limits[:5, 1]))
            Tg = T_wb @ arm.body_pose(list(qu) + [0.0], "gripper")
            errs.append(float(np.linalg.norm(apply(Tg, apply(Gi, t["point_asbuilt"])) - np.array(t["target"]))))
            ax_ok.append(float((Tg[:3, :3] @ (Gi[:3, :3] @ np.array(t["axis_asbuilt"]))) @ np.array(t["axis_target"])))
        rows.append(dict(sign=[int(v) for v in sg], max_error_mm=max(errs), errors_mm=errs, axis_cos=ax_ok, inside_urdf_limits=in_lim))
    rows.sort(key=lambda r: r["max_error_mm"])
    return rows


def main():
    WORK.mkdir(parents=True, exist_ok=True)
    arm = Arm()
    insts = refmodel.load()
    anim = json.load(open(REF / "layout/anim_paths.json"))
    steps = {s["step"]: s for s in anim["steps"]}
    out = dict(
        units="lengths mm, angles rad unless a key ends in _deg; 4x4 matrices are row-major lists; frames: REFERENCE world "
              "frame (table top Z=0) unless stated. task frame = reference + (-450, -321, 0) mm. MuJoCo itself works in metres.",
        joint_order=JOINTS, model=str(XML.relative_to(XML.parents[3])), arms={})
    from adapter.armlib import Planner, ik_position
    for tag in ARMS:
        cad = cad_for_arm(insts, tag)
        T_wb, q5, scan, reg, info = fit_arm(arm, cad, tag)
        inter, W_reg = interlink_report(arm, reg)
        pax, shift = planner_axes(tag)
        gfr = grip_frame(shift)
        grip, G, q5, c_side, finger_gaps = gripper_block(arm, tag, insts, T_wb, q5, W_reg, pax, gfr, anim)
        rows, links = residual_report(arm, cad, T_wb, q5, reg)
        ax = axes_report(arm, T_wb, q5, tag, insts)
        log(f"[{tag}] q_asbuilt = {np.degrees(q5).round(4)} deg; mounting offset from chain FK {np.round(grip['mounting']['chain_fk_at_q_asbuilt_to_mounting_offset_mm'], 3)} mm")
        for r in rows:
            if r.get("cad"):
                log(f"   {r['body']:10s} {r['mesh']:36s} stl->cad mean {r['stl_to_cad_mm']['mean']:.3f} max {r['stl_to_cad_mm']['max']:.3f} | "
                    f"cad->stl mean {r['cad_to_stl_mm']['mean']:.3f} max {r['cad_to_stl_mm']['max']:.3f} | free: mean {r['free_registration']['stl_to_cad_mean_mm']:.3f} "
                    f"shift {r['free_registration']['chain_to_free_shift_at_centroid_mm']:.3f} mm {np.round(r['free_registration']['chain_to_free_shift_xyz_mm'], 2)} rot {r['free_registration']['chain_to_free_rotation_deg']:.3f} deg")
        for a in ax:
            log(f"   axis {a['joint']:14s} model-vs-planner {a['model_vs_planner']['angle_deg']:.3f} deg {a['model_vs_planner']['planner_point_to_model_axis_mm']:.3f} mm dot {a['model_vs_planner']['dir_dot']:+.4f}")
        for r in inter:
            log(f"   interlink {r['joint']:14s} off-axis {r['off_axis_rotation_deg']:.3f} deg, along axis {r['offset_along_joint_axis_mm']:+.3f} mm, perpendicular {r['offset_perpendicular_to_joint_axis_mm']:.3f} mm")
        # ---------------- planner model + tool points
        role = ARMS[tag]["role"]
        if role == "pourer":
            tool_asbuilt = c_side
            tests = []
            for sn, st, gh in (("P_dev", "rack1_developer", None), ("P_wat", "rack3_warm_water", None), ("P_fun", "scale", None)):
                seg = steps[sn]["anim_paths"][0]
                S = STATIONS[st]
                tests.append(dict(name=f"{sn} pick at {st}", q=seg["qs"][0], point_asbuilt=c_side.tolist(),
                                  target=[S["xy"][0], S["xy"][1], S["bottom_z"] + seg["gh"]],
                                  axis_asbuilt=(gfr["g"] * seg["held"]).tolist(), axis_target=[0, 0, 1.0], station=st))
            tool_note = ("side grasp: planner grasp centre = gp + centre2d(56 mm)[0]*e1 + centre2d[1]*e2 + mean(Z)*g "
                         "(layout/grip_frames.json, layout/gripper_design.json); beaker axis = held * g")
        else:
            seg = [a for a in steps["T1"]["anim_paths"] if a["held"] == "td"][0]
            tests = None
        # rotation sense of the planner axes: tried on the stations below
        def make_planner(senses):
            return Planner([dict(point_mm=a["point_mm"], dir=a["dir"], sense=s) for a, s in zip(pax, list(senses) + [1])])
        if role == "pourer":
            cand = []
            for ps in itertools.product([1, -1], repeat=5):
                pl = make_planner(ps)
                e = [float(np.linalg.norm(apply(pl.T(t["q"]), c_side) - np.array(t["target"]))) for t in tests]
                cand.append((max(e), ps, e))
            cand.sort(key=lambda c: c[0])
            senses = cand[0][1]
            planner_sense_test = dict(best=dict(sense=list(senses), errors_mm=cand[0][2]),
                                      runner_up=dict(sense=list(cand[1][1]), errors_mm=cand[1][2]))
            out["_senses"] = list(senses)
        else:
            senses = out["_senses"]
            planner_sense_test = dict(note="senses determined on arm A (same planner model) and checked here on the transfer stations")
        pl = make_planner(senses)
        for a, s in zip(pax, list(senses) + [1]):
            a["sense"] = int(s)
        if role == "transfer":
            # top-down grasp: one gripper-fixed point must sit on the carousel pick station and on the scale
            S1, S2 = STATIONS["carousel_pick"], STATIONS["scale"]
            Tp, Ts = pl.T(seg["qs"][0]), pl.T(seg["qs"][-1])
            st1 = np.array([S1["xy"][0], S1["xy"][1], S1["bottom_z"] + seg["gh"]])
            st2 = np.array([S2["xy"][0], S2["xy"][1], S2["bottom_z"] + seg["gh"]])
            Amat = np.vstack([Tp[:3, :3], Ts[:3, :3]])
            bvec = np.concatenate([st1 - Tp[:3, 3], st2 - Ts[:3, 3]])
            X = np.linalg.lstsq(Amat, bvec, rcond=None)[0]
            fit_coords = [float((X - gfr["gp"]) @ gfr[k]) for k in ("e1", "e2", "g")]
            e1c = round(fit_coords[0], 1)
            tool_asbuilt = gfr["gp"] + e1c * gfr["e1"] + gfr["centre2d"][1] * gfr["e2"] + gfr["zmid"] * gfr["g"]
            axis_td = Tp[:3, :3].T @ np.array([0, 0, 1.0])          # beaker up-axis (as-built frame)
            tests = [dict(name="T1 pick at carousel_pick", q=seg["qs"][0], point_asbuilt=tool_asbuilt.tolist(), target=st1.tolist(),
                          axis_asbuilt=axis_td.tolist(), axis_target=[0, 0, 1.0], station="carousel_pick"),
                     dict(name="T1 place at scale", q=seg["qs"][-1], point_asbuilt=tool_asbuilt.tolist(), target=st2.tolist(),
                          axis_asbuilt=axis_td.tolist(), axis_target=[0, 0, 1.0], station="scale")]
            tool_note = ("top-down grasp: the planner's grasp point is not in the bundle. It was solved from the recorded T1 pick and "
                         "place poses (one gripper-fixed point on both stations at Z = beaker bottom + gh): least squares gives "
                         "(e1, e2, g) = (%.3f, %.3f, %.3f) mm from gp; adopted (e1 = %.1f, e2 = centre2d[1] = %.3f, g = mean(Z) = %.1f). "
                         "Beaker axis = world vertical at the pick pose." % (*fit_coords, e1c, gfr["centre2d"][1], gfr["zmid"]))
        # ---------------- rigid finger gaps for the grasps this arm makes
        if role == "pourer":
            grip["finger_gap_at_grasp"] = {
                "side grasp, grip height 40 (rack)": finger_gaps(c_side, gfr["g"] * -1.0, -40.0, BEAKER_H - 40.0),
                "side grasp, grip height 30 (scale)": finger_gaps(c_side, gfr["g"] * -1.0, -30.0, BEAKER_H - 30.0)}
        else:
            grip["finger_gap_at_grasp"] = {
                "top-down grasp, grip height 30": finger_gaps(tool_asbuilt, axis_td, -seg["gh"], BEAKER_H - seg["gh"])}
        # ---------------- sign test of the literal map (MuJoCo FK)
        st_rows = sign_test(arm, T_wb, q5, G, tests)
        log(f"[{tag}] literal-map sign test: best {st_rows[0]['sign']} max {st_rows[0]['max_error_mm']:.2f} mm, runner-up {st_rows[1]['sign']} max {st_rows[1]['max_error_mm']:.2f} mm")
        sign5 = st_rows[0]["sign"]
        sign6 = grip["gripper_joint"]["sign"]
        q_asbuilt = np.concatenate([q5, [grip["gripper_joint"]["q_asbuilt_gripper_rad"]]])
        # ---------------- station validation: planner reconstruction, literal map, corrected (position IK)
        p_loc = apply(inv(G), tool_asbuilt)
        val = []
        for t in tests:
            tgt_planner = apply(pl.T(t["q"]), np.array(t["point_asbuilt"]))
            seed = q5 + np.array(sign5) * np.array(t["q"])
            Tg = T_wb @ arm.body_pose(list(seed) + [0.0], "gripper")
            p_lit = apply(Tg, p_loc)
            qc, res = ik_position(arm, T_wb, p_loc, seed, tgt_planner)
            Tg2 = T_wb @ arm.body_pose(list(qc) + [0.0], "gripper")
            a_loc = inv(G)[:3, :3] @ np.array(t["axis_asbuilt"])
            a_pl = pl.T(t["q"])[:3, :3] @ np.array(t["axis_asbuilt"])
            ang = lambda a, b: float(np.degrees(np.arccos(np.clip(a @ b, -1, 1))))
            val.append(dict(
                waypoint=t["name"], station_xyz_mm=t["target"],
                planner_reconstruction=dict(tool_xyz_mm=tgt_planner.tolist(), error_xyz_mm=(tgt_planner - np.array(t["target"])).tolist(),
                                            error_mm=float(np.linalg.norm(tgt_planner - np.array(t["target"]))),
                                            beaker_axis_from_vertical_deg=ang(a_pl, np.array([0, 0, 1.0]))),
                literal_map=dict(tool_xyz_mm=p_lit.tolist(), error_xyz_mm=(p_lit - np.array(t["target"])).tolist(),
                                 error_mm=float(np.linalg.norm(p_lit - np.array(t["target"]))),
                                 beaker_axis_from_vertical_deg=ang(Tg[:3, :3] @ a_loc, np.array([0, 0, 1.0]))),
                corrected=dict(tool_xyz_mm=apply(Tg2, p_loc).tolist(), error_xyz_mm=(apply(Tg2, p_loc) - np.array(t["target"])).tolist(),
                               error_mm=float(np.linalg.norm(apply(Tg2, p_loc) - np.array(t["target"]))),
                               beaker_axis_from_vertical_deg=ang(Tg2[:3, :3] @ a_loc, np.array([0, 0, 1.0])),
                               joint_correction_deg=[float(v) for v in np.degrees(qc - seed)])))
            log(f"   {t['name']:28s} planner {val[-1]['planner_reconstruction']['error_mm']:.2f} mm | literal map {val[-1]['literal_map']['error_mm']:.2f} mm | corrected {val[-1]['corrected']['error_mm']:.2f} mm, dq {np.round(val[-1]['corrected']['joint_correction_deg'], 2)} deg")
        # ---------------- recorded limit margins as a cross-check of the offsets
        marg = []
        lim5 = np.degrees(arm.limits[:5])
        for sn, key, widx in ((("T1", "pick", 0), ("T1", "place", -1)) if role == "transfer" else (("P_dev", "pick", 0), ("P_fun", "pick", 0), ("P_wat", "pick", 0))):
            rec = steps[sn].get(key)
            if not rec:
                continue
            seg_h = [a for a in steps[sn]["anim_paths"] if a["held"] is not None][0]
            qp = np.array(seg_h["qs"][widx])
            j = {"wr_flex": 3, "elbow": 2, "shoulder": 1, "pan": 0, "wr_roll": 4}[rec[1]]
            qu = np.degrees(q5 + np.array(sign5) * qp)
            m_mine = float(min(qu[j] - (lim5[j, 0] + 5), (lim5[j, 1] - 5) - qu[j]))
            marg.append(dict(step=sn, waypoint=key, joint=JOINTS[j], recorded_margin_deg=float(rec[0]), planner_angle_deg=float(np.degrees(qp[j])),
                             literal_map_urdf_angle_deg=float(qu[j]), margin_to_urdf_minus_5deg_with_literal_map_deg=m_mine,
                             difference_deg=float(m_mine - rec[0])))
        out["arms"][tag] = dict(
            role=role, cad_root=ARMS[tag]["prefix"].rstrip("+"),
            world_from_base=T_wb.tolist(),
            task_world_from_base=(np.block([[np.eye(3), TASK_FROM_REF.reshape(3, 1)], [np.zeros((1, 3)), np.ones((1, 1))]]) @ T_wb).tolist(),
            base_fit=dict(method="free 6-DoF registration of the base moulding mesh base_so101_v2 onto CAD 'Base_SO101 v12' (the part bolted to "
                                 "the rails); base body frame = MJCF `base` body = model root",
                          base_link_printed_parts_point_rms_mm=info["base_rms_mm"],
                          yaw_deg=float(np.degrees(np.arctan2(T_wb[1, 0], T_wb[0, 0]))),
                          tilt_from_vertical_deg=float(np.degrees(np.arccos(np.clip(T_wb[2, 2], -1, 1)))),
                          pan_axis_xy_mm=[float(v) for v in apply(T_wb, arm.fk([0] * 6)[2][0])[:2]]),
            q_asbuilt_rad=[float(v) for v in q_asbuilt], q_asbuilt_deg=[float(v) for v in np.degrees(q_asbuilt)],
            q_asbuilt_source=["rotation of the CAD child link about the model joint axis relative to its CAD parent (registered printed parts)"] * 4 + ["roll angle of the gripper mounting pose (see gripper.mounting)",
                                                                              "convention (see gripper.gripper_joint)"],
            links_1_to_4_printed_parts_point_rms_mm=info["links_rms_mm"],
            coarse_start=scan,
            rejected_11_parameter_fit=info["rejected_11_parameter_fit"],
            planner_to_urdf=dict(formula="q_urdf[i] = offset[i] + sign[i] * q_planner[i]  (offset = q_asbuilt)",
                                 sign=[int(v) for v in sign5] + [int(sign6)], offset_rad=[float(v) for v in q_asbuilt],
                                 sign_test_best=st_rows[0], sign_test_runner_up=st_rows[1],
                                 note="LITERAL map. It does not put the tool where the planner does (see station_validation and "
                                      "model_vs_cad): the public model's wrist-roll axis is ~7.4 mm lateral of the CAD/planner one."),
            residuals_per_link_mm=links, residuals_per_mesh=rows,
            model_vs_cad=dict(interlink=inter, joint_axes=ax),
            planner_model=dict(
                kind="reconstruction: product of rotations about the as-built joint axes, pan first",
                source="AXES_A in assembly/_source/arm_axes.py (quoted there from software/tools/planner/kin_model.py, which is not in "
                       "the bundle), shifted by pan_xy - (330.0, 525.7); pan_xy as in arm_axes.py / arm_axes_B.py",
                pan_xy_mm=list(ARMS[tag]["pan_xy"]), axes=pax,
                sense_note="rotation by sense * q about dir (right-handed)", sense_test=planner_sense_test),
            tool=dict(point_asbuilt_world_mm=tool_asbuilt.tolist(), point_in_gripper_link_mm=p_loc.tolist(),
                      beaker_up_axis_asbuilt_world={t["name"]: t["axis_asbuilt"] for t in tests},
                      grip_frame=dict(gp=gfr["gp"].tolist(), e1=gfr["e1"].tolist(), e2=gfr["e2"].tolist(), g=gfr["g"].tolist()),
                      note=tool_note),
            gripper=grip,
            station_validation=val,
            recorded_margin_cross_check=marg)
    out.pop("_senses")
    json.dump(out, open(WORK / "arm_fit.json", "w"), indent=1)
    log("wrote", WORK / "arm_fit.json")


if __name__ == "__main__":
    main()
