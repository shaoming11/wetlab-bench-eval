"""Convert the reference's recorded arm paths (layout/anim_paths.json) into timed URDF joint trajectories.

Run:  cd <repo> && .venv/bin/python -m adapter.ref_trajectories      (needs work/arm/arm_fit.json)
Writes
  work/arm/trajectories/<step>_<arm>.csv               CORRECTED set (tool point follows the planner's tool path)
  work/arm/trajectories_literal_map/<step>_<arm>.csv   LITERAL set   (q_urdf = q_asbuilt + sign * q_planner, nothing else)
  work/arm/process.json, work/arm/REPORT.md
Both sets share every segment duration, so process.json serves both.

CSV: header t,q1,q2,q3,q4,q5,q6; t in s restarting at 0 in every step file, exactly i/100; URDF joint order; rad.
"""
from __future__ import annotations
import os
for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ.setdefault(_v, "1")          # small-array numerics: BLAS threads only add contention
import csv
import json
import tomllib
import numpy as np
from scipy.interpolate import CubicSpline

from adapter.armlib import (Arm, Planner, ik_position, apply, inv, JOINTS, REF, WORK, TASK_FROM_REF, load_fit)

HZ = 100
DT = 1.0 / HZ
# task limits and the targets used for timing (finite differences of the 100 Hz samples)
LIMIT = dict(v=4.5, a=15.0, j=300.0)
TARGET = dict(v=2.0, a=6.0, j=60.0)          # rad/s, rad/s^2, rad/s^3  (>= 55 % margin on every limit)
T_MIN = 0.80                                  # s, shortest arm segment
T_GRIP = 0.60                                 # s, gripper open/close ramp (arm still)
T_SETTLE = 0.30                               # s, hold after a grasp / before and after mechanism moves
T_POUR_DWELL = 2.0                            # s, hold at the end of the pour tilt (assumption)
RAMP_FRACTION = 0.5                           # part of an approach/retreat path (from park) over which the tool correction is blended in
CLEAR_MM = 20.0                               # s7: "clear of the funnel" threshold for the stage move (assumption)
CORNER_DEG = 20.0                             # joint-space direction change at which a path is split (arm stops there)
BEAKER_H, BEAKER_R = 74.0, 28.0
# Scale pours (developer -> P1, warm water -> P2): the recorded paths let the pouring lip drift from 8 / 14 mm to 32 / 34 mm off the
# receiver's axis (opening radius 28) between 55 and 105 deg of tilt; the planner accepted them on where the stream lands, not on the
# lip. The task requires the lip over the opening for the whole pour, so the held beaker is moved horizontally along the pour path:
# the lip's distance from the receiver axis is kept at the first pour waypoint and its growth is scaled so that it ends at
# LIP_END_MM. Height, tilt and the tilt-in before the pour are untouched (the shift is zero at the first pour waypoint).
SCALE_POURS = ("P_dev", "P_wat")
LIP_END_MM = 20.0
ROLE_TAG = {"pourer": "A", "transfer": "B"}
STEPS = ["s1", "s2", "s3", "s4", "s5", "s6", "s7", "s8"]


def smooth7(tau):
    """0 -> 1 with zero velocity, acceleration and jerk at both ends."""
    return 35 * tau ** 4 - 84 * tau ** 5 + 70 * tau ** 6 - 20 * tau ** 7


def fd_max(Q):
    """max |v|, |a|, |jerk| per joint from sample-to-sample finite differences."""
    v = np.diff(Q, axis=0) / DT
    a = np.diff(Q, n=2, axis=0) / DT ** 2
    j = np.diff(Q, n=3, axis=0) / DT ** 3
    z = np.zeros(Q.shape[1])
    return (np.abs(v).max(axis=0) if len(v) else z, np.abs(a).max(axis=0) if len(a) else z,
            np.abs(j).max(axis=0) if len(j) else z)


# ----------------------------------------------------------------------------------------------------------------
# geometric paths
# ----------------------------------------------------------------------------------------------------------------
class Path:
    """C2 cubic spline through joint waypoints, parametrised by cumulative joint-space chord length."""

    def __init__(self, W):
        W = np.asarray(W, float)
        d = np.linalg.norm(np.diff(W, axis=0), axis=1)
        keep = np.concatenate([[True], d > 1e-9])
        self.W = W[keep]
        self.u = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(self.W, axis=0), axis=1))])
        self.L = float(self.u[-1])
        self.static = len(self.W) < 2 or self.L < 1e-9
        if not self.static:
            self.cs = CubicSpline(self.u, self.W, bc_type="natural") if len(self.W) > 2 else None

    def at(self, s):
        """s in [0, 1]."""
        s = np.atleast_1d(s)
        if self.static:
            return np.repeat(self.W[:1], len(s), axis=0)
        if self.cs is None:
            return self.W[0] + np.outer(s, self.W[1] - self.W[0])
        return self.cs(s * self.L)

    def polyline(self, s):
        s = np.atleast_1d(s)
        if self.static:
            return np.repeat(self.W[:1], len(s), axis=0)
        return np.column_stack([np.interp(s * self.L, self.u, self.W[:, k]) for k in range(self.W.shape[1])])

    def sample(self, n):
        """n intervals -> n+1 samples with the 7th-order time law."""
        return self.at(smooth7(np.linspace(0.0, 1.0, n + 1)))


def duration_for(path: Path, fixed=None):
    """Number of 100 Hz intervals so that the finite differences stay inside TARGET."""
    if path.static:
        return 0
    n = max(int(round((fixed or T_MIN) * HZ)), 8)
    for _ in range(60):
        v, a, j = fd_max(path.sample(n))
        k = max(v.max() / TARGET["v"], np.sqrt(a.max() / TARGET["a"]), np.cbrt(j.max() / TARGET["j"]))
        if k <= 1.0:
            return n
        n = int(np.ceil(n * max(k, 1.01)))
    raise RuntimeError("timing did not converge")


def split_at_corners(W):
    """Indices at which the joint-space polyline turns by more than CORNER_DEG (the arm stops there)."""
    W = np.asarray(W, float)
    cuts = [0]
    for i in range(1, len(W) - 1):
        a, b = W[i] - W[i - 1], W[i + 1] - W[i]
        na, nb = np.linalg.norm(a), np.linalg.norm(b)
        if na < 1e-9 or nb < 1e-9:
            continue
        if np.degrees(np.arccos(np.clip(a @ b / (na * nb), -1, 1))) > CORNER_DEG:
            cuts.append(i)
    cuts.append(len(W) - 1)
    return cuts


# ----------------------------------------------------------------------------------------------------------------
# reference data -> URDF waypoints
# ----------------------------------------------------------------------------------------------------------------
class ArmRef:
    def __init__(self, arm: Arm, fit, role):
        self.arm, self.role = arm, role
        self.tag = ROLE_TAG[role]
        f = fit["arms"][self.tag]
        self.f = f
        self.T_wb = np.array(f["world_from_base"])
        self.q0 = np.array(f["q_asbuilt_rad"])
        self.sign = np.array(f["planner_to_urdf"]["sign"], float)
        self.planner = Planner(f["planner_model"]["axes"])
        self.tool_w = np.array(f["tool"]["point_asbuilt_world_mm"])
        self.tool_l = np.array(f["tool"]["point_in_gripper_link_mm"])
        self.G = np.array(f["gripper"]["mounting"]["world_from_gripper_link_asbuilt"])
        self.g = np.array(f["tool"]["grip_frame"]["g"])
        self.td_axis = np.array(list(f["tool"]["beaker_up_axis_asbuilt_world"].values())[0])
        self.limits = arm.limits

    def urdf6(self, q5, q6):
        return self.q0 + self.sign * np.concatenate([np.asarray(q5, float), [q6]])

    def tool_fk(self, qu):
        Tg = self.T_wb @ self.arm.body_pose(list(qu[:5]) + [0.0], "gripper")
        return apply(Tg, self.tool_l), Tg

    def convert(self, qs, q6, blend, shift=None):
        """planner waypoints -> (literal, corrected) URDF waypoints (n x 6) + per-waypoint diagnostics.
        blend: None (full correction), 'from_park' or 'to_park' (correction blended over the park end of the path).
        shift: optional n x 3 offsets (mm) added to the planner's tool point before the correction (scale-pour lip shift)."""
        qs = np.asarray(qs, float)
        shift = np.zeros((len(qs), 3)) if shift is None else np.asarray(shift, float)
        lit = np.array([self.urdf6(q, q6) for q in qs])
        n = len(qs)
        if blend is None:
            w = np.ones(n)
        else:
            u = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(lit[:, :5], axis=0), axis=1))])
            u = u / u[-1]
            if blend == "to_park":
                u = 1.0 - u
            x = np.clip(u / RAMP_FRACTION, 0, 1)
            w = x * x * (3 - 2 * x)
        cor = lit.copy()
        diag = []
        for i, q in enumerate(qs):
            tgt = apply(self.planner.T(q), self.tool_w)
            p_lit, _ = self.tool_fk(lit[i])
            qik, _ = ik_position(self.arm, self.T_wb, self.tool_l, lit[i, :5], tgt + shift[i])
            cor[i, :5] = lit[i, :5] + w[i] * (qik - lit[i, :5])
            p_cor, Tg = self.tool_fk(cor[i])
            diag.append(dict(w=float(w[i]), target=tgt, shift=shift[i].copy(), lit_err=float(np.linalg.norm(p_lit - tgt)),
                             cor_err=float(np.linalg.norm(p_cor - (tgt + shift[i]))), dq=cor[i, :5] - lit[i, :5], Tg=Tg,
                             Tpl=self.planner.T(q)))
        return lit, cor, diag


def chain_paths(step, park):
    """Order the anim paths of one recorded motion by matching end points, starting from park."""
    left = list(step["anim_paths"])
    out, cur = [], np.asarray(park, float)
    while left:
        nxt = [p for p in left if np.allclose(p["qs"][0], cur, atol=1e-9)]
        if len(nxt) != 1:
            break
        out.append(nxt[0])
        left.remove(nxt[0])
        cur = np.asarray(nxt[0]["qs"][-1], float)
    return out, left


# ----------------------------------------------------------------------------------------------------------------
def main():
    fit = load_fit()
    anim = json.load(open(REF / "layout/anim_paths.json"))
    bp = tomllib.load(open(REF / "layout/bench_params.toml", "rb"))
    rec = {s["step"]: s for s in anim["steps"]}
    arm = Arm()
    A = {role: ArmRef(arm, fit, role) for role in ROLE_TAG}
    q6_open = {r: float(anim["open"][A[r].tag]) for r in A}
    q6_close = {r: float(anim["close"][A[r].tag]) for r in A}
    park = {r: np.array(anim["park"][A[r].tag], float) for r in A}

    st_ref = {
        "carousel_pick": [807.9 + 84.0 * np.cos(np.radians(220.6)), 523.5 + 84.0 * np.sin(np.radians(220.6)), 61.7],
        "scale": [620.0, 406.7, 63.7],
        "rack1_developer": [192.3, 394.6, 60.2],
        "rack3_warm_water": [108.5, 574.4, 60.2],
    }
    funnel = dict(axis_xy=[450.0, 282.0], rim_z=233.0, rim_r=51.0)
    stage_travel = float(bp["stage"]["expected_travel_mm"])

    # ---------------- the five recorded motions as ordered segment lists -------------------------------------
    # each segment: dict(name, role, qs (planner), q6, kind, recorded(bool), source)
    def motion(name):
        s = rec[name]
        role = "pourer" if s["arm"] == "A" else "transfer"
        ordered, left = chain_paths(s, park[role])
        if role == "transfer":
            # approach, held carry, retreat
            if len(ordered) != 3 or left:
                raise RuntimeError(f"{name}: unexpected path chain")
            labels = ["approach", "carry", "retreat"]
        else:
            if len(ordered) != 4 or left:
                raise RuntimeError(f"{name}: unexpected path chain")
            labels = ["approach", "carry", "tilt_in", "pour"]
        segs = []
        for lab, p in zip(labels, ordered):
            idx = s["anim_paths"].index(p)
            held = p["held"] is not None
            if held != (lab not in ("approach", "retreat")):
                raise RuntimeError(f"{name}: held flag does not fit the chain order")
            qs = np.array(p["qs"], float)
            keep = np.concatenate([[True], np.linalg.norm(np.diff(qs, axis=0), axis=1) > 1e-9])     # repeated waypoints
            segs.append(dict(name=f"{name}.{lab}", role=role, qs=qs[keep], n_recorded=int(len(qs)), q6=float(p["q6"]), label=lab,
                             held=p["held"], gh=float(p["gh"]), source=f"anim_paths.json steps[{name}].anim_paths[{idx}]",
                             recorded=True))
        return role, segs

    M = {n: motion(n) for n in rec}

    def rev(seg, new_label):
        r = dict(seg)
        r["qs"] = seg["qs"][::-1].copy()
        r["name"] = seg["name"].rsplit(".", 1)[0] + "." + new_label
        r["label"] = new_label
        r["recorded"] = False
        r["source"] = "built: reverse of " + seg["source"]
        return r

    # ---------------- convert + time every distinct segment once (cache by name) -----------------------------
    cache = {}
    seg_stats = {}

    def scale_pour_shift(seg, R):
        """Horizontal tool-point offsets (n x 3, mm) that keep the lip of a scale pour inside the receiver (see LIP_END_MM); None for
        every other segment. Computed on the planner's poses, in pour order, so `untilt` gets the same offsets reversed."""
        if seg["label"] not in ("pour", "untilt") or seg["name"].split(".")[0] not in SCALE_POURS:
            return None
        qs = seg["qs"] if seg["label"] == "pour" else seg["qs"][::-1]
        axis = R.td_axis if seg["held"] == "td" else R.g * float(seg["held"])
        rc = np.array(st_ref["scale"][:2])
        off = []
        for q in qs:
            Tpl = R.planner.T(q)
            a = Tpl[:3, :3] @ axis
            dn = np.array([0, 0, -1.0])
            dp = dn - (dn @ a) * a
            lip_pt = apply(Tpl, R.tool_w) + a * (BEAKER_H - seg["gh"]) + BEAKER_R * dp / np.linalg.norm(dp)
            off.append(lip_pt[:2] - rc)
        off = np.array(off)
        o = np.linalg.norm(off, axis=1)
        if o.max() <= LIP_END_MM:
            return None
        if not o[0] < LIP_END_MM:
            raise RuntimeError(f"{seg['name']}: the lip starts {o[0]:.1f} mm off the receiver axis, beyond LIP_END_MM")
        o_new = o[0] + (LIP_END_MM - o[0]) / (o.max() - o[0]) * (o - o[0])
        shift = np.zeros((len(qs), 3))
        shift[:, :2] = off / o[:, None] * (o_new - o)[:, None]
        return shift if seg["label"] == "pour" else shift[::-1].copy()

    def prepare(seg):
        if seg["name"] in cache:
            return cache[seg["name"]]
        R = A[seg["role"]]
        blend = {"approach": "from_park", "retreat": "to_park", "return_to_park": "to_park"}.get(seg["label"])
        lit, cor, diag = R.convert(seg["qs"], seg["q6"], blend, scale_pour_shift(seg, R))
        cuts = split_at_corners(lit[:, :5])
        pieces = []
        for a, b in zip(cuts[:-1], cuts[1:]):
            pl, pc = Path(lit[a:b + 1]), Path(cor[a:b + 1])
            fixed = None
            if seg["label"] in ("pour", "untilt"):
                fixed = (b - a) / (len(lit) - 1) * POUR_S
            n = max(duration_for(pl, fixed), duration_for(pc, fixed))
            pieces.append(dict(lit=pl, cor=pc, n=n, i0=a, i1=b))
        # diagnostics on the corrected set
        held_axis = None
        if seg["held"] is not None:
            held_axis = R.td_axis if seg["held"] == "td" else R.g * float(seg["held"])
        ax_err, lip_err, lip_info = [], [], []
        for d in diag:
            if held_axis is None:
                continue
            a_pl = d["Tpl"][:3, :3] @ held_axis
            a_mj = d["Tg"][:3, :3] @ (R.G[:3, :3].T @ held_axis)
            ax_err.append(float(np.degrees(np.arccos(np.clip(a_pl @ a_mj, -1, 1)))))

            tilted = np.linalg.norm(np.cross(a_pl, [0, 0, 1.0])) > np.sin(np.radians(5.0))       # decided on the planner pose

            def lip(c, a):
                top = c + a * (BEAKER_H - seg["gh"])
                dn = np.array([0, 0, -1.0])
                dp = dn - (dn @ a) * a
                nrm = np.linalg.norm(dp)
                return top + BEAKER_R * dp / nrm if (tilted and nrm > 1e-9) else top               # upright: rim centre
            c_mj = apply(d["Tg"], R.tool_l)
            l_pl, l_mj = lip(d["target"], a_pl), lip(c_mj, a_mj)
            lip_err.append(float(np.linalg.norm(l_pl + d["shift"] - l_mj)))            # against the intended lip (planner + scale-pour shift)
            lip_info.append((l_pl, l_mj, float(np.degrees(np.arccos(np.clip(a_pl[2], -1, 1)))), float(np.degrees(np.arccos(np.clip(a_mj[2], -1, 1))))))
        # spline deviation from the planner polyline (joint space and tool point), corrected set
        dev_q, dev_tool = 0.0, 0.0
        for pc in pieces:
            s = np.linspace(0, 1, 60)
            qa, qb = pc["cor"].at(s), pc["cor"].polyline(s)
            dev_q = max(dev_q, float(np.abs(qa - qb).max()))
            for x, y in zip(qa, qb):
                dev_tool = max(dev_tool, float(np.linalg.norm(R.tool_fk(x)[0] - R.tool_fk(y)[0])))
        st = dict(
            role=seg["role"], recorded=seg["recorded"], source=seg["source"], waypoints=int(len(lit)),
            waypoints_in_file=int(seg.get("n_recorded", len(lit))),
            corner_stops=int(len(cuts) - 2), duration_s=float(sum(p["n"] for p in pieces) * DT),
            correction_blend=blend or "full",
            literal_tool_error_mm=dict(first=diag[0]["lit_err"], last=diag[-1]["lit_err"], max=max(d["lit_err"] for d in diag)),
            corrected_tool_error_mm=dict(first=diag[0]["cor_err"], last=diag[-1]["cor_err"], max=max(d["cor_err"] for d in diag)),
            correction_max_abs_deg=[float(v) for v in np.degrees(np.abs(np.array([d["dq"] for d in diag])).max(axis=0))],
            correction_first_deg=[float(v) for v in np.degrees(diag[0]["dq"])],
            correction_last_deg=[float(v) for v in np.degrees(diag[-1]["dq"])],
            beaker_axis_error_max_deg=max(ax_err) if ax_err else None,
            lip_error_max_mm=max(lip_err) if lip_err else None,
            lip_error_note="lowest rim point of the held beaker (rim centre while the planner tilt is under 5 deg): planner (plus the scale-pour "
                           "lip shift where one applies) vs corrected",
            scale_pour_lip_shift_max_mm=float(max(np.linalg.norm(d["shift"]) for d in diag)),
            spline_vs_polyline_max_joint_deg=float(np.degrees(dev_q)), spline_vs_polyline_max_tool_mm=dev_tool,
            corrected_inside_urdf_limits=bool(np.all(cor >= R.limits[:, 0]) and np.all(cor <= R.limits[:, 1])),
            literal_inside_urdf_limits=bool(np.all(lit >= R.limits[:, 0]) and np.all(lit <= R.limits[:, 1])))
        if seg["label"] == "pour":
            rc = np.array(funnel["axis_xy"] + [funnel["rim_z"]]) if seg["name"].startswith("P_fun") else np.array([620.0, 406.7, 63.7 + BEAKER_H])
            st["pour_lip"] = dict(
                receiver="funnel" if seg["name"].startswith("P_fun") else "beaker on the scale", receiver_axis_xy_rim_z_mm=rc.tolist(),
                receiver_opening_radius_mm=funnel["rim_r"] if seg["name"].startswith("P_fun") else BEAKER_R,
                waypoints=[dict(index=i, planner_tilt_deg=li[2], corrected_tilt_deg=li[3],
                                planner_lip_above_rim_mm=float(li[0][2] - rc[2]), corrected_lip_above_rim_mm=float(li[1][2] - rc[2]),
                                planner_lip_offset_from_axis_mm=float(np.linalg.norm(li[0][:2] - rc[:2])),
                                corrected_lip_offset_from_axis_mm=float(np.linalg.norm(li[1][:2] - rc[:2])))
                           for i, li in ((0, lip_info[0]), (len(lip_info) - 1, lip_info[-1]))],
                lip_leaves_opening=dict(
                    planner_tilt_deg=next((li[2] for li in lip_info if np.linalg.norm(li[0][:2] - rc[:2]) > (funnel["rim_r"] if seg["name"].startswith("P_fun") else BEAKER_R)), None),
                    corrected_tilt_deg=next((li[3] for li in lip_info if np.linalg.norm(li[1][:2] - rc[:2]) > (funnel["rim_r"] if seg["name"].startswith("P_fun") else BEAKER_R)), None),
                    recorded_lip_offset_range_mm=rec[seg["name"].split(".")[0]].get("lip_offset_range"),
                    recorded_landing_offset_mm=rec[seg["name"].split(".")[0]].get("landing_offset_mm"),
                    note="first recorded pour waypoint (2 deg tilt steps) at which the lowest rim point of the held beaker is farther from the "
                         "receiver axis than the opening radius; None = stays inside. The planner accepted the pours on the stream landing "
                         "offset, not on the lip position. The corrected set moves the beaker on the two scale pours so that the lip ends "
                         f"{LIP_END_MM:g} mm from the receiver axis (LIP_END_MM)."),
                max_lip_offset_from_axis_mm=dict(planner=float(max(np.linalg.norm(li[0][:2] - rc[:2]) for li in lip_info)),
                                                 corrected=float(max(np.linalg.norm(li[1][:2] - rc[:2]) for li in lip_info))))
        cache[seg["name"]] = dict(seg=seg, lit=lit, cor=cor, diag=diag, pieces=pieces, lip_info=lip_info)
        seg_stats[seg["name"]] = st
        return cache[seg["name"]]

    POUR_S = (105.0 - 55.0) / float(bp["pour"]["max_rate_deg_s"])        # recorded pour segment: tilt 55 -> 105 deg

    # ---------------- step programs ---------------------------------------------------------------------------
    # item kinds: ("seg", seg) | ("grip", role, "close"/"open") | ("hold", seconds, label) | ("event", dict) | ("mech", dict, seconds)
    def transfer_motion(name, obj, src, dst, with_retreat=True):
        role, (ap, ca, re) = M[name]
        items = [("seg", ap), ("grip", role, "close"), ("event", dict(type="grasp", arm=role, object=obj, station=src, grasp="top-down")),
                 ("hold", T_SETTLE, "settle"), ("seg", ca), ("event", dict(type="release", arm=role, object=obj, station=dst)),
                 ("grip", role, "open"), ("hold", T_SETTLE, "settle")]
        if with_retreat:
            items.append(("seg", re))
        return items, re

    def pour_motion(name, obj, src, target, stage_hold=False):
        role, (ap, ca, ti, po) = M[name]
        back = rev(ca, "carry_back")
        items = [("seg", ap), ("grip", role, "close"), ("event", dict(type="grasp", arm=role, object=obj, station=src, grasp="side")),
                 ("hold", T_SETTLE, "settle"), ("seg", ca), ("seg", ti),
                 ("event", dict(type="pour_start", arm=role, object=obj, target=target)), ("seg", po),
                 ("hold", T_POUR_DWELL, "pour dwell"), ("event", dict(type="pour_end", arm=role, object=obj, target=target)),
                 ("seg", rev(po, "untilt")), ("seg", rev(ti, "tilt_back"))]
        if stage_hold:
            k = stage_clear_index(back)
            b1, b2 = dict(back), dict(back)
            b1["qs"], b1["name"] = back["qs"][:k + 1], back["name"] + "_to_hold"
            b2["qs"], b2["name"] = back["qs"][k:], back["name"] + "_from_hold"
            b1["source"] = back["source"] + f" (waypoints 0..{k})"
            b2["source"] = back["source"] + f" (waypoints {k}..{len(back['qs']) - 1})"
            items += [("seg", b1), ("hold", T_SETTLE, "arm still before stage move"),
                      ("mech", dict(mechanism="stage", **{"from": "WORK", "to": "ERUPT"}, travel_mm=stage_travel,
                                    direction="-Y (reference frame)"), float(bp["stage"]["move_s"])),
                      ("hold", T_SETTLE, "arm still after stage move"), ("seg", b2)]
        else:
            items.append(("seg", back))
        items += [("event", dict(type="release", arm=role, object=obj, station=src)), ("grip", role, "open"),
                  ("hold", T_SETTLE, "settle"), ("seg", rev(ap, "return_to_park"))]
        return items

    stage_clear = {}

    def stage_clear_index(back):
        """First waypoint of the reversed carry at which the gripper tool point and the held beaker are at least CLEAR_MM
        from the volume swept by the funnel rim while the stage moves WORK -> ERUPT (-Y by the stage travel)."""
        R = A["pourer"]
        _, cor, diag = R.convert(back["qs"], back["q6"], None)
        # beaker surface points in the gripper link (side grasp: axis = held * g through the tool point)
        a_l = R.G[:3, :3].T @ (R.g * float(back["held"]))
        ref = np.cross(a_l, [1.0, 0, 0])
        if np.linalg.norm(ref) < 0.3:
            ref = np.cross(a_l, [0, 1.0, 0])
        e1 = ref / np.linalg.norm(ref)
        e2 = np.cross(a_l, e1)
        pts = []
        for h in np.linspace(-back["gh"], BEAKER_H - back["gh"], 9):
            for ang in np.linspace(0, 2 * np.pi, 24, endpoint=False):
                pts.append(R.tool_l + a_l * h + BEAKER_R * (np.cos(ang) * e1 + np.sin(ang) * e2))
        pts = np.array(pts)
        p0 = np.array(funnel["axis_xy"])
        p1 = p0 + np.array([0.0, -stage_travel])
        out = []
        for d in diag:
            P = apply(d["Tg"], pts)
            t = np.clip(((P[:, :2] - p0) @ (p1 - p0)) / ((p1 - p0) @ (p1 - p0)), 0, 1)
            dh = np.maximum(0.0, np.linalg.norm(P[:, :2] - (p0 + np.outer(t, p1 - p0)), axis=1) - funnel["rim_r"])
            dv = np.maximum(0.0, P[:, 2] - funnel["rim_z"])
            out.append(float(np.hypot(dh, dv).min()))
        k = next(i for i, c in enumerate(out) if c >= CLEAR_MM)
        k = max(k, 1)
        stage_clear.update(waypoint_index=int(k), of=len(out) - 1, clearance_mm_at_hold=out[k], clearance_mm_per_waypoint=out,
                           criterion=f"held beaker (ideal {2 * BEAKER_R:.0f} x {BEAKER_H:.0f} mm cylinder) >= {CLEAR_MM} mm from the volume swept by the "
                                     f"funnel rim disc (r {funnel['rim_r']} mm, Z <= {funnel['rim_z']}) over the stage travel; gripper and arm links not included")
        return k

    car_s_per_deg = float(bp["carousel"]["min_s_per_45deg"]) / 45.0
    dose_s = round((float(bp["recipe"]["yeast_g"]) / float(bp["auger"]["g_per_rev_nominal"]) - float(bp["mega"]["aug_coast_rev"]))
                   / float(bp["mega"]["aug_rev_per_s"]), 1)

    def carousel(a0, a1, what):
        return ("mech", dict(mechanism="carousel", from_deck_deg=a0, to_deck_deg=a1, what=what), round(abs(a1 - a0) * car_s_per_deg, 2))

    t1_p1, _ = transfer_motion("T1", "P1", "carousel_pick", "scale")
    t2_p1, _ = transfer_motion("T2", "P1", "scale", "carousel_pick")
    t1_p2, _ = transfer_motion("T1", "P2", "carousel_pick", "scale")
    t2_p2, t2_retreat = transfer_motion("T2", "P2", "scale", "carousel_pick", with_retreat=False)
    program = {
        "s1": [("hold", T_SETTLE, "parked"), carousel(0.0, -22.5, "P1 pocket to the pick station"), ("hold", T_SETTLE, "parked")],
        "s2": t1_p1,
        "s3": pour_motion("P_dev", "developer", "rack1_developer", "P1_on_scale"),
        "s4": pour_motion("P_fun", "P1", "scale", "funnel") + t2_p1,
        "s5": [("hold", T_SETTLE, "parked"), carousel(-22.5, 67.5, "P2 pocket to the auger outlet"),
               ("mech", dict(mechanism="auger", what="dose yeast into P2"), dose_s),
               carousel(67.5, -112.5, "P2 pocket to the pick station"), ("hold", T_SETTLE, "parked")] + t1_p2,
        "s6": pour_motion("P_wat", "warm_water", "rack3_warm_water", "P2_on_scale"),
        "s7": pour_motion("P_fun", "P2", "scale", "funnel", stage_hold=True) + t2_p2,
        "s8": [("seg", t2_retreat)],
    }

    # ---------------- assemble samples ----------------------------------------------------------------------
    sets = {"corrected": WORK / "trajectories", "literal": WORK / "trajectories_literal_map"}
    for d in sets.values():
        d.mkdir(parents=True, exist_ok=True)
        for f in d.glob("s?_*.csv"):
            f.unlink()
    cur = {k: {r: A[r].urdf6(park[r], q6_open[r]) for r in A} for k in sets}        # park pose, gripper open
    park_q = {r: cur["corrected"][r].copy() for r in A}
    proc_steps, t_global = {}, 0.0
    mech_state = dict(carousel_deck_deg=0.0, stage="WORK")
    built = []
    for step in STEPS:
        rows = {k: {r: [cur[k][r].copy()] for r in A} for k in sets}
        n_tot = 0
        events, timeline, mech_events = [], [], []
        start_state = dict(mech_state)

        def advance(n, active=None, samples=None):
            """append n intervals; `active` arm gets samples[k] (n x 6 each, without the start sample), the other holds"""
            nonlocal n_tot
            for k in sets:
                for r in A:
                    if r == active:
                        rows[k][r].extend(samples[k])
                        cur[k][r] = samples[k][-1].copy()
                    else:
                        rows[k][r].extend([cur[k][r].copy()] * n)
            n_tot += n

        for it in program[step]:
            t0 = n_tot * DT
            if it[0] == "event" and it[1]["type"] == "pour_start":
                pour_name = {"P1_on_scale": "P_dev.pour", "P2_on_scale": "P_wat.pour", "funnel": "P_fun.pour"}[it[1]["target"]]
                pl_ = seg_stats.get(pour_name, {}).get("pour_lip") or prepare(next(sg for sg in M[pour_name.split(".")[0]][1] if sg["label"] == "pour")) and seg_stats[pour_name]["pour_lip"]
                it = ("event", dict(it[1], lip_stays_inside_receiver_opening=bool(pl_["lip_leaves_opening"]["corrected_tilt_deg"] is None),
                                    lip_leaves_opening_at_tilt_deg=pl_["lip_leaves_opening"]["corrected_tilt_deg"],
                                    max_lip_offset_from_receiver_axis_mm=pl_["max_lip_offset_from_axis_mm"]["corrected"],
                                    receiver_opening_radius_mm=pl_["receiver_opening_radius_mm"]))
            if it[0] == "seg":
                seg = it[1]
                c = prepare(seg)
                r = seg["role"]
                for k, key in (("corrected", "cor"), ("literal", "lit")):
                    if not np.allclose(cur[k][r][:5], c[key][0][:5], atol=1e-9):
                        raise RuntimeError(f"{step}: segment {seg['name']} does not start at the current pose of the {r} ({k})")
                for pc in c["pieces"]:
                    if pc["n"] == 0:
                        continue
                    smp = {"corrected": pc["cor"].sample(pc["n"])[1:], "literal": pc["lit"].sample(pc["n"])[1:]}
                    for k in smp:                 # gripper stays where it is during arm segments
                        smp[k][:, 5] = cur[k][r][5]
                        smp[k] = list(smp[k])
                    advance(pc["n"], r, smp)
                timeline.append(dict(t_start=round(t0, 2), t_end=round(n_tot * DT, 2), arm=r, segment=seg["name"], recorded=seg["recorded"],
                                     source=seg["source"]))
                if not seg["recorded"]:
                    built.append(dict(step=step, arm=r, segment=seg["name"], t_start=round(t0, 2), t_end=round(n_tot * DT, 2), how=seg["source"]))
            elif it[0] == "grip":
                r, what = it[1], it[2]
                n = int(round(T_GRIP * HZ))
                tgt = A[r].urdf6(np.zeros(5), q6_close[r] if what == "close" else q6_open[r])[5]
                smp = {}
                for k in sets:
                    q = np.repeat(cur[k][r][None, :], n, axis=0)
                    q[:, 5] = cur[k][r][5] + (tgt - cur[k][r][5]) * smooth7(np.linspace(0, 1, n + 1))[1:]
                    smp[k] = list(q)
                advance(n, r, smp)
                timeline.append(dict(t_start=round(t0, 2), t_end=round(n_tot * DT, 2), arm=r, segment=f"gripper_{what}", recorded=False,
                                     source="built: gripper ramp between the recorded open and close values (anim_paths.json open/close)"))
            elif it[0] == "hold":
                advance(int(round(it[1] * HZ)))
                timeline.append(dict(t_start=round(t0, 2), t_end=round(n_tot * DT, 2), arm="both", segment="hold: " + it[2], recorded=False,
                                     source="built: hold"))
            elif it[0] == "mech":
                advance(int(round(it[2] * HZ)))
                e = dict(it[1])
                e.update(t_start=round(t0, 2), t_end=round(n_tot * DT, 2))
                mech_events.append(e)
                if e["mechanism"] == "carousel":
                    mech_state["carousel_deck_deg"] = e["to_deck_deg"]
                if e["mechanism"] == "stage":
                    mech_state["stage"] = e["to"]
                timeline.append(dict(t_start=e["t_start"], t_end=e["t_end"], arm="both", segment="hold: " + e["mechanism"] + " moves", recorded=False,
                                     source="built: hold"))
            elif it[0] == "event":
                e = dict(it[1])
                e["t"] = round(t0, 2)
                events.append(e)
        # write
        for k, d in sets.items():
            for r in A:
                Q = np.array(rows[k][r])
                with open(d / f"{step}_{r}.csv", "w", newline="") as fh:
                    w = csv.writer(fh)
                    w.writerow(["t", "q1", "q2", "q3", "q4", "q5", "q6"])
                    for i, q in enumerate(Q):
                        w.writerow([f"{i * DT:.2f}"] + [f"{v:.10f}" for v in q])
        proc_steps[step] = dict(
            duration_s=round(n_tot * DT, 2), samples=n_tot + 1, t_global_start_s=round(t_global, 2),
            mechanisms_at_start=start_state, mechanisms_at_end=dict(mech_state), mechanism_moves=mech_events,
            events={r: [e for e in events if e["arm"] == r] for r in A},
            timeline=timeline)
        t_global += n_tot * DT

    # end at park?
    for k in sets:
        for r in A:
            if not np.allclose(cur[k][r], park_q[r], atol=1e-9):
                raise RuntimeError(f"{k}/{r} does not end at park")

    # ---------------- checks on the files as written -----------------------------------------------------------
    checks = {}
    for k, d in sets.items():
        res, prev = {}, {r: None for r in A}
        n_per_step = {}
        for step in STEPS:
            for r in A:
                data = np.loadtxt(d / f"{step}_{r}.csv", delimiter=",", skiprows=1)
                t, Q = data[:, 0], data[:, 1:]
                v, a, j = fd_max(Q)
                lim = A[r].limits
                lo = (Q - lim[:, 0]).min(axis=0)
                hi = (lim[:, 1] - Q).min(axis=0)
                res[f"{step}_{r}"] = dict(
                    samples=int(len(t)), duration_s=float(t[-1]),
                    t_uniform_100hz=bool(np.allclose(t, np.arange(len(t)) * DT, atol=1e-9)),
                    max_abs_velocity_rad_s=float(v.max()), max_abs_acceleration_rad_s2=float(a.max()), max_abs_jerk_rad_s3=float(j.max()),
                    margin_fraction=dict(v=float(1 - v.max() / LIMIT["v"]), a=float(1 - a.max() / LIMIT["a"]), j=float(1 - j.max() / LIMIT["j"])),
                    inside_urdf_limits=bool(lo.min() >= 0 and hi.min() >= 0),
                    min_distance_to_urdf_limit_deg=float(np.degrees(min(lo.min(), hi.min()))),
                    joint_closest_to_limit=JOINTS[int(np.argmin(np.minimum(lo, hi)))],
                    starts_where_previous_step_ended=None if prev[r] is None else bool(np.array_equal(prev[r], Q[0])),
                    first_sample=[float(x) for x in Q[0]], last_sample=[float(x) for x in Q[-1]])
                prev[r] = Q[-1]
                n_per_step.setdefault(step, set()).add(len(t))
        ok = all(c["t_uniform_100hz"] and c["inside_urdf_limits"] and min(c["margin_fraction"].values()) >= 0.2
                 and c["starts_where_previous_step_ended"] in (None, True) for c in res.values())
        ok = ok and all(len(s) == 1 for s in n_per_step.values())
        park_ok = all(np.allclose(res[f"s1_{r}"]["first_sample"], park_q[r], atol=1e-9) and np.allclose(res[f"s8_{r}"]["last_sample"], park_q[r], atol=1e-9) for r in A)
        checks[k] = dict(files=res, all_pass=bool(ok and park_ok), starts_and_ends_at_park=bool(park_ok),
                         both_arms_same_sample_count_per_step=bool(all(len(s) == 1 for s in n_per_step.values())),
                         worst=dict(v=max(c["max_abs_velocity_rad_s"] for c in res.values()), a=max(c["max_abs_acceleration_rad_s2"] for c in res.values()),
                                    j=max(c["max_abs_jerk_rad_s3"] for c in res.values()),
                                    min_distance_to_urdf_limit_deg=min(c["min_distance_to_urdf_limit_deg"] for c in res.values())))

    # ---------------- process.json --------------------------------------------------------------------------
    def both(p):
        return dict(reference_frame_mm=[float(v) for v in p], task_frame_mm=[float(v) for v in (np.array(p) + TASK_FROM_REF)])
    car_c = np.array([807.9, 523.5])

    def pocket(cad_deg, deck):
        a = np.radians(cad_deg + deck)
        return both([car_c[0] + 84.0 * np.cos(a), car_c[1] + 84.0 * np.sin(a), 61.7])
    process = dict(
        about="Timeline of the reference run converted to the 8 task steps. Times are seconds from the start of each step file "
              "(t restarts at 0 in every CSV; t_global_start_s gives the offset from the start of s1). Both arms have the same "
              "number of samples in every step. Motions are strictly sequential: whenever one arm moves the other is parked "
              "(the planner validated each motion with the other arm parked).",
        trajectory_sets=dict(
            corrected=dict(dir="work/arm/trajectories", note="DERIVED. Every arm sample comes from waypoints that were moved off the literal map "
                           "by a minimum-norm position IK so that the gripper tool point follows the planner's tool path with the public SO-101 "
                           "model (see REPORT.md). On approach/retreat paths the correction is blended to zero at park "
                           f"(smoothstep over the first {RAMP_FRACTION:.0%} of the path from park); park itself is the literal map of the planner park."),
            literal=dict(dir="work/arm/trajectories_literal_map", note="q_urdf = q_asbuilt + sign * q_planner only. Same segment durations and events. "
                         "Tool point is 3-10 mm off the planner's (see segments[*].literal_tool_error_mm).")),
        sample_rate_hz=HZ, joint_order=JOINTS,
        park=dict(planner_rad={r: [float(v) for v in park[r]] for r in A}, urdf_rad={r: [float(v) for v in park_q[r]] for r in A},
                  gripper="open"),
        gripper=dict({r: dict(open_urdf_rad=float(A[r].urdf6(np.zeros(5), q6_open[r])[5]), close_urdf_rad=float(A[r].urdf6(np.zeros(5), q6_close[r])[5]))
                      for r in A}, note="recorded planner values open/close (anim_paths.json) through the gripper map in arm_fit.json. "
                      "`close` is the planner's commanded value for both grasp types."),
        held_object_convention="At a `grasp` event (t = end of the gripper closing ramp) freeze the object's pose at its station relative to the "
                               "arm's `gripper` link and carry it until the `release` event (t = start of the opening ramp), where it is left at "
                               "the pose the gripper has brought it to. Stations give the beaker axis XY and the Z of the beaker bottom.",
        pour_convention="pour_start = first sample of the recorded pour segment (beaker tilt 55 deg); pour_end = end of the dwell at the last "
                        "recorded pour pose (tilt 105 deg). The tilt-in before and the un-tilt after are outside the window.",
        stations={k: both(v) for k, v in st_ref.items()},
        pour_targets=dict(P1_on_scale=both([620.0, 406.7, 63.7 + BEAKER_H]), P2_on_scale=both([620.0, 406.7, 63.7 + BEAKER_H]),
                          funnel=both([450.0, 282.0, 233.0]),
                          note="XY = receiver axis, Z = receiver rim (beaker on the scale: bottom 63.7 + 74; funnel rim 233, rim diameter 102 measured in the CAD)"),
        objects=dict(P1=dict(start="carousel pocket that is at 243.1 deg about the carousel axis in the CAD export (deck 0)", pocket_at_deck_0=pocket(243.1, 0.0)),
                     P2=dict(start="carousel pocket at 333.1 deg in the CAD export (ASSUMPTION, see assumptions)", pocket_at_deck_0=pocket(333.1, 0.0)),
                     developer=dict(start="rack stand 1", station="rack1_developer"),
                     warm_water=dict(start="rack stand 3", station="rack3_warm_water")),
        mechanisms=dict(
            carousel=dict(axis_xy=both([807.9, 523.5, 0.0]), pitch_radius_mm=84.0, pick_station_deg=220.6, auger_station_deg=40.6,
                          deck_deg="rotation of TT-02 deck + TT-03 + TT-04 about +Z through the axis, relative to the CAD export pose (deck 0). "
                                   "Indexed states: -22.5 (P1 at pick, a pocket under the auger), +67.5 (P2 under the auger), -112.5 (P2 at pick).",
                          per_step_end={s: proc_steps[s]["mechanisms_at_end"]["carousel_deck_deg"] for s in STEPS},
                          speed="1.0 s per 45 deg (bench_params.toml [carousel] min_s_per_45deg)",
                          P1_pocket_xy_by_deck={str(d): pocket(243.1, d) for d in (0.0, -22.5, 67.5, -112.5)},
                          P2_pocket_xy_by_deck={str(d): pocket(333.1, d) for d in (0.0, -22.5, 67.5, -112.5)}),
            stage=dict(per_step_end={s: proc_steps[s]["mechanisms_at_end"]["stage"] for s in STEPS},
                       WORK=dict(funnel_axis=both([450.0, 282.0, 233.0])),
                       ERUPT=dict(funnel_axis=both([450.0, 282.0 - stage_travel, 233.0]), travel_mm=stage_travel,
                                  note="sled moves -Y by expected_travel_mm (bench_params.toml [stage]: crank r 50 at (450, 77), rod 80, 0 -> 150 deg); "
                                       "everything riding on the sled (ST-11 sled, ST-05 collar, REF-WELL, flask, funnel) moves with it"),
                       move_s=float(bp["stage"]["move_s"]), s7_hold=stage_clear),
            auger=dict(dose_s=dose_s, note="(recipe.yeast_g / auger.g_per_rev_nominal - mega.aug_coast_rev) / mega.aug_rev_per_s from bench_params.toml; "
                                           "only sets how long both arms stay parked in s5")),
        recorded_motions_to_steps=dict(
            T1="transfer arm, top-down: park -> carousel pick -> (held) scale -> park. Used in s2 (P1) and s5 (P2).",
            P_dev="pourer, side grasp: park -> rack stand 1 -> (held) upright carry to the scale -> tilt-in -> pour 55..105 deg. Used in s3; "
                  "the return (un-tilt, carry back, release, park) is built by reversing the recorded segments.",
            P_fun="pourer: park -> scale -> (held) carry to the funnel -> tilt-in -> pour. Used in s4 (P1) and s7 (P2); return built by reversal. "
                  "In s7 the reversed carry is interrupted at the first waypoint clear of the funnel while the stage moves to ERUPT.",
            T2="transfer arm: park -> scale -> (held) carousel pick -> park. Used in s4 (P1) and s7 (P2); its last path (carousel -> park) is s8.",
            P_wat="pourer: as P_dev from rack stand 3. Used in s6.",
            s1="no arm motion (carousel indexes P1 to the pick station)", s8="transfer arm: T2 retreat to park; pourer already parked",
            chain_order="paths inside a recorded motion were ordered by matching end points starting from park: T1/T2 = anim_paths[1],[0],[2]; "
                        "pours = anim_paths[3],[0],[1],[2]"),
        built_segments=built,
        steps=proc_steps,
        segments=seg_stats,
        timing=dict(law="per path piece: C2 natural cubic spline through the (converted) waypoints in cumulative joint-space chord length, "
                        "run with a 7th-order rest-to-rest time law; a path is split (arm stops) where the joint-space direction turns by more "
                        f"than {CORNER_DEG} deg. Durations are the larger of what the corrected and the literal waypoints need.",
                    targets_rad=TARGET, limits_rad=LIMIT, t_min_s=T_MIN, gripper_ramp_s=T_GRIP, settle_s=T_SETTLE, pour_dwell_s=T_POUR_DWELL,
                    pour_segment_s=POUR_S, pour_segment_note="recorded pour path (tilt 55 -> 105 deg) at bench_params.toml [pour] max_rate_deg_s"),
        assumptions=[
            "P1/P2 pocket assignment: the CAD has four unlabelled (hidden) carousel beakers. P1 = pocket nearest the pick station in the CAD export; "
            "P2 = the next pocket counter-clockwise (+90 deg), following bench_params.toml [carousel] ('P2 pick uses -90').",
            f"Auger dose time {dose_s} s, carousel speed, stage move time and pour-segment time are taken from bench_params.toml (several are marked 'assumed' there).",
            f"Pour dwell {T_POUR_DWELL} s, gripper ramp {T_GRIP} s, settle {T_SETTLE} s and the {CLEAR_MM} mm 'clear of the funnel' threshold are choices made here.",
            "Total run time is a consequence of the timing targets; the recorded paths carry no timing.",
            f"Scale pours ({', '.join(SCALE_POURS)}): the recorded pour paths put the lip up to 32.4 / 33.6 mm from the receiver axis (opening radius "
            f"{BEAKER_R:g} mm). The corrected set moves the held beaker horizontally along the pour and un-tilt paths so the lip's distance from the "
            f"axis grows from its recorded value at the first pour waypoint to {LIP_END_MM:g} mm at the last instead (largest move: "
            + ", ".join(f"{n} {seg_stats[n]['scale_pour_lip_shift_max_mm']:.1f} mm" for n in sorted(seg_stats) if n.endswith(".pour") and seg_stats[n]["scale_pour_lip_shift_max_mm"] > 0)
            + "). The literal set and the supplied anim_paths.json are unchanged.",
        ],
        checks={k: dict(all_pass=v["all_pass"], worst=v["worst"], starts_and_ends_at_park=v["starts_and_ends_at_park"],
                        both_arms_same_sample_count_per_step=v["both_arms_same_sample_count_per_step"]) for k, v in checks.items()},
        total_duration_s=round(t_global, 2))
    json.dump(process, open(WORK / "process.json", "w"), indent=1)
    json.dump(checks, open(WORK / "trajectory_checks.json", "w"), indent=1)
    write_report(fit, process, checks, seg_stats)
    for k, v in checks.items():
        print(k, "all_pass", v["all_pass"], v["worst"])
    print("total duration %.2f s" % t_global)
    for n, s in seg_stats.items():
        print(f"  {n:28s} {s['duration_s']:6.2f} s  corners {s['corner_stops']}  lit err max {s['literal_tool_error_mm']['max']:.2f}  cor err max {s['corrected_tool_error_mm']['max']:.3f} "
              f"(first {s['corrected_tool_error_mm']['first']:.2f} last {s['corrected_tool_error_mm']['last']:.2f})  dq max {np.round(s['correction_max_abs_deg'], 2)}  "
              f"axis {s['beaker_axis_error_max_deg']}  lip {s['lip_error_max_mm']}  spline dev {s['spline_vs_polyline_max_joint_deg']:.3f} deg / {s['spline_vs_polyline_max_tool_mm']:.2f} mm")


def write_report(fit, process, checks, seg_stats):
    from adapter.report_arm import build
    (WORK / "REPORT.md").write_text(build(fit, process, checks, seg_stats))


if __name__ == "__main__":
    main()
