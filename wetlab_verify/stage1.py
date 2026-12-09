"""Trajectory gates (0.7, 0.8) and Stage 1: replay of the arm paths with the library SO-101 model.

Files:  trajectories/<step>_<arm>.csv  (t,q1..q6; s; rad; uniform, >= 50 Hz) for step s1..s8 and arm pourer/transfer.
        process.json:
          {"objects": {"P1": id, "P2": id, "developer": id, "warm_water": id},
           "events": [{"step": "s2", "arm": "transfer", "t": 1.2, "type": "grasp" | "release", "object": "P1"},
                      {"step": "s3", "arm": "pourer", "t": 4.0, "type": "pour_start" | "pour_end", "object": "developer", "target": "P1" | "funnel"}],
           "mechanisms": [{"step": "s5", "name": "carousel", "t0": 0.0, "t1": 2.0, "delta": -180.0}]}   (deg or mm, along the mechanism's axis)
Times are seconds from the start of their step.  Both arms' files of a step must have the same duration.
"""
from __future__ import annotations
import csv, math
import numpy as np
import trimesh
from . import geom, schema
from .report import Stage, r

VEL_MAX, ACC_MAX, JERK_MAX = 4.5, 15.0, 300.0      # rad/s, rad/s2, rad/s3
MIN_RATE_HZ = 50.0
SIGMA_MIN = 0.02            # m per rad: smallest singular value of the 3x5 positional Jacobian of the gripper frame
TOOL_SPEED_MAX = 1.0        # m/s gripper-frame speed (the reference's timed paths peak at 0.753)
CLEARANCE_MM = 3.0
CHECK_DT = 0.02             # s between collision samples
TORQUE_MAX = 2.23           # N m: two thirds of the model's STS3215 stall torque (3.35 N m)
PAYLOAD_KG = 0.120          # full 100 mL beaker
GRASP_GAP_MM = 2.0
STAGE_TRAVEL_MIN_MM = 90.0   # the funnel must end this far from where it was at each pour into it (reference: 97.3 mm)
POUR_TILT_MIN_DEG = 80.0    # the pour must reach this tilt ("far enough to empty it")
POUR_LIP_FROM_DEG = 1.0     # below this tilt the rim is level: it has no lowest point and nothing runs over it, so no lip is measured
ROBUST_N, ROBUST_PASS, ROBUST_SEED = 50, 40, 20261207
ROBUST_XY_MM, ROBUST_YAW_DEG = 1.0, 0.25   # each drawn twice and summed: one error for the arm base, one for its stations
ROBUST_DT = 0.1             # s between samples in the perturbed replays
G = 9.81


def load_traj(sub, problems):
    traj = {}
    for s in schema.STEPS:
        for a in schema.ARM_NAMES:
            p = sub.root / "trajectories" / f"{s}_{a}.csv"
            if not p.exists():
                problems.append(f"missing file trajectories/{s}_{a}.csv")
                continue
            try:
                with open(p, newline="") as f:
                    rd = csv.reader(f)
                    head = [h.strip() for h in next(rd)]
                    rows = np.array([[float(x) for x in row] for row in rd if row], float)
                if head != ["t", "q1", "q2", "q3", "q4", "q5", "q6"] or rows.ndim != 2 or rows.shape[1] != 7 or len(rows) < 2:
                    raise ValueError("header must be t,q1,q2,q3,q4,q5,q6 with at least 2 rows")
                if not np.all(np.isfinite(rows)):
                    raise ValueError("non-finite values")
                dt = np.diff(rows[:, 0])
                if dt.min() <= 0 or abs(dt.max() - dt.min()) > 1e-6 + 1e-3 * dt.mean() or 1.0 / dt.mean() < MIN_RATE_HZ - 1e-6:
                    raise ValueError("time must be uniform and sampled at >= 50 Hz")
                traj[(s, a)] = rows
            except Exception as e:
                problems.append(f"trajectories/{s}_{a}.csv: {e}")
    return traj


def gates(sub, arms, st: Stage):
    """Adds checks 0.7 and 0.8 to the Stage 0 object; returns the trajectories."""
    problems = []
    traj = load_traj(sub, problems)
    lim_viol, worst = [], dict(v=0.0, a=0.0, j=0.0, sig=None, tool=0.0)
    cont = []
    for a in schema.ARM_NAMES:
        prev = None
        for s in schema.STEPS:
            if (s, a) not in traj:
                continue
            rows = traj[(s, a)]
            q, dt = rows[:, 1:], float(np.diff(rows[:, 0]).mean())
            lo, hi = arms.jnt_range[:, 0], arms.jnt_range[:, 1]
            if (q < lo - 1e-6).any() or (q > hi + 1e-6).any():
                k = int(np.argmax(((q < lo - 1e-6) | (q > hi + 1e-6)).any(1)))
                lim_viol.append(f"{s}_{a}: joint limit exceeded at t={rows[k, 0]:.2f} s")
            if prev is not None and np.abs(q[0] - prev).max() > 1e-3:
                cont.append(f"{s}_{a} does not start where the previous step ended")
            prev = q[-1]
            v = np.diff(q, axis=0) / dt
            acc = np.diff(v, axis=0) / dt
            jerk = np.diff(acc, axis=0) / dt
            worst["v"] = max(worst["v"], float(np.abs(v).max()))
            worst["a"] = max(worst["a"], float(np.abs(acc).max()) if len(acc) else 0.0)
            worst["j"] = max(worst["j"], float(np.abs(jerk).max()) if len(jerk) else 0.0)
            step = max(1, int(round(0.05 / dt)))
            pts = []
            for k in range(0, len(q), step):
                sig = min_sigma(arms, q[k])
                worst["sig"] = sig if worst["sig"] is None else min(worst["sig"], sig)
                pts.append(arms.gripper_frame(a, q[k])[:3, 3])
            pts = np.array(pts)
            if len(pts) > 1:
                worst["tool"] = max(worst["tool"], float(np.linalg.norm(np.diff(pts, axis=0), axis=1).max() / (step * dt) / 1000.0))
    ends = []
    for a in schema.ARM_NAMES:
        if ("s1", a) in traj and ("s8", a) in traj and np.abs(traj[("s1", a)][0, 1:] - traj[("s8", a)][-1, 1:]).max() > 1e-3:
            ends.append(f"{a}: the run does not end at the park pose it started from")
    for s in schema.STEPS:
        if all((s, a) in traj for a in schema.ARM_NAMES):
            d = [traj[(s, a)][-1, 0] - traj[(s, a)][0, 0] for a in schema.ARM_NAMES]
            if abs(d[0] - d[1]) > 1e-6:
                problems.append(f"step {s}: the two arms' files have different durations")
    p7 = problems + lim_viol + cont + ends
    st.add("0.7", "Trajectories present, continuous, within URDF joint limits", not p7, len(p7), 0, "problems", "; ".join(p7[:8]), p7)
    ok8 = (worst["v"] <= VEL_MAX and worst["a"] <= ACC_MAX and worst["j"] <= JERK_MAX and worst["sig"] is not None
           and worst["sig"] >= SIGMA_MIN and worst["tool"] <= TOOL_SPEED_MAX and not problems)
    st.add("0.8", "Smooth motion (velocity, acceleration, jerk, singularity margin, tool speed)", ok8,
           dict(max_vel=r(worst["v"]), max_acc=r(worst["a"]), max_jerk=r(worst["j"], 1), min_sigma=r(worst["sig"], 4), max_tool_speed=r(worst["tool"])),
           dict(max_vel=VEL_MAX, max_acc=ACC_MAX, max_jerk=JERK_MAX, min_sigma=SIGMA_MIN, max_tool_speed=TOOL_SPEED_MAX),
           "rad/s, rad/s2, rad/s3, m/rad, m/s")
    return traj


def lip_is_measured(tilt_deg) -> bool:
    """The pouring lip is the lowest point of the held beaker's rim. It exists once the rim is tilted (POUR_LIP_FROM_DEG);
    from there on it is checked against the target opening at every sample of the declared pour, whatever the tilt."""
    return tilt_deg >= POUR_LIP_FROM_DEG


class PourLip:
    """Lip margin over one declared pour (pour_start .. pour_end): the smallest margin over every sample at which the held
    beaker's rim is tilted. Nothing outside the declared pour is measured."""

    def __init__(self):
        self.margin, self.tilt = None, 0.0

    def add(self, margin, tilt):
        if lip_is_measured(tilt):
            self.margin = margin if self.margin is None else min(self.margin, margin)
        self.tilt = max(self.tilt, tilt)

    @property
    def passed(self):
        return bool(self.margin is not None and self.margin >= 0 and self.tilt >= POUR_TILT_MIN_DEG)


def min_sigma(arms, q):
    mj, m, d = arms.mj, arms.model, arms.data
    d.qpos[:] = q
    mj.mj_kinematics(m, d)
    mj.mj_comPos(m, d)
    sid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_SITE, "gripperframe")
    jp = np.zeros((3, m.nv))
    mj.mj_jacSite(m, d, jp, None, sid)
    return float(np.linalg.svd(jp[:, :5], compute_uv=False).min())


def gravity_torque(arms, q, qd, qdd, payload_kg):
    """Inverse-dynamics joint torques (N m) plus the static torque of a payload at the gripper frame."""
    mj, m, d = arms.mj, arms.model, arms.data
    d.qpos[:], d.qvel[:], d.qacc[:] = q, qd, qdd
    mj.mj_inverse(m, d)
    tau = d.qfrc_inverse.copy()
    if payload_kg > 0:
        sid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_SITE, "gripperframe")
        jp = np.zeros((3, m.nv))
        mj.mj_jacSite(m, d, jp, None, sid)
        tau += jp.T @ np.array([0, 0, payload_kg * G])
    return tau


class Replay:
    def __init__(self, sub, arms, traj):
        self.sub, self.arms, self.traj = sub, arms, traj
        self.I = sub.instances
        self.proc = sub.process or {}
        # one rigid collision piece per arm link (all meshes riding on that link merged)
        self.pieces = {}
        self.piece_obj, self.piece_rad, self.piece_ctr = {}, {}, {}
        for a in arms.names:
            groups = {}
            ref = arms.piece_poses(a, np.zeros(6), base_T=np.eye(4))
            body, _ = arms.fk(np.zeros(6))
            for key, bname, tm in arms.pieces(a):
                # express the piece in its link (body) frame
                T = np.linalg.inv(body[bname]) @ ref[key]
                groups.setdefault(bname, []).append(geom.transformed(tm, T))
            self.pieces[a] = []
            for bname, ms in groups.items():
                m = trimesh.util.concatenate(ms) if len(ms) > 1 else ms[0]
                self.pieces[a].append((bname, m))
                self.piece_obj[(a, bname)] = geom.fcl_obj(geom.fcl_bvh(m))
                c = (m.bounds[0] + m.bounds[1]) / 2
                self.piece_ctr[(a, bname)] = c
                self.piece_rad[(a, bname)] = float(np.linalg.norm(m.vertices - c, axis=1).max())
        self.mech = sub.assembly.get("mechanisms") or {}
        self.scene_ids = list(self.I)
        self.idx = {j: k for k, j in enumerate(self.scene_ids)}
        self.lo0 = np.array([self.I[j].bounds[0] for j in self.scene_ids])
        self.hi0 = np.array([self.I[j].bounds[1] for j in self.scene_ids])
        self.is_lab = np.array([self.I[j].category == "labware" for j in self.scene_ids])
        self.ctr = {i: (x.bounds[0] + x.bounds[1]) / 2 for i, x in self.I.items()}
        self.rad = {i: float(np.linalg.norm(x.mesh.vertices - self.ctr[i], axis=1).max()) for i, x in self.I.items()}
        # each arm's own mounting fasteners (and their receivers) are part of its base joint
        self.own = {a: np.zeros(len(self.scene_ids), bool) for a in arms.names}
        for row in sub.fasteners:
            for a in arms.names:
                if "arm:" + a in row["clamped"].split(";"):
                    for j in (row["id"], row["receiver"]):
                        if j in self.idx:
                            self.own[a][self.idx[j]] = True

    def timeline(self, dt=CHECK_DT):
        """[(step, t_in_step, {arm: q})] every dt seconds."""
        out = []
        for s in schema.STEPS:
            rows = {a: self.traj[(s, a)] for a in self.arms.names}
            T = rows[self.arms.names[0]][-1, 0] - rows[self.arms.names[0]][0, 0]
            n = max(2, int(math.ceil(T / dt)) + 1)
            ts = np.minimum(T, np.arange(n) * dt)
            qa = {}
            for a in self.arms.names:
                rr = rows[a]
                tt = rr[:, 0] - rr[0, 0]
                qa[a] = np.stack([np.interp(ts, tt, rr[:, 1 + j]) for j in range(6)], axis=1)
            for k in range(n):
                out.append((s, float(ts[k]), {a: qa[a][k] for a in self.arms.names}))
        return out

    def link_poses(self, a, q, base):
        body, _ = self.arms.fk(q)
        return {bname: base @ body[bname] for bname, _ in self.pieces[a]}, base @ body["gripper"]

    def run(self, base_delta=None, clearance=True, stop_on_contact=False, dt=CHECK_DT, pairs=False):
        """Replay once. base_delta: {arm: 4x4 world perturbation applied to the base}. Returns measurements."""
        arms, I = self.arms, self.I
        base = {a: (base_delta[a] @ arms.base_T[a]) if base_delta else arms.base_T[a] for a in arms.names}
        delta = {i: np.eye(4) for i in I}            # world displacement of each scene instance
        lo, hi = self.lo0.copy(), self.hi0.copy()
        def moved(j):
            """refresh the world AABB of a displaced instance (conservative: transformed box corners)"""
            k = self.idx[j]
            a, b = self.lo0[k], self.hi0[k]
            cs = np.array([[x, y, z] for x in (a[0], b[0]) for y in (a[1], b[1]) for z in (a[2], b[2])])
            cs = cs @ delta[j][:3, :3].T + delta[j][:3, 3]
            lo[k], hi[k] = cs.min(0), cs.max(0)
        held = {}                                     # arm -> (object id, T_gripperbody_from_objectworld0)
        events = sorted(self.proc.get("events", []), key=lambda e: (e["step"], e["t"]))
        mechs = self.proc.get("mechanisms", [])
        objects = self.proc.get("objects", {})
        res = dict(min_clear=None, min_pair=None, min_at=None, contacts=0, keepout=None, grasp=[], pour=[], problems=[], pairs={})
        clearing = {}                                 # arm -> object it has released and not yet cleared by CLEARANCE_MM
        done = set()
        mech_applied = {}
        pour_active = {}
        located = {row["part"]: row["locating_part"] for row in self.sub.located}
        riding = {}                                   # object -> mechanism it currently rides on
        for mname, md in self.mech.items():
            for j in md.get("moving", []):
                riding[j] = mname
        # glassware that starts out resting on a moving instance rides with it (through located.csv, e.g. the funnel
        # on the flask on the stage cradle), whether or not it is listed in `moving`
        grew = True
        while grew:
            grew = False
            for part, lp in located.items():
                if part not in riding and lp in riding and part in self.I and self.I[part].category == "labware":
                    riding[part] = riding[lp]
                    grew = True
        fid = objects.get("funnel")
        stage_objs = {fid, located.get(fid)} - {None}
        res["funnel_at_pour"], res["funnel_final"], res["stage_grasped"] = [], None, []
        step_allowed = {}
        for e in events:
            if e["type"] in ("grasp", "release"):
                step_allowed.setdefault((e["step"], e["arm"]), set()).add(objects.get(e.get("object"), e.get("object")))
        last_key = None
        horizon = (CLEARANCE_MM + 15.0) if clearance else 0.0
        y_keep = schema.TABLE_Y[0] + schema.KEEPOUT_FRONT
        for (s, t, qs) in self.timeline(dt):
            # mechanisms
            for mi, mc in enumerate(mechs):
                if mc["step"] != s:
                    continue
                md = self.mech.get(mc["name"])
                if md is None:
                    continue
                frac = 0.0 if t <= mc["t0"] else 1.0 if t >= mc["t1"] else (t - mc["t0"]) / max(mc["t1"] - mc["t0"], 1e-9)
                prev = mech_applied.get(mi, 0.0)
                if frac != prev:
                    inc = (frac - prev) * float(mc["delta"])
                    ax = np.asarray(md.get("axis_dir", [0, 0, 1]), float)
                    if md.get("type") == "revolute":
                        p = np.asarray(md["axis_point"], float)
                        Tm = geom.translation(p) @ geom.rot_axis(ax, math.radians(inc)) @ geom.translation(-p)
                    else:
                        Tm = geom.translation(ax / np.linalg.norm(ax) * inc)
                    for j, mn in riding.items():
                        if mn == mc["name"] and j in delta and not any(h[0] == j for h in held.values()):
                            delta[j] = Tm @ delta[j]
                            moved(j)
                    mech_applied[mi] = frac
                    last_key = None
            poses, gbody = {}, {}
            for a in arms.names:
                poses[a], gbody[a] = self.link_poses(a, qs[a], base[a])
            # events
            for ei, e in enumerate(events):
                if ei in done or e["step"] != s or e["t"] > t + 1e-9:
                    continue
                done.add(ei)
                a = e["arm"]
                oid = objects.get(e.get("object"), e.get("object"))
                if e["type"] == "grasp":
                    if oid not in I:
                        res["problems"].append(f"grasp of unknown object {e.get('object')}")
                        continue
                    if oid in stage_objs:
                        res["stage_grasped"].append(f"{e['step']} {a} grasps {oid}")
                    res["grasp"].append(self.grasp_check(a, oid, poses[a], delta[oid], e))
                    held[a] = (oid, np.linalg.inv(gbody[a]) @ delta[oid])
                    riding[oid] = None
                elif e["type"] == "release":
                    h = held.pop(a, None)
                    if h is not None:
                        riding[h[0]] = self.lands_on(h[0], delta)
                        clearing[a] = h[0]
                    last_key = None
                elif e["type"] == "pour_start":
                    pour_active[a] = dict(e=e, lip=PourLip())
                elif e["type"] == "pour_end" and a in pour_active:
                    pa = pour_active.pop(a)
                    if pa["e"].get("target") == "funnel" and fid in I:
                        res["funnel_at_pour"].append((delta[fid] @ np.append(self.ctr[fid], 1))[:3].copy())
                    lip = pa["lip"]
                    res["pour"].append(dict(step=s, arm=a, object=pa["e"].get("object"), target=pa["e"].get("target"),
                                            lip_margin_mm=r(lip.margin, 1), max_tilt_deg=r(lip.tilt, 1), passed=lip.passed))
            for a, (oid, Trel) in held.items():
                delta[oid] = gbody[a] @ Trel
                moved(oid)
            for a, pa in pour_active.items():
                if a in held:
                    mrg, tilt = self.pour_measure(held[a][0], delta, objects.get(pa["e"].get("target"), pa["e"].get("target")))
                    pa["lip"].add(mrg, tilt)
            # nothing moved since the previous sample: nothing new to measure
            key = (tuple(np.round(np.concatenate([qs[a] for a in arms.names]), 9)), len(done), tuple(sorted(held)))
            if key == last_key:
                continue
            last_key = key
            # movers: arm links and held objects
            movers = []
            held_ids = {h[0]: a for a, h in held.items()}
            for a in arms.names:
                if a in clearing:
                    # still exempt against the object it just let go of, until every link is CLEARANCE_MM away from it
                    oid = clearing[a]
                    geom.fcl_set(I[oid].obj, delta[oid])
                    co = delta[oid][:3, :3] @ self.ctr[oid] + delta[oid][:3, 3]
                    near = False
                    for bname, m in self.pieces[a]:
                        T = poses[a][bname]
                        c = T[:3, :3] @ self.piece_ctr[(a, bname)] + T[:3, 3]
                        if np.linalg.norm(c - co) - self.piece_rad[(a, bname)] - self.rad[oid] > CLEARANCE_MM:
                            continue
                        o = self.piece_obj[(a, bname)]
                        geom.fcl_set(o, T)
                        if geom.fcl_collide(o, I[oid].obj) or geom.fcl_distance(o, I[oid].obj)[0] < CLEARANCE_MM:
                            near = True
                            break
                    if not near:
                        del clearing[a]
                allowed = set(step_allowed.get((s, a), ())) | ({held[a][0]} if a in held else set()) | ({clearing[a]} if a in clearing else set())
                for bname, m in self.pieces[a]:
                    T = poses[a][bname]
                    c = T[:3, :3] @ self.piece_ctr[(a, bname)] + T[:3, 3]
                    rad = self.piece_rad[(a, bname)]
                    if c[1] - rad < y_keep:
                        y = float((m.vertices @ T[:3, :3].T + T[:3, 3])[:, 1].min())
                        if y < y_keep:
                            res["keepout"] = y if res["keepout"] is None else min(res["keepout"], y)
                    movers.append(dict(arm=a, label=f"{a}:{bname}", obj=self.piece_obj[(a, bname)], T=T, c=c, r=rad, skip=allowed, body=bname))
            for oid, a in held_ids.items():
                skip = {oid, located.get(oid)} | {k for k, v in located.items() if v == oid}
                for e in events:
                    if e["step"] == s and e["type"] in ("grasp", "release") and objects.get(e.get("object"), e.get("object")) == oid:
                        seat = e.get("seat")
                        skip |= set([seat] if isinstance(seat, str) else (seat or []))
                c = delta[oid][:3, :3] @ self.ctr[oid] + delta[oid][:3, 3]
                movers.append(dict(arm=a, label=f"held:{oid}", obj=I[oid].obj, T=delta[oid], c=c, r=self.rad[oid], skip=skip, body="held"))
            best, pair = None, None
            limit = horizon if (res["min_clear"] is None or pairs) else min(horizon, res["min_clear"])
            for mv in movers:
                gap = np.linalg.norm(np.maximum(lo - mv["c"], 0) + np.maximum(mv["c"] - hi, 0), axis=1) - mv["r"]
                cand = np.nonzero(gap <= limit)[0]
                if not len(cand):
                    continue
                geom.fcl_set(mv["obj"], mv["T"])
                for k in cand:
                    j = self.scene_ids[k]
                    if j in mv["skip"] or j in held_ids:
                        continue
                    if mv["body"] == "base" and not self.is_lab[k]:
                        continue                 # the arm base is bolted to the frame
                    if mv["body"] != "held" and self.own[mv["arm"]][k]:
                        continue                 # the arm's own mounting screws
                    x = I[j]
                    geom.fcl_set(x.obj, delta[j])
                    if geom.fcl_collide(mv["obj"], x.obj):
                        d = 0.0
                    elif limit <= 0:
                        continue
                    else:
                        d = max(geom.fcl_distance(mv["obj"], x.obj)[0], 0.0)
                    if pairs:
                        kk = f"{mv['label']} x {j}"
                        if d < res["pairs"].get(kk, (1e9,))[0]:
                            res["pairs"][kk] = (round(d, 2), s, round(t, 2))
                    if best is None or d < best:
                        best, pair = d, f"{mv['label']} x {j}"
            for m1 in movers:
                for m2 in movers:
                    if m1["arm"] >= m2["arm"] or np.linalg.norm(m1["c"] - m2["c"]) - m1["r"] - m2["r"] > limit:
                        continue
                    geom.fcl_set(m1["obj"], m1["T"])
                    geom.fcl_set(m2["obj"], m2["T"])
                    if geom.fcl_collide(m1["obj"], m2["obj"]):
                        d = 0.0
                    elif limit <= 0:
                        continue
                    else:
                        d = max(geom.fcl_distance(m1["obj"], m2["obj"])[0], 0.0)
                    if pairs:
                        kk = f"{m1['label']} x {m2['label']}"
                        if d < res["pairs"].get(kk, (1e9,))[0]:
                            res["pairs"][kk] = (round(d, 2), s, round(t, 2))
                    if best is None or d < best:
                        best, pair = d, f"{m1['label']} x {m2['label']}"
            if best is not None and (res["min_clear"] is None or best < res["min_clear"]):
                res["min_clear"], res["min_pair"], res["min_at"] = best, pair, (s, round(t, 2))
            if best is not None and best <= 0:
                res["contacts"] += 1
                res.setdefault("first_contact", (pair, s, round(t, 2)))
                if stop_on_contact:
                    break
        if clearance and res["min_clear"] is None:
            res["min_clear"], res["min_pair"] = horizon, "nothing within %.0f mm" % horizon
        if fid in I:
            res["funnel_final"] = (delta[fid] @ np.append(self.ctr[fid], 1))[:3].copy()
        return res

    def lands_on(self, oid, delta):
        """Mechanism whose moving structure the released object now rests on (within 3 mm), else None."""
        x = self.I[oid]
        geom.fcl_set(x.obj, delta[oid])
        for mname, md in self.mech.items():
            for j in md.get("moving", []):
                if j == oid or j not in self.I or self.I[j].category == "labware" or self.I[j].is_fastener:
                    continue
                y = self.I[j]
                cj = (delta[j] @ np.append(self.ctr[j], 1))[:3]
                co = (delta[oid] @ np.append(self.ctr[oid], 1))[:3]
                if np.linalg.norm(cj - co) - self.rad[j] - self.rad[oid] > 3.0:
                    continue
                geom.fcl_set(y.obj, delta[j])
                if geom.fcl_collide(x.obj, y.obj) or geom.fcl_distance(x.obj, y.obj)[0] <= 3.0:
                    return mname
        return None

    def grasp_check(self, a, oid, poses, T_obj, e):
        x = self.I[oid]
        geom.fcl_set(x.obj, T_obj)
        gaps = {}
        for bname, m in self.pieces[a]:
            if bname not in ("gripper", "moving_jaw_so101_v1"):
                continue
            o = self.piece_obj[(a, bname)]
            geom.fcl_set(o, poses[bname])
            gaps[bname] = 0.0 if geom.fcl_collide(o, x.obj) else max(geom.fcl_distance(o, x.obj)[0], 0.0)
        ok = len(gaps) == 2 and max(gaps.values()) <= GRASP_GAP_MM
        return dict(step=e["step"], arm=a, object=e.get("object"), jaw_gaps_mm={k: r(v, 2) for k, v in gaps.items()}, passed=bool(ok))

    def pour_measure(self, oid, delta, target_id):
        """(margin mm of the pouring lip inside the target opening, tilt deg of the held beaker)."""
        I = self.I
        if target_id not in I:
            return -1e9, 0.0
        src, tgt = I[oid], I[target_id]
        def rim(inst, T):
            lm = inst.local_mesh
            zt = lm.bounds[1][2]
            top = lm.vertices[lm.vertices[:, 2] > zt - 0.5]
            c = np.array([*(top[:, :2].min(0) + top[:, :2].max(0)) / 2, zt])
            rad = float(np.linalg.norm(top[:, :2] - c[:2], axis=1).max())
            Tw = T @ inst.T
            return (Tw @ np.append(c, 1))[:3], Tw[:3, 2], rad, Tw
        c, axis, rad, Tw = rim(src, delta[oid])
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(axis[2])))))
        ang = np.linspace(0, 2 * math.pi, 72, endpoint=False)
        pts = np.array([(Tw @ np.array([src.local_mesh.bounds[1][2] * 0 + 0, 0, 0, 1]))[:3] * 0 + c + rad * (math.cos(t) * Tw[:3, 0] + math.sin(t) * Tw[:3, 1]) for t in ang])
        lip = pts[np.argmin(pts[:, 2])]
        ct, _, rt, _ = rim(tgt, delta[target_id])
        return float(rt - np.linalg.norm(lip[:2] - ct[:2])), tilt


def run(sub, arms, traj) -> Stage:
    st = Stage("stage1", "Stage 1: arm paths")
    need = [(s, a) for s in schema.STEPS for a in schema.ARM_NAMES]
    if any(k not in traj for k in need) or not sub.process:
        st.add("1.0", "Replay inputs", False, None, None, "", "trajectories or process.json missing/invalid: the replay cannot run")
        return st
    rp = Replay(sub, arms, traj)
    res = rp.run()
    st.add("1.1", "Minimum clearance of arms and held glassware (to the bench and between the arms)",
           res["min_clear"] is not None and res["min_clear"] >= CLEARANCE_MM, r(res["min_clear"], 2), CLEARANCE_MM, "mm",
           f"tightest: {res['min_pair']} at {res['min_at']}; contact samples: {res['contacts']}")
    yk = res["keepout"]
    st.add("1.2", "No arm sweeps through the front keep-out", yk is None, None if yk is None else r(yk - (schema.TABLE_Y[0] + schema.KEEPOUT_FRONT), 1), 0.0, "mm",
           "" if yk is None else "an arm link enters the keep-out")
    need_ev = [("P1", "grasp"), ("P2", "grasp"), ("developer", "grasp"), ("warm_water", "grasp")]
    got = {(g["object"], "grasp") for g in res["grasp"]}
    miss = [f"{o} is never grasped" for o, k in need_ev if (o, k) not in got] + res["problems"]
    bad = [f"{g['step']} {g['arm']} {g['object']} gaps {g['jaw_gaps_mm']}" for g in res["grasp"] if not g["passed"]]
    st.add("1.3", "Grasps: both jaws on the beaker at every grasp", not bad and not miss, len(bad) + len(miss), 0, "problems", "; ".join(miss + bad)[:500], res["grasp"])
    pours = res["pour"]
    need_p = {("developer", "P1"), ("P1", "funnel"), ("warm_water", "P2"), ("P2", "funnel")}
    gotp = {(p["object"], p["target"]) for p in pours}
    missp = [f"pour {o}->{t} missing" for o, t in sorted(need_p - gotp)]
    badp = [f"{p['step']} {p['object']}->{p['target']}: lip margin {p['lip_margin_mm']} mm, tilt {p['max_tilt_deg']} deg" for p in pours if not p["passed"]]
    st.add("1.4", "Pours: the lip stays over the target opening for the whole pour", not badp and not missp,
           r(min([p["lip_margin_mm"] for p in pours if p["lip_margin_mm"] is not None], default=None), 1), 0.0, "mm min lip margin", "; ".join(missp + badp)[:500], pours)
    # torque
    tmax = 0.0
    for (s, a), rows in traj.items():
        q, dt = rows[:, 1:], float(np.diff(rows[:, 0]).mean())
        qd = np.gradient(q, dt, axis=0)
        qdd = np.gradient(qd, dt, axis=0)
        step = max(1, int(round(0.05 / dt)))
        for k in range(0, len(q), step):
            tau = gravity_torque(arms, q[k], qd[k], qdd[k], PAYLOAD_KG)
            tmax = max(tmax, float(np.abs(tau[:5]).max()))
    st.add("1.5", "Joint torque with a full beaker (inverse dynamics)", tmax <= TORQUE_MAX, r(tmax, 3), TORQUE_MAX, "N m")
    # robustness
    rng = np.random.default_rng(ROBUST_SEED)
    ok = 0
    rob_items = []
    for k in range(ROBUST_N):
        bd = {}
        for a in arms.names:
            dx, dy = rng.uniform(-ROBUST_XY_MM, ROBUST_XY_MM, 2) + rng.uniform(-ROBUST_XY_MM, ROBUST_XY_MM, 2)
            yaw = math.radians(rng.uniform(-ROBUST_YAW_DEG, ROBUST_YAW_DEG) + rng.uniform(-ROBUST_YAW_DEG, ROBUST_YAW_DEG))
            p = arms.base_T[a][:3, 3]
            bd[a] = geom.translation([dx, dy, 0]) @ geom.translation(p) @ geom.rot_axis([0, 0, 1], yaw) @ geom.translation(-p)
        rr = rp.run(base_delta=bd, clearance=False, stop_on_contact=True, dt=ROBUST_DT)
        good = rr["contacts"] == 0 and all(p["passed"] for p in rr["pour"])
        ok += int(good)
        rob_items.append(dict(id=f"replay_{k:02d}", contacts=rr["contacts"], first_contact=str(rr.get("first_contact")),
                              worst_lip_margin_mm=min([p["lip_margin_mm"] for p in rr["pour"] if p["lip_margin_mm"] is not None], default=None), passed=bool(good)))
    st.add("1.6", f"Robustness: {ROBUST_N} replays with perturbed arm bases, no contact and pours on target", ok >= ROBUST_PASS, ok, ROBUST_PASS, "replays", "", rob_items)
    # stage travel: from every pour into the funnel to the end of the process (nominal replay)
    ff, fp = res.get("funnel_final"), res.get("funnel_at_pour") or []
    travel = min((float(np.linalg.norm(ff - q)) for q in fp), default=None) if ff is not None else None
    sprobs = list(res.get("stage_grasped") or [])
    if travel is None:
        sprobs.append("no pour into the funnel to measure from")
    st.add("1.7", "Stage travel: the funnel ends at least 90 mm from where it was at each pour into it, moved by the stage only",
           travel is not None and travel >= STAGE_TRAVEL_MIN_MM and not res.get("stage_grasped"), r(travel, 1), STAGE_TRAVEL_MIN_MM, "mm", "; ".join(sprobs))
    return st
