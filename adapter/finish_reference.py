"""Third adapter pass: print STLs, arms (from the arm fit), travel packing, trajectories and process description."""
from __future__ import annotations
import itertools, json, math, os, shutil, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wetlab_verify import geom, schema

PIPE = Path(__file__).resolve().parents[1]
RES = Path(os.environ.get("WETLAB_REF_ROOT", Path(__file__).resolve().parents[1] / "private")).resolve()  # holds reference/ and private_reference/ (see README)
REF = RES / "reference/source/wetlab_cad_eval_reference/reference_solution"
WORK = PIPE / "work"
OUT = WORK / "reference_submission"
CACHE = WORK / "meshcache"
BAG = np.array([560.0, 360.0, 230.0])
PAD = 1.0
GAPS = []


def print_stls():
    asm = json.load(open(OUT / "assembly.json"))
    stls = {p.name.split("_")[0].replace("v2", ""): p for p in (REF / "printed_parts").rglob("*.stl")}
    for pid in asm["printed_parts"]:
        base = pid[:5]
        src = stls.get(base)
        if src is None:
            GAPS.append(f"{pid}: no packaged print STL; parts/{pid}_print.stl is the CAD body as modelled.")
            m = geom.load_mesh(OUT / "parts" / f"{pid}.step")
            m.export(OUT / "parts" / f"{pid}_print.stl")
            continue
        shutil.copy(src, OUT / "parts" / f"{pid}_print.stl")
        # build direction in the part frame: the part axis whose extent equals the STL's Z extent (others matching X/Y)
        ext_stl = geom.load_mesh(src).extents
        ext_step = geom.load_mesh(OUT / "parts" / f"{pid}.step").extents
        up = None
        for ax in range(3):
            rest = sorted(np.delete(ext_step, ax))
            if abs(ext_step[ax] - ext_stl[2]) < 0.6 and np.allclose(rest, sorted(ext_stl[:2]), atol=0.6):
                up = [0, 0, 0]
                up[ax] = 1
                if abs(ext_step[2] - ext_stl[2]) < 0.6 and ax != 2 and np.allclose(sorted(ext_step[:2]), sorted(ext_stl[:2]), atol=0.6):
                    up = [0, 0, 1]
                break
        if up is None:
            GAPS.append(f"{pid}: the packaged print STL is not an axis-aligned copy of the CAD body, so the build direction cannot be read from it; "
                        f"parts/{pid}_print.stl is the CAD body as modelled, build direction +Z of the part frame.")
            geom.load_mesh(OUT / "parts" / f"{pid}.step").export(OUT / "parts" / f"{pid}_print.stl")
            up = [0, 0, 1]
        if (OUT / "parts" / f"{pid}.modified").exists():
            # the part was changed by the adapter: its print STL is the changed body, turned so the build direction is +Z
            m = geom.load_mesh(OUT / "parts" / f"{pid}.step")
            ax = int(np.argmax(np.abs(up)))
            R = np.eye(4) if ax == 2 else geom.rot_axis([0, 1, 0] if ax == 0 else [1, 0, 0], -np.pi / 2 if ax == 0 else np.pi / 2)
            geom.transformed(m, R).export(OUT / "parts" / f"{pid}_print.stl")
        asm["printed_parts"][pid]["print_up"] = up
    for pid in asm["printed_parts"]:
        asm["printed_parts"][pid].setdefault("print_up", [0, 0, 1])
    json.dump(asm, open(OUT / "assembly.json", "w"), indent=1)


def rot_perms():
    """The 24 axis-aligned proper rotations."""
    out = []
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product((1, -1), repeat=3):
            R = np.zeros((3, 3))
            for i, (p, s) in enumerate(zip(perm, signs)):
                R[i, p] = s
            if abs(np.linalg.det(R) - 1) < 1e-9:
                out.append(R)
    return out


def best_yaw(verts, step=0.2):
    best = None
    for deg in np.arange(0, 90, step):
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        v = verts @ R.T
        ext = v.max(0) - v.min(0)
        vol = float(np.prod(ext))
        if best is None or vol < best[0] - 1e-6:
            best = (vol, R)
    return best[1]


def _try_pack(prepared):
    """Extreme-point packing with exact box-overlap tests. prepared: [(name, verts, Ryaw)] in placement order."""
    placed, out = [], {}
    eps = [np.zeros(3)]
    perms = rot_perms()
    for name, v1, Ry in prepared:
        e0 = v1.max(0) - v1.min(0)
        seen, best = set(), None
        for R in perms:
            ext = np.abs(R) @ e0 + PAD
            key = tuple(np.round(ext, 3))
            if key in seen:
                continue
            seen.add(key)
            for p in eps:
                hi = p + ext
                if (hi > BAG + 1e-9).any():
                    continue
                if any((np.minimum(hi, b1) - np.maximum(p, b0) > 1e-9).all() for b0, b1 in placed):
                    continue
                score = (round(float(hi[2]), 3), round(float(p[2]), 3), round(float(p[1]), 3), round(float(p[0]), 3))
                if best is None or score < best[0]:
                    best = (score, p, ext, R)
        if best is None:
            return None, name
        _, p, ext, R = best
        v2 = v1 @ R.T
        T = np.eye(4)
        T[:3, :3] = R @ Ry
        T[:3, 3] = p + PAD / 2 - v2.min(0)
        out[name] = T
        placed.append((p.copy(), p + ext))
        for ax in range(3):
            q = p.copy()
            q[ax] += ext[ax]
            # slide the new point toward the origin along the other two axes until it meets a box or the wall
            for other in range(3):
                if other == ax:
                    continue
                lim = 0.0
                for b0, b1 in placed:
                    o2 = 3 - ax - other
                    if b1[other] <= q[other] + 1e-9 and b0[ax] <= q[ax] < b1[ax] + 1e-9 and b0[o2] <= q[o2] < b1[o2] + 1e-9:
                        lim = max(lim, b1[other])
                q2 = q.copy()
                q2[other] = lim
                eps.append(q2)
            eps.append(q)
        eps = [e for e in eps if (e < BAG - 2).all()]
    return out, None


def pack(items):
    """items: [(name, verts Nx3 world)] -> {name: 4x4 packed_transform}."""
    prepared = []
    for name, v in items:
        vs = v[:: max(1, len(v) // 4000)]
        Ry = best_yaw(vs, 0.5)
        prepared.append((name, v @ Ry.T, Ry))
    ext = lambda t: t[1].max(0) - t[1].min(0)
    tot = sum(float(np.prod(ext(t))) for t in prepared)
    print("total bounding-box volume %.1f L of %.1f L" % (tot / 1e6, float(np.prod(BAG)) / 1e6))
    orders = [lambda t: -float(np.prod(ext(t))), lambda t: (-round(float(ext(t).max()) / 50), -float(np.prod(ext(t)))),
              lambda t: -float(np.sort(ext(t))[1] * np.sort(ext(t))[2]), lambda t: -float(ext(t).max()),
              lambda t: (-round(float(np.sort(ext(t))[0]) / 25), -float(np.prod(ext(t)))), lambda t: -float(np.sort(ext(t))[0])]
    fail = None
    for key in orders:
        out, fail = _try_pack(sorted(prepared, key=key))
        if out is not None:
            return out
    raise RuntimeError(f"packing failed at module {fail}")


def modules(arms=None):
    lib = schema.Library(PIPE / "task/library", CACHE)
    sub = schema.load_submission(OUT, lib, CACHE)
    I = sub.instances
    fast = {r["id"]: r for r in sub.fasteners}
    groups = {}
    def g(name, ids):
        groups.setdefault(name, []).extend(i for i in ids if i in I)
    # T-nuts stay in their rails; screws/nuts travel with the first clamped part
    assigned = {}
    def owner_of_tnut(t):
        best, bd = None, 1.0
        for r in (i for i in I.values() if i.category == "rail"):
            if geom.aabb_gap(r.bounds, I[t].bounds) < 1.0:
                d = geom.fcl_distance(I[t].obj, r.obj)[0]
                if d < bd:
                    best, bd = r.id, d
        return best
    units = {
        "carousel_base": ["TT-01", "servo_m45_01"],
        "carousel_deck": ["TT-02", "TT-03", "TT-04", "horn_02"],
        "scale_unit": ["WS-01", "loadcell_01", "WS-02"],
        "auger_head": ["DH-01", "DH-02", "horn_01", "servo_fb_01"],
        "stage_drive": ["ST-12", "servo_m45_02", "horn_03", "ST-13"],
        "connecting_rod": ["ST-14", "ST-15_1", "ST-15_2", "bearing_01", "bearing_02"],
    }
    for u, ids in units.items():
        g(u, ids)
        for i in ids:
            assigned[i] = u
    for i in I.values():
        if i.id in assigned or i.is_fastener:
            continue
        assigned[i.id] = i.id
        g(i.id, [i.id])
    for i in I.values():
        if not i.is_fastener:
            continue
        if i.category == "tnut":
            own = owner_of_tnut(i.id) or i.id
        else:
            own = None
            rows = [fast[i.id]] if i.id in fast else [r for r in fast.values() if r["receiver"] == i.id]
            for r in rows:
                for c in r["clamped"].split(";"):
                    if c in assigned:
                        own = assigned[c]
                        break
                if own:
                    break
            own = own or i.id
        own = assigned.get(own, own)
        assigned[i.id] = own
        g(own, [i.id])
    items = [(name, np.vstack([I[i].mesh.vertices for i in ids])) for name, ids in groups.items() if ids]
    arm_mod = {}
    if arms is not None:
        rng = np.random.default_rng(0)
        for n in arms.names:
            best = None
            lo, hi = arms.jnt_range[:, 0], arms.jnt_range[:, 1]
            pcs = arms.pieces(n)
            sub_v = [tm.vertices[::40] for _, _, tm in pcs]
            for k in range(400):
                q = lo + (hi - lo) * rng.random(6)
                q[0] = 0.0
                poses = arms.piece_poses(n, q, base_T=np.eye(4))
                v = np.vstack([sv @ poses[key][:3, :3].T + poses[key][:3, 3] for (key, _, _), sv in zip(pcs, sub_v)])
                Ry = best_yaw(v, 5.0)
                e = (v @ Ry.T).max(0) - (v @ Ry.T).min(0)
                vol = float(np.prod(e))
                if best is None or vol < best[0]:
                    best = (vol, q, None)
            vfull = np.vstack([m.vertices for m in arms.link_meshes_world(n, best[1], base_T=np.eye(4))])
            best = (best[0], best[1], vfull)
            arm_mod[n] = best
            items.append(("arm:" + n, best[2]))
            vv = best[2] @ best_yaw(best[2][::50], 0.5).T
            print("arm", n, "folded box", np.round(np.sort(vv.max(0) - vv.min(0))[::-1], 0).tolist(), "q", np.round(best[1], 2).tolist())
    T = pack(items)
    mods = [dict(name=name, instances=ids, packed_transform=np.round(T[name], 9).tolist()) for name, ids in groups.items() if ids]
    out = dict(bag_interior_mm=BAG.tolist(), modules=mods, arms={})
    for n, (vol, q, v) in arm_mod.items():
        out["arms"][n] = dict(q=np.round(q, 6).tolist(), packed_base_transform=np.round(T["arm:" + n], 9).tolist())
    json.dump(out, open(OUT / "modules.json", "w"), indent=1)
    GAPS.append(f"modules.json: the reference records no travel packing. Built one: {len(mods)} rigid modules (rails with their T-nuts, sub-assemblies, loose items) "
                "placed by a guillotine first-fit packer; arms folded to their smallest bounding box.")
    return len(mods)


def motion():
    """Copy the timed trajectories and translate the agent-side process description into the submission schema."""
    src = WORK / "arm"
    if not (src / "process.json").exists():
        return False
    dst = OUT / "trajectories"
    if dst.exists():
        shutil.rmtree(dst)
    shutil.copytree(src / "trajectories", dst)
    P = json.load(open(src / "process.json"))
    asm = json.load(open(OUT / "assembly.json"))
    beakers = {r["id"]: np.array(r["transform"])[:3, 3] for r in asm["instances"] if r["part"] == "labware/beaker_100mL_PP_EISCO"}
    def nearest(xy):
        return min(beakers, key=lambda k: float(np.linalg.norm(beakers[k][:2] - np.asarray(xy[:2]))))
    car = P["mechanisms"]["carousel"]
    objects = {"P1": nearest(car["P1_pocket_xy_by_deck"]["-22.5"]["task_frame_mm"]),
               "P2": nearest(car["P2_pocket_xy_by_deck"]["-22.5"]["task_frame_mm"]),
               "developer": nearest(P["stations"]["rack1_developer"]["task_frame_mm"]),
               "warm_water": nearest(P["stations"]["rack3_warm_water"]["task_frame_mm"]),
               "funnel": "funnel_01"}
    ids = {r["id"] for r in asm["instances"]}
    stands = {"rack1_developer": "RK-03_1", "rack3_warm_water": "RK-03_3"}
    for k, v in list(stands.items()):          # pick the stand actually under that beaker
        b = objects["developer" if "developer" in k else "warm_water"]
        loc = [r for r in csv_rows(OUT / "located.csv") if r["part"] == b]
        if loc:
            stands[k] = loc[0]["locating_part"]
    seat = {"carousel_pick": "TT-04", "scale": "WS-02", **stands}
    tgt = {"P1_on_scale": "P1", "P2_on_scale": "P2", "funnel": "funnel"}
    events, mechs = [], []
    for sname, st in P["steps"].items():
        for arm_name, evs in st["events"].items():
            for e in evs:
                rec = dict(step=sname, arm=arm_name, t=e["t"], type=e["type"], object=e["object"])
                if e["type"] in ("grasp", "release"):
                    rec["seat"] = seat[e["station"]]
                else:
                    rec["target"] = tgt[e["target"]]
                events.append(rec)
        for mv in st["mechanism_moves"]:
            if mv["mechanism"] == "carousel":
                if sname == "s1":
                    continue                    # the submission already starts with P1 indexed to the pick station
                mechs.append(dict(step=sname, name="carousel", t0=mv["t_start"], t1=mv["t_end"], delta=mv["to_deck_deg"] - mv["from_deck_deg"]))
            elif mv["mechanism"] == "stage":
                mechs.append(dict(step=sname, name="stage", t0=mv["t_start"], t1=mv["t_end"], delta=-float(mv["travel_mm"])))
    json.dump(dict(objects=objects, events=events, mechanisms=mechs), open(OUT / "process.json", "w"), indent=1)
    GAPS.append("Trajectories: anim_paths.json carries no timing and stops at the end of each pour. The 16 files were timed with a rest-to-rest law "
                "(targets 2 rad/s, 6 rad/s2, 60 rad/s3) and the returns built by reversing recorded segments (list in work/arm/process.json). "
                "The public SO-101 model stacks its links differently from the CAD arm (wrist-roll axis 7.4 mm off), so the recorded joint angles "
                "were corrected by a minimum-norm IK that keeps the gripper tool point on the planner's tool path (work/arm/REPORT.md).")
    GAPS.append("Scale pours (developer -> P1, warm water -> P2): the recorded pour paths let the pouring lip drift to 32-34 mm from the receiver's axis "
                "(opening radius 28 mm) above about 85 deg of tilt; the planner accepted them on the stream landing point. The trajectories move the held "
                "beaker horizontally during the pour (up to about 12-14 mm at full tilt, nothing at the start of the pour) so the lip stays inside the "
                "opening for the whole pour, ending 20 mm from the axis. anim_paths.json is not changed (details: work/arm/process.json, `assumptions`).")
    GAPS.append("process.json: P1/P2 pocket assignment, the grasp/release/pour event times and the mechanism timings come from bench_params.toml and the "
                "choices listed in work/arm/process.json. The submission starts with P1 already indexed to the pick station, so step s1 has no carousel move.")
    return True


def csv_rows(p):
    import csv
    return list(csv.DictReader(open(p)))


if __name__ == "__main__":
    print_stls()
    motion()
    arms = None
    try:
        from wetlab_verify import arm
        lib = schema.Library(PIPE / "task/library", CACHE)
        arms = arm.Arms(schema.load_submission(OUT, lib, CACHE))
    except schema.SubmissionError as e:
        print("no arms yet:", e)
    n = modules(arms)
    p = OUT / "ADAPTER_GAPS.md"
    p.write_text(p.read_text() + "\n".join(f"- {x}" for x in GAPS) + "\n")
    print("modules", n)
