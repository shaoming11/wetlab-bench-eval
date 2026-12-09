"""Stage 2: can a person assemble it (thread engagement, seating, hex-key / nut-driver access, nut retention, insertion)."""
from __future__ import annotations
import math
import numpy as np
import trimesh
from . import geom, joints, access
from .report import Stage, r
from .world import TableObstacle

ENGAGE_METAL = 0.6          # x d   : insert, tapped hole
ENGAGE_TNUT_MM = 1.2         # mm    : drop-in T-nut
TNUT_TAB_MM = 1.3            # a drop-in T-nut's thread continues through its tab, 1.3 mm above the modelled top face
ENGAGE_CLAMP_PRINT_MM = 2.0  # mm    : same receivers when the joint clamps a printed/plastic part
ENGAGE_PILOT = 1.5          # x d   : pilot hole in a printed part
SEAT_GAP_MM = 1.2
PIERCE_SLACK_MM = 1.0
POCKET_TURN_DEG = 30.0   # corner-to-flat: the orientation in which a hex nut needs the most room
POCKET_GAP_MM = 0.4         # a nut turned 30 deg whose flanks come this close to a wall cannot turn (printed pockets close up by about this much)
NUT_PASS_FRACTION = 1.0      # every nut must be held
INSERT_OFFSETS = (1.0, 2.0, 5.0, 10.0, 20.0, 40.0, 80.0)
INSERT_MAX_V = 2.0          # mm3 of new interference allowed along the insertion path
RECEIVER_CATS = {"tnut": ("tnut",), "nut": ("nut",), "nyloc": ("nut",), "insert": ("insert",)}


def thread_tube_engagement(sg, part_mesh):
    """Axial length (mm) over which the screw's thread flank (a thin tube just inside the major diameter) is inside material."""
    import manifold3d as m3
    r2, r1 = sg["d"] / 2 - 0.05, sg["d"] / 2 - 0.20
    tube = m3.Manifold.cylinder(sg["L"], r2, r2, 48) - m3.Manifold.cylinder(sg["L"], r1, r1, 48)
    T = geom.frame_from_z(sg["tip"], -sg["dir"])                     # cylinder z: 0..L from the tip to the seat
    tube = tube.transform(np.ascontiguousarray(T[:3, :4]))
    v = (tube ^ geom.to_manifold(part_mesh)).volume()
    return float(v / (math.pi * (r2 ** 2 - r1 ** 2)))


def seat_ring(sg):
    ring = trimesh.creation.annulus(r_min=sg["d"] / 2 + 0.35, r_max=sg["head_d"] / 2 - 0.05, height=0.02, sections=48)
    ring.apply_transform(geom.frame_from_z(sg["seat"], -sg["dir"]))
    return geom.fcl_obj(geom.fcl_bvh(ring))


def run(sub, order, arms=None) -> Stage:
    st = Stage("stage2", "Stage 2: can a person assemble it")
    I = sub.instances
    lib = sub.lib
    table = TableObstacle()
    arm_obs = {}
    if arms is not None:
        for n in arms.names:
            arm_obs["arm:" + n] = arms.base_obstacle(n)

    def obj_of(iid):
        return I[iid] if iid in I else arm_obs.get(iid)

    def obstacles_before(iid):
        ids, bench = order.before(iid)
        obs = [obj_of(j) for j in ids if obj_of(j) is not None and getattr(obj_of(j), "category", "") != "labware"]
        if bench:
            obs.append(table)
        return obs

    st.add("2.1", "Assembly sequence is complete and consistent", not order.problems, len(order.problems), 0, "problems",
           "; ".join(order.problems[:10]), order.problems)

    # ---- fastener schedule
    rows = {}
    probs = []
    for row in sub.fasteners:
        sid = row["id"]
        if sid not in I or I[sid].category != "screw":
            probs.append(f"fasteners.csv: '{sid}' is not a screw instance")
            continue
        if sid in rows:
            probs.append(f"fasteners.csv: screw '{sid}' listed twice")
            continue
        rt = row["receiver_type"]
        rec = obj_of(row["receiver"])
        if rt not in ("tnut", "nut", "nyloc", "insert", "tapped", "pilot") or rec is None:
            probs.append(f"{sid}: receiver '{row['receiver']}' / type '{rt}' is not valid")
            continue
        if rt == "pilot":
            # still measured by the later checks, but the schedule is not valid
            probs.append(f"{sid}: pilot holes are not allowed; a screw threads into a T-nut, nut, insert, or a tapped hole of a horn or the load cell")
        if rt in RECEIVER_CATS and rec.category not in RECEIVER_CATS[rt]:
            probs.append(f"{sid}: receiver {rec.id} is not a {rt}")
            continue
        if rt == "nyloc" and not rec.info.get("nyloc"):
            probs.append(f"{sid}: receiver {rec.id} is not a nyloc nut")
            continue
        if rt == "pilot" and rec.category != "printed":
            probs.append(f"{sid}: a pilot hole must be in a printed part")
            continue
        if rt == "tapped" and rec.category not in ("horn", "loadcell"):
            probs.append(f"{sid}: tapped holes exist only in library horns and the load cell")
            continue
        cl = [c for c in row["clamped"].replace(",", ";").split(";") if c.strip()]
        bad = [c for c in cl if obj_of(c.strip()) is None]
        if bad or not cl:
            probs.append(f"{sid}: clamped parts missing or unknown {bad}")
            continue
        rows[sid] = dict(row=row, rec=rec, clamped=[obj_of(c.strip()) for c in cl])
    for i in I.values():
        if i.category == "screw" and i.id not in rows and not any(i.id in p for p in probs):
            probs.append(f"screw {i.id} is not in fasteners.csv")
    used = {}
    for sid, x in rows.items():
        if x["row"]["receiver_type"] in RECEIVER_CATS:
            if x["rec"].id in used:
                probs.append(f"receiver {x['rec'].id} is used by both {used[x['rec'].id]} and {sid}")
            used[x["rec"].id] = sid
    st.add("2.2", "Fastener schedule: one valid row per screw", not probs, len(probs), 0, "problems", "; ".join(probs[:10]), probs)

    eng_items, seat_items, acc_items, nut_items = [], [], [], []
    bvh_cache = {}
    min_margin, min_swing = None, None
    for sid in sorted(rows):
        x = rows[sid]
        s, rec, rt = I[sid], x["rec"], x["row"]["receiver_type"]
        sg = joints.screw_geo(s)
        printed_clamp = any(getattr(c, "category", "") in ("printed", "arm") for c in x["clamped"])
        # -- engagement
        if rt in RECEIVER_CATS:
            p, z, lo, hi = joints.receiver_axis(rec)
            if rt == "tnut":
                hi += TNUT_TAB_MM
            a = joints.axial_overlap(sg, p, z, lo, hi)
            coax = a["lateral"] <= joints.COAXIAL_OFFSET_MM and a["angle"] <= joints.COAXIAL_ANGLE_DEG
            if rt == "tnut":
                need = ENGAGE_TNUT_MM
                ok = coax and a["overlap"] >= need - 1e-6
                rule = f">= {need:.2f} mm"
            elif rt in ("nut", "nyloc"):
                need = hi - lo
                ok = coax and a["overlap"] >= need - 0.05
                rule = "through the whole nut" + (" and its nylon ring" if rt == "nyloc" else "")
            else:
                need = ENGAGE_CLAMP_PRINT_MM if printed_clamp else min(ENGAGE_METAL * sg["d"], hi - lo)
                ok = coax and a["overlap"] >= need - 1e-6
                rule = f">= {need:.2f} mm"
            eng = a["overlap"]
            det = f"offset {a['lateral']:.2f} mm, angle {a['angle']:.1f} deg" if not coax else ""
        else:
            need = (ENGAGE_PILOT if rt == "pilot" else ENGAGE_METAL) * sg["d"]
            try:
                eng = thread_tube_engagement(sg, rec.mesh)
                ok, det = eng >= need - 1e-6, ""
            except geom.GeometryError as e:
                eng, ok, det = 0.0, False, f"{rec.id}: {e}"
            rule = f">= {need:.2f} mm"
        margin = eng - need
        min_margin = margin if min_margin is None else min(min_margin, margin)
        eng_items.append(dict(id=sid, receiver=rec.id, type=rt, engagement_mm=r(eng, 2), required=rule, passed=bool(ok), detail=det))
        # -- clamped parts are pierced and the head seats
        ring = seat_ring(sg)
        gaps, pier = [], []
        for c in x["clamped"]:
            g, _, _ = geom.fcl_distance(ring, c.obj)
            gaps.append(max(g, 0.0))
            pier.append(joints.pierced_by(sg, c))
        seat_ok = min(gaps) <= SEAT_GAP_MM
        pier_ok = max(pier) <= sg["d"] / 2 + PIERCE_SLACK_MM
        seat_items.append(dict(id=sid, seat_gap_mm=r(min(gaps), 2), shank_to_hole_wall_mm=r(max(pier), 2), passed=bool(seat_ok and pier_ok)))
        # -- tool access
        obs = [o for o in obstacles_before(sid) if o.id != sid]
        acc = access.key_access(sg, lib, obs, bvh_cache, engagement=eng)
        min_swing = acc["max_swing_deg"] if min_swing is None else min(min_swing, acc["max_swing_deg"])
        acc_items.append(dict(id=sid, tool=acc["tool"], best_end=acc["best_end"], max_swing_deg=acc["max_swing_deg"],
                              short=acc["ends"]["short"], long=acc["ends"]["long"], passed=acc["passed"]))
        # -- nut retention
        if rt in ("nut", "nyloc"):
            mode = x["row"]["nut_retention"]
            others = [o for o in obs if o.id != rec.id]
            res = dict(id=rec.id, screw=sid, mode=mode)
            if mode == "pocket":
                res.update(pocket_test(rec, others))
            elif mode == "driver":
                res.update(driver_test(sg, rec, lib, others, bvh_cache))
            elif mode == "pliers":
                res.update(pliers_test(sg, rec, lib, others, bvh_cache))
            else:
                res.update(passed=False, detail="nut_retention must be 'pocket', 'driver' or 'pliers'")
            nut_items.append(res)

    def summarize(cid, name, items, measured, thr, unit):
        bad = [i["id"] for i in items if not i["passed"]]
        st.add(cid, name, not bad and bool(items) or (not bad and not rows and False), measured, thr, unit,
               (f"{len(bad)} of {len(items)} fail: " + ", ".join(bad[:12])) if bad else f"{len(items)} checked", items)

    summarize("2.3", "Thread engagement", eng_items, r(min_margin, 2), 0.0, "mm min margin")
    summarize("2.4", "Screw heads seat on the clamped parts and shanks pass through them", seat_items,
              r(max([i["seat_gap_mm"] for i in seat_items], default=None), 2), SEAT_GAP_MM, "mm max seat gap")
    summarize("2.5", "Hex-key access at the installation step (real L-key, swing and withdrawal)", acc_items,
              r(min_swing, 1), access.MIN_SWING_DEG, "deg min swing")
    if nut_items:
        good = sum(1 for n in nut_items if n["passed"])
        frac = good / len(nut_items)
        bad = [n["id"] for n in nut_items if not n["passed"]]
        st.add("2.6", "Nuts are captive in a pocket or reachable with the nut driver or the pliers", frac >= NUT_PASS_FRACTION - 1e-9,
               r(frac, 3), NUT_PASS_FRACTION, "fraction of nuts held", (f"{len(bad)} of {len(nut_items)} not held: " + ", ".join(bad[:12])) if bad else f"{len(nut_items)} checked", nut_items)
    else:
        st.add("2.6", "Nuts are captive in a pocket or reachable with the nut driver or the pliers", True, 1.0, NUT_PASS_FRACTION, "fraction of nuts held", "no nuts used")

    # ---- insertion paths of non-fastener parts
    ins_items = []
    for iid, inst in sorted(I.items()):
        if inst.is_fastener or inst.category == "labware" or iid not in order.pos:
            continue
        d = order.insert_dir.get(iid, np.array([0.0, 0.0, -1.0]))
        obs = [o for o in obstacles_before(iid)]
        ins_items.append(dict(id=iid, **insertion_test(inst, d, obs)))
    for sub_name, target, si, d in order.mount_events():
        ids, bench = order.present_at_mount(target, si)
        obs = [obj_of(j) for j in ids if obj_of(j) is not None and getattr(obj_of(j), "category", "") != "labware"]
        if bench:
            obs.append(table)
        res = dict(passed=True, blocker=None, offset_mm=None, interference_mm3=0.0, direction=np.round(d, 3).tolist())
        for j in order.members(sub_name, si):
            m = obj_of(j)
            if m is None or getattr(m, "is_fastener", False) or getattr(m, "category", "") == "labware":
                continue
            rj = insertion_test(m, d, obs)
            if not rj["passed"]:
                res = dict(rj, member=j)
                break
        ins_items.append(dict(id=f"mount:{sub_name}", **res))
    bad = [i["id"] for i in ins_items if not i["passed"]]
    st.add("2.7", "Every part reaches its place along its insertion direction", not bad, len(bad), 0, "blocked parts",
           (", ".join(f"{i['id']} (by {i['blocker']} at {i['offset_mm']} mm)" for i in ins_items if not i["passed"]))[:600], ins_items)
    return st


def pocket_test(nut, others):
    """A captive nut cannot turn: rotated +-30 deg about its thread axis its flanks must touch or cut into the surrounding parts.

    Only the middle half of the nut's height is tested, so the surface the nut rests on (which every nut has) does not
    count: only walls beside the nut can stop it."""
    p, z, lo, hi = joints.receiver_axis(nut)
    near = [o for o in others if geom.aabb_gap(o.bounds, nut.bounds) <= 1.0 and getattr(o, "category", "") != "screw"]
    mid = p + z * (lo + hi) / 2
    F = geom.frame_from_z(mid, z)
    S = F @ np.diag([1.0, 1.0, 0.5, 1.0]) @ np.linalg.inv(F)          # keep only the middle half of the nut's height
    core = geom.transformed(nut.mesh, S)
    gaps = []
    for sign in (1, -1):
        T = geom.translation(p) @ geom.rot_axis(z, math.radians(sign * POCKET_TURN_DEG)) @ geom.translation(-p)
        obj = geom.fcl_obj(geom.fcl_bvh(geom.transformed(core, T)))
        g = 1e9
        for o in near:
            g = min(g, 0.0 if geom.fcl_collide(obj, o.obj) else max(geom.fcl_distance(obj, o.obj)[0], 0.0))
        gaps.append(g)
    ok = max(gaps) <= POCKET_GAP_MM
    return dict(turned_gap_mm=[r(min(g, 99.0), 2) for g in gaps], passed=bool(ok),
                detail="" if ok else "the nut can turn in at least one direction")


def driver_test(sg, nut, lib, others, bvh_cache):
    af = float(nut.info["across_flats"])
    key, tool = access.driver_for(lib, af)
    if key is None:
        raise RuntimeError(f"toolkit has no nut driver for {af} mm across flats")
    if key not in bvh_cache:
        bvh_cache[key] = geom.fcl_bvh(lib.tool_mesh(key))
    p, z, lo, hi = joints.receiver_axis(nut)
    a, b = p + lo * z, p + hi * z
    # face of the nut nearest the screw head; the driver comes from the other side along the screw direction
    face = a if (a - sg["seat"]) @ sg["dir"] < (b - sg["seat"]) @ sg["dir"] else b
    obj = geom.fcl_obj(bvh_cache[key])
    near = [o for o in others if o.id != nut.id]
    for pull in (0.3, 5.0, 10.0, 15.0, 20.0):
        geom.fcl_set(obj, geom.frame_from_z(face + sg["dir"] * pull, sg["dir"]))
        for o in near:
            if geom.aabb_gap(o.bounds, np.array([face - 240, face + 240])) > 0:
                continue
            if geom.fcl_collide(obj, o.obj):
                return dict(tool=key, passed=False, detail=f"nut driver blocked by {o.id} ({pull:.1f} mm from seated)")
    return dict(tool=key, passed=True, detail="")


def pliers_test(sg, nut, lib, others, bvh_cache):
    """Long-nose pliers grip the nut on two opposite flats, coming in sideways (in the plane of the nut) along those flats.
    Any of the six directions may be used; the pliers must be free of every installed part when gripping and when pulled back 12 mm."""
    af = float(nut.info["across_flats"])
    key = next((k for k, t in lib.tools.items() if t["type"] == "pliers" and abs(t["across_flats"] - af) < 1e-6), None)
    if key is None:
        raise RuntimeError(f"toolkit has no pliers for {af} mm across flats")
    if key not in bvh_cache:
        bvh_cache[key] = geom.fcl_bvh(lib.tool_mesh(key))
    obj = geom.fcl_obj(bvh_cache[key])
    p, z, lo, hi = joints.receiver_axis(nut)
    mid = p + z * (lo + hi) / 2
    # flats of the library nut: found from its mesh (the across-flats direction is where its outline is narrowest)
    lm = nut.local_mesh
    ang0 = min(range(0, 60), key=lambda a: float(np.ptp(lm.vertices[:, :2] @ np.array([-math.sin(math.radians(a)), math.cos(math.radians(a))]))))
    near = [o for o in others if o.id != nut.id and geom.aabb_gap(o.bounds, np.array([mid - 125, mid + 125])) == 0]
    blocked_by = None
    for k in range(6):
        a = math.radians(ang0 + 60 * k)
        R = nut.T[:3, :3] @ geom.rot_axis([0, 0, 1], a)[:3, :3]
        ok = True
        for pull in (0.0, 4.0, 8.0, 12.0):
            T = np.eye(4)
            T[:3, :3] = R
            T[:3, 3] = mid - R[:, 0] * pull
            geom.fcl_set(obj, T)
            for o in near:
                if geom.fcl_collide(obj, o.obj):
                    ok, blocked_by = False, o.id
                    break
            if not ok:
                break
        if ok:
            return dict(tool=key, direction_deg=ang0 + 60 * k, passed=True, detail="")
    return dict(tool=key, passed=False, detail=f"pliers blocked from all six directions (e.g. by {blocked_by})")


def insertion_test(inst, d, obstacles):
    near = [o for o in obstacles if geom.aabb_gap(o.bounds, np.array([inst.bounds[0] - 81, inst.bounds[1] + 81])) == 0]
    base = {}
    obj = geom.fcl_obj(geom.fcl_bvh(inst.mesh))
    for off in INSERT_OFFSETS:
        T = geom.translation(-d * off)
        geom.fcl_set(obj, T)
        moved = None
        for o in near:
            b = np.array([inst.bounds[0] - d * off, inst.bounds[1] - d * off])
            if {getattr(o, "category", ""), inst.category} == {"servo", "horn"}:
                continue                                        # horn sliding onto the servo spline (library fit)
            if geom.aabb_gap(np.array([b.min(0), b.max(0)]), o.bounds) > 0 or not geom.fcl_collide(obj, o.obj):
                continue
            if moved is None:
                moved = geom.transformed(inst.mesh, T)
            try:
                if o.id not in base:
                    base[o.id] = geom.intersection(inst.mesh, o.mesh)[0] if geom.aabb_gap(inst.bounds, o.bounds) == 0 else 0.0
                v = geom.intersection(moved, o.mesh)[0] - base[o.id]
            except geom.GeometryError:
                v = float("inf")
            if v > INSERT_MAX_V:
                return dict(direction=np.round(d, 3).tolist(), passed=False, blocker=o.id, offset_mm=off,
                            interference_mm3=None if v == float("inf") else r(v, 1))
    return dict(direction=np.round(d, 3).tolist(), passed=True, blocker=None, offset_mm=None, interference_mm3=0.0)
