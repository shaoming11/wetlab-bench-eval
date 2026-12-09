"""Second adapter pass: gap fills that need geometry, fasteners.csv, located.csv, assembly_sequence.json.

Run after build_reference_submission.py.  Uses the verifier's own geometry functions so the derived schedule
is exactly what the verifier will re-derive.
"""
from __future__ import annotations
import csv, json, math, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wetlab_verify import geom, schema, joints, stage2

PIPE = Path(__file__).resolve().parents[1]
WORK = PIPE / "work"
OUT = WORK / "reference_submission"
CACHE = WORK / "meshcache"
CAROUSEL_AXIS_TASK = np.array([807.9 - 450, 523.5 - 321, 0.0])
GAPS = []


def rotz_about(p, deg):
    return geom.translation(p) @ geom.rot_axis([0, 0, 1], math.radians(deg)) @ geom.translation(-np.asarray(p))


def load():
    lib = schema.Library(PIPE / "task/library", CACHE)
    return lib, schema.load_submission(OUT, lib, CACHE)


def save_asm(asm):
    json.dump(asm, open(OUT / "assembly.json", "w"), indent=1)


def seat_screw(lib, part_key, axis_pt, clamp_meshes, z_start):
    """Lower a screw (axis -Z) from z_start until its head touches the clamped parts; return seat z."""
    mesh = lib.mesh(part_key)
    obj = geom.fcl_obj(geom.fcl_bvh(mesh))
    objs = [geom.fcl_obj(geom.fcl_bvh(m)) for m in clamp_meshes]
    z = z_start
    while z > z_start - 30:
        geom.fcl_set(obj, geom.translation([axis_pt[0], axis_pt[1], z - 0.05]))
        if any(geom.fcl_collide(obj, o) for o in objs):
            return z
        z -= 0.05
    raise RuntimeError("screw never seats")


def gap_fills():
    lib, sub = load()
    asm = sub.assembly
    rec = {r["id"]: r for r in asm["instances"]}
    I = sub.instances
    # (a) drop as-built illustration items that are not part of the initial process state
    for iid, why in (("beaker_01", "the CAD shows a beaker on the scale; in the task's initial state the scale is empty (P1 and P2 start in the carousel)"),
                     ("stir_rod_01", "REF-ROD is a loose glass rod, not used by the process")):
        if iid in rec:
            asm["instances"].remove(rec[iid])
            GAPS.append(f"Left out {iid}: {why}.")
    # (b) the carousel horn turns with the deck
    h = rec["horn_02"]
    h["transform"] = (rotz_about(CAROUSEL_AXIS_TASK, -22.5) @ np.array(h["transform"])).tolist()
    GAPS.append("horn_02 (carousel servo horn) rotated -22.5 deg with the deck so its tapped holes stay aligned with TT-03/TT-02.")
    # (c) ST-13 crank screws: known gap, they sit 29 mm in Y from the crank's counterbored holes
    crank = I["ST-13"].mesh
    for k in range(5, 9):
        r = rec[f"scr_M3x8_{k:02d}"]
        T = np.array(r["transform"])
        x = 5.0 if T[0, 3] > 0 else -5.0
        y = T[1, 3] + 29.0
        y = -239.0 if abs(y + 239.0) < abs(y + 249.0) else -249.0
        z = seat_screw(lib, "fasteners/SHCS_ISO4762_M3x8", (x, y), [crank], 60.0)
        T[:3, 3] = [x, y, z]
        r["transform"] = T.tolist()
    GAPS.append("ST-13 crank: the four SHCS M3x8 sit 29 mm in Y from the crank's holes in the CAD (documented gap). Moved onto the crank's four counterbored holes over horn_03's tapped holes and lowered until the heads seat.")
    GAPS.append("PS-01: its two horizontal SHCS M5x12 reach 0.2 mm into the modelled 3.8 mm T-nut block (1.5 mm of thread counting the T-nut's tab). "
                "Kept exactly as the CAD has them (participant: acceptable); the T-nut engagement rule was set from them.")
    save_asm(asm)
    # (d) deck screws: 4 hidden SHCS M3x12 '(deck)' parked off the table in the CAD -> horn_02 tapped holes through TT-02/TT-03
    lib, sub = load()
    I = sub.instances
    horn = I["horn_02"]
    holes = []
    for a in range(4):
        ang = math.radians(45 + 90 * a)
    # horn tapped holes: 4 on a 14 mm bolt circle; find them from the mesh (vertices at r~1.25 around hole axes)
    v = horn.local_mesh.vertices
    rad = np.linalg.norm(v[:, :2], axis=1)
    cand = v[(rad > 5.5) & (rad < 8.5)]
    ang = np.degrees(np.arctan2(cand[:, 1], cand[:, 0]))
    centres = []
    for q in range(4):
        sel = cand[((ang - ang.min()) // 90).astype(int) % 4 == q] if False else None
    # simpler: cluster by nearest of the 4 points at r=7 found by k-means on angle
    pts = cand[:, :2]
    seeds = [pts[0]]
    for _ in range(3):
        d = np.min([np.linalg.norm(pts - s, axis=1) for s in seeds], axis=0)
        seeds.append(pts[np.argmax(d)])
    seeds = np.array(seeds)
    for _ in range(10):
        lab = np.argmin([np.linalg.norm(pts - s, axis=1) for s in seeds], axis=0)
        seeds = np.array([(pts[lab == k].min(0) + pts[lab == k].max(0)) / 2 for k in range(4)])
    n = 0
    for c in seeds:
        pw = (horn.T @ np.array([c[0], c[1], 0, 1]))[:3]
        try:
            z = seat_screw(lib, "fasteners/SHCS_ISO4762_M3x12", pw[:2], [I["TT-02"].mesh, I["TT-03"].mesh], 75.0)
        except RuntimeError:
            continue
        n += 1
        T = geom.translation([pw[0], pw[1], z])
        sub.assembly["instances"].append(dict(id=f"scr_M3x12_{n:02d}", part="fasteners/SHCS_ISO4762_M3x12", transform=T.tolist()))
    GAPS.append(f"Deck screws: the CAD keeps four hidden 'SHCS M3x12 (deck)' parked off the table. Placed {n} of them on horn_02's tapped holes "
                "through the coaxial holes of TT-02 and TT-03, lowered until the heads seat on the deck.")
    save_asm(sub.assembly)


def _seat_along(lib, part_key, R, start, direction, clamp_meshes, travel=40.0):
    """Advance a screw (rotation R, origin `start`) along `direction` until its head lands on the clamped parts."""
    mesh = lib.mesh(part_key)
    obj = geom.fcl_obj(geom.fcl_bvh(mesh))
    objs = [geom.fcl_obj(geom.fcl_bvh(m)) for m in clamp_meshes]
    T = np.eye(4)
    T[:3, :3] = R
    s, free_seen = 0.0, False
    while s < travel:
        T[:3, 3] = np.asarray(start) + np.asarray(direction) * (s + 0.05)
        geom.fcl_set(obj, T)
        hit = any(geom.fcl_collide(obj, o) for o in objs)
        if hit and free_seen:
            T[:3, 3] = np.asarray(start) + np.asarray(direction) * s
            return T.copy()
        free_seen = free_seen or not hit
        s += 0.05
    raise RuntimeError("screw never seats")


def add_missing_fasteners():
    """Fasteners the CAD omits, placed only where a clearance hole in the printed part fixes the position."""
    lib, sub = load()
    I, asm = sub.instances, sub.assembly
    def add(iid, part, T):
        asm["instances"].append(dict(id=iid, part=part, transform=np.asarray(T).tolist()))
    n = {"tn": 8, "m4x8": 0, "m4x12": 0}
    # tie plates: two 4.5 mm holes each, horizontal, into the side slot of a Y rail -> M4 T-nut + SHCS M4x8
    for part_id, rail_id, sign, ys in (("RK-04", "rail_03", +1.0, (59.0, 269.0)), ("TT-05", "rail_04", -1.0, (109.0, 279.0))):
        rail, plate = I[rail_id], I[part_id]
        face_x = rail.bounds[0][0] if sign > 0 else rail.bounds[1][0]
        d = np.array([sign, 0.0, 0.0])
        for y in ys:
            n["tn"] += 1
            Tn = np.eye(4)
            Tn[:3, 2], Tn[:3, 0] = -d, [0, 1, 0]
            Tn[:3, 1] = np.cross(Tn[:3, 2], Tn[:3, 0])
            Tn[:3, 3] = [face_x + 1.8 * sign, y, 10.0]
            add(f"tnut_M4_{n['tn']:02d}", "fasteners/T-nut_2020_drop-in_M4", Tn)
            R = Tn[:3, :3].copy()
            Ts = _seat_along(lib, "fasteners/SHCS_ISO4762_M4x8", R, [face_x - 40.0 * sign, y, 10.0], d, [plate.mesh], travel=60.0)
            n["m4x8"] += 1
            add(f"scr_M4x8_{n['m4x8']:02d}", "fasteners/SHCS_ISO4762_M4x8", Ts)
    GAPS.append("Tie plates RK-04 and TT-05: REFERENCE.md says they bolt into the Y rails' side slots and each has two 4.5 mm holes there, but the CAD has no "
                "screws or T-nuts. Added 2 x (M4 T-nut + SHCS M4x8) per plate on those hole axes. M4x8 is new in the library: with the 4 mm flange an M4x12 would "
                "bottom on the rail core.")
    # scale: pan to load cell (two 4.4 mm holes in the pan floor), load cell to saddle (two 4.4 mm holes under the cell's fixed end)
    Rdown = np.eye(3)
    for x in (165.0, 175.0):
        Ts = _seat_along(lib, "fasteners/SHCS_ISO4762_M4x8", Rdown, [x, 85.7, 90.0], [0, 0, -1.0], [I["WS-02"].mesh])
        n["m4x8"] += 1
        add(f"scr_M4x8_{n['m4x8']:02d}", "fasteners/SHCS_ISO4762_M4x8", Ts)
    Rup = np.diag([1.0, -1.0, -1.0])
    try:
        for x in (111.0, 121.0):
            Ts = _seat_along(lib, "fasteners/SHCS_ISO4762_M4x12", Rup, [x, 85.8, 15.0], [0, 0, 1.0], [I["WS-01"].mesh])
            n["m4x12"] += 1
            add(f"scr_M4x12_{n['m4x12']:02d}", "fasteners/SHCS_ISO4762_M4x12", Ts)
        GAPS.append("Scale: added 2 x SHCS M4x8 through the pan WS-02 into the load cell and 2 x SHCS M4x12 up through the saddle WS-01 into the cell's fixed end, "
                    "on the 4.4 mm holes the printed parts already have (the library load cell is a plain bar; its M4 holes are tapped).")
    except RuntimeError:
        GAPS.append("Scale: added 2 x SHCS M4x8 through the pan WS-02 into the load cell. The saddle's holes under the cell gave no seat; the cell is declared located in WS-01.")
    save_asm(asm)


def add_nut_pockets():
    """Reference fix (participant, 2026-12-07): give the auger-servo nyloc nuts that sit against a DH-01 wall a real hex pocket.

    A boss (outer radius 5.0 mm, hex hole 5.7 mm across flats, as tall as the nut) is fused to DH-01 around each such nut,
    trimmed where it would enter the servo or the auger screw's path into the head.  Only parts/DH-01.step of the SUBMISSION changes; the reference CAD is untouched."""
    import math
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
    from OCP.gp import gp_Pnt, gp_Vec
    lib, sub = load()
    I = sub.instances
    dh = I["DH-01"]
    shape = geom.read_step(OUT / "parts" / "DH-01.step")
    servo_local = geom.shape_transformed(geom.read_step(lib.root / (I["servo_fb_01"].part + ".step")), np.linalg.inv(dh.T) @ I["servo_fb_01"].T)
    # clearance cylinder along the auger axis: the screw's flange (radius 11 mm) plus 0.5 mm, the full length of the head
    hT = np.linalg.inv(dh.T) @ I["horn_01"].T
    bore = geom.shape_transformed(BRepPrimAPI_MakeCylinder(11.5, 400.0).Shape(), hT @ geom.translation([0, 0, -200.0]))
    done = []
    for nut in sorted((i for i in I.values() if i.category == "nut" and i.info.get("nyloc")), key=lambda i: i.id):
        if geom.aabb_gap(nut.bounds, dh.bounds) > 0.5 or geom.fcl_distance(nut.obj, dh.obj)[0] > 0.1 \
                or geom.fcl_distance(nut.obj, I["servo_fb_01"].obj)[0] > 3.0:
            continue
        h = float(nut.local_mesh.bounds[1][2] - nut.local_mesh.bounds[0][2])
        lm = nut.local_mesh
        a0 = min(range(0, 60), key=lambda a: float(np.ptp(lm.vertices[:, :2] @ np.array([-math.sin(math.radians(a)), math.cos(math.radians(a))]))))
        rr = 5.7 / math.sqrt(3)
        poly = BRepBuilderAPI_MakePolygon()
        for k in range(6):
            a = math.radians(a0 + 30 + 60 * k)
            poly.Add(gp_Pnt(rr * math.cos(a), rr * math.sin(a), -1.0))
        poly.Close()
        hexp = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(poly.Wire()).Face(), gp_Vec(0, 0, h + 2.0)).Shape()
        # only the nuts that already sit beside a DH-01 wall (the ones no tool can reach); the others stay open for driver / pliers
        ring = geom.shape_transformed(BRepAlgoAPI_Cut(BRepPrimAPI_MakeCylinder(5.0, h).Shape(), BRepPrimAPI_MakeCylinder(3.4, h).Shape()).Shape(),
                                      np.linalg.inv(dh.T) @ nut.T)
        if geom.intersection(geom.tessellate(ring), dh.local_mesh)[0] < 0.5:
            continue
        # the boss stands on the DH-01 face the nut bears on and is sunk 0.3 mm into it so the two fuse into one solid
        cyl = geom.shape_transformed(BRepPrimAPI_MakeCylinder(5.0, h + 0.6).Shape(), geom.translation([0, 0, -0.3]))
        boss = BRepAlgoAPI_Cut(cyl, hexp).Shape()
        boss = geom.shape_transformed(boss, np.linalg.inv(dh.T) @ nut.T)
        boss = BRepAlgoAPI_Cut(boss, servo_local).Shape()
        boss = BRepAlgoAPI_Cut(boss, bore).Shape()            # keep the auger screw's way into the head clear
        shape = BRepAlgoAPI_Fuse(shape, boss).Shape()
        done.append(nut.id)
    if done:
        geom.write_step(shape, OUT / "parts" / "DH-01.step")
        (OUT / "parts" / "DH-01.modified").write_text("hex pockets added around " + ", ".join(done) + "\n")
        GAPS.append("REFERENCE FIX (participant's decision 2026-12-07): DH-01 gets a hex-pocket boss (outer radius 5.0 mm, 5.7 mm across flats, nut height) "
                    f"around {', '.join(done)}, the auger-servo nyloc nuts that could neither be held by a tool nor were captive (0.75 mm corner clearance). "
                    "Changed in the submission's parts/DH-01.step and its print STL only; the supplied reference CAD is untouched and should be updated to match.")
    return done


def derive_schedule(arms=None):
    lib, sub = load()
    I = sub.instances
    struct = [i for i in I.values() if not i.is_fastener and i.category != "labware"]
    arm_obs = [arms.base_obstacle(n) for n in arms.names] if arms else []
    recv = [i for i in I.values() if i.category in ("nut", "tnut", "insert")]
    rows, joint_of = [], {}
    pending_nuts = []
    for s in sorted((i for i in I.values() if i.category == "screw"), key=lambda i: i.id):
        sg = joints.screw_geo(s)
        best = None
        for rc in recv:
            if np.linalg.norm(rc.T[:3, 3] - sg["seat"]) > 45:
                continue
            p, z, lo, hi = joints.receiver_axis(rc)
            a = joints.axial_overlap(sg, p, z, lo, hi)
            if a["lateral"] < 0.6 and a["angle"] < 2 and a["interval"][1] > 0 and (best is None or a["overlap"] > best[1]["overlap"]):
                best = (rc, a)
        box = np.array([np.minimum(sg["seat"], sg["tip"]) - 2, np.maximum(sg["seat"], sg["tip"]) + 2])
        pier = []
        for o in struct + arm_obs:
            if geom.aabb_gap(o.bounds, box) > 0:
                continue
            if joints.pierced_by(sg, o) < sg["d"] / 2 + 0.8:
                pier.append(o)
        rtype, rid, clamped = None, None, []
        if best is not None:
            rc = best[0]
            rid = rc.id
            rtype = "tnut" if rc.category == "tnut" else ("nyloc" if rc.info.get("nyloc") else "nut")
            t1 = max(best[1]["interval"][0], 0.2)
            clamped = [o for o in pier if not (rc.category == "tnut" and o.category == "rail")
                       and joints.pierced_by(sg, o, 0.0, t1) < sg["d"] / 2 + 0.8]
        else:
            thr = []
            for o in pier:
                if o.category in ("printed", "horn", "loadcell"):
                    try:
                        e = stage2.thread_tube_engagement(sg, o.mesh)
                    except geom.GeometryError:
                        e = 0.0
                    if e > 0.5:
                        thr.append((e, o))
            if thr:
                e, o = max(thr, key=lambda t: t[0])
                rid, rtype = o.id, ("pilot" if o.category == "printed" else "tapped")
                clamped = [q for q in pier if q.id != o.id and joints.pierced_by(sg, q, 0.0, max(sg["L"] - e, 0.2)) < sg["d"] / 2 + 0.8]
        if rid is None:
            GAPS.append(f"{s.id}: no receiving thread could be identified in the CAD; left out of fasteners.csv.")
            continue
        ret = "n/a"
        if rtype in ("nut", "nyloc"):
            others = [o for o in struct if o.id != rid]
            ret = "pocket" if stage2.pocket_test(I[rid], others)["passed"] else "driver"
            pending_nuts.append(s.id)
        rows.append(dict(id=s.id, receiver=rid, receiver_type=rtype, clamped=";".join(c.id for c in clamped), nut_retention=ret))
        joint_of[s.id] = dict(receiver=rid, clamped=[c.id for c in clamped])
    with open(OUT / "fasteners.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["id", "receiver", "receiver_type", "clamped", "nut_retention"])
        w.writeheader()
        w.writerows(rows)
    return joint_of


def sequence_and_located(joint_of, arms=None):
    lib, sub = load()
    I = sub.instances
    used = set()
    scr_by_part = {}
    for sid, j in joint_of.items():
        for c in j["clamped"]:
            scr_by_part.setdefault(c, []).append(sid)

    def joint(*parts, extra=()):
        """receivers first, then the parts, then the screws that clamp them (and their nuts)."""
        scr = sorted({s for p in parts for s in scr_by_part.get(p, []) if s not in used})
        rec = [joint_of[s]["receiver"] for s in scr if I[joint_of[s]["receiver"]].is_fastener]
        tn = [r for r in rec if I[r].category == "tnut"]
        nuts = [r for r in rec if I[r].category != "tnut"]
        out = [x for x in tn + list(parts) + list(extra) + nuts + scr if x not in used]
        used.update(out)
        return out

    steps = []
    placed = set()
    def step(name, add, scope="bench", mount=None, insert_dir=None):
        add = [a for a in dict.fromkeys(add) if a in I or a.startswith("arm:")]
        add = [a for a in add if a not in placed]
        placed.update(add)
        st = dict(name=name, scope=scope, add=add)
        if mount:
            st["mount"] = mount
        if insert_dir:
            st["insert_dir"] = insert_dir
        steps.append(st)

    hold = ["scr_M5x25_02", "nyloc_M5_01", "scr_M5x25_01", "nut_M5_01", "scr_M3x25_01", "scr_M3x25_02", "nut_M3_01", "nut_M3_02"]
    used.update(hold)
    rails = [f"rail_{k:02d}" for k in (1, 2, 3, 4, 6, 7, 8)]
    used.update(rails)
    add = list(rails)
    for b in sorted(i for i in I if i.startswith("bracket_")):
        add += joint(b)
    add += [t for t in ("tnut_M5_16", "tnut_M5_25") if t in I]
    used.update(add)
    step("1 frame: rails, corner brackets, T-nuts", add)
    if arms:
        step("2 arm bases on the X rails", joint("arm:pourer") + joint("arm:transfer"))
    cell_scr = sorted(s_ for s_, j in joint_of.items() if j["receiver"] == "loadcell_01" and "WS-01" in j["clamped"])
    pan_scr = sorted(s_ for s_, j in joint_of.items() if j["receiver"] == "loadcell_01" and "WS-02" in j["clamped"])
    used.update(cell_scr + pan_scr)
    step("3a scale saddle with the load cell (off the bench)", ["WS-01", "loadcell_01"] + cell_scr, scope="scale")
    step("3b scale saddle onto E6", joint("WS-01"), mount="scale")
    step("3c scale pan", ["WS-02"] + pan_scr)
    step("4 rack: tie plate and stands", joint("RK-04") + ["RK-03_1", "RK-03_2", "RK-03_3"])
    step("5a carousel unit (off the bench)", joint("TT-01", extra=["servo_m45_01"]) + ["lazysusan_01", "horn_02", "TT-03"] + joint("TT-02")
         + ["TT-04"], scope="carousel")
    step("5b tie plate, aux rail E5, auger post", joint("TT-05") + ["rail_05"] + joint("PS-01"))
    step("5c carousel unit into the tie-plate pocket", [], mount="carousel")
    step("6a stage drive (off the bench): bridge, servo, horn, crank, connecting rod on the crank pin",
         joint("ST-12", extra=["servo_m45_02"]) + ["horn_03"] + joint("ST-13") + ["ST-15_1", "ST-14", "bearing_01", "bearing_02", "nyloc_M5_01", "scr_M5x25_02"],
         scope="stage_drive")
    step("6b sled onto S1/S2", ["ST-11", "ST-15_2"])
    step("6c stage drive onto S1/S2", [], mount="stage_drive")
    step("6d bridge screws, sled pin, payload",
         ["tnut_M5_26", "tnut_M5_27", "tnut_M5_28", "tnut_M5_29"] + [f"scr_M5x10_{k:02d}" for k in range(1, 5)]
         + ["nut_M5_01", "scr_M5x25_01", "ST-07", "ST-05", "flask_01", "funnel_01"])
    step("7a auger screw on its horn (off the bench)", ["horn_01"] + joint("DH-02"), scope="auger_screw")
    servo_j = [x for x in joint("DH-01") if x != "DH-01"]
    step("7b auger head (off the bench)", ["DH-01"], scope="auger_head")
    step("7b2 auger screw into the head", [], scope="auger_head", mount="auger_screw",
         insert_dir={"auger_screw": (-joints.screw_geo(I["scr_M3x8_01"])["dir"]).round(6).tolist()})
    step("7c auger servo onto the horn spline, bolted to the head", ["servo_fb_01"] + servo_j, scope="auger_head",
         insert_dir={"servo_fb_01": (-joints.screw_geo(I["scr_M3x8_01"])["dir"]).round(6).tolist()})
    step("7d auger head onto the post", ["nut_M3_01", "nut_M3_02", "scr_M3x25_01", "scr_M3x25_02"], mount="auger_head")
    step("8 table clamps, glassware", ["clamp_01", "clamp_02"] + sorted(i for i in I if i.startswith("beaker_")),
         insert_dir={"clamp_01": [0, -1, 0], "clamp_02": [0, -1, 0]})
    listed = [x for st in steps for x in st["add"]]
    # de-duplicate against 'used' bookkeeping and append anything forgotten to the last step
    missing = [i for i in I if i not in listed]
    if missing:
        GAPS.append("Not placed by the documented build order, appended to the last step: " + ", ".join(sorted(missing)))
        steps[-1]["add"] += sorted(missing)
    json.dump(dict(steps=steps), open(OUT / "assembly_sequence.json", "w"), indent=1)
    # insertion directions: default is straight down; where that is blocked, search the principal directions and joint axes
    from wetlab_verify.world import Order, TableObstacle
    sub2 = load()[1]
    order = Order(sub2, extra_ids=[f"arm:{n}" for n in (arms.names if arms else [])])
    table = TableObstacle()
    cands = [np.array(v, float) for v in ((0, 0, -1), (0, 0, 1), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0))]
    for sid in ("scr_M3x8_01", "scr_M3x16_01", "scr_M5x12_03"):
        a = joints.screw_geo(I[sid])["dir"]
        cands += [a, -a]
    step_of = {x: st for st in steps for x in st["add"]}
    for iid, inst in I.items():
        if inst.is_fastener or inst.category == "labware" or iid not in order.pos:
            continue
        ids, bench = order.before(iid)
        obs = [I[j] for j in ids if j in I and I[j].category != "labware"] + ([table] if bench else [])
        cur = order.insert_dir.get(iid, cands[0])
        if stage2.insertion_test(inst, cur, obs)["passed"]:
            continue
        for d in cands:
            if stage2.insertion_test(inst, d, obs)["passed"]:
                step_of[iid].setdefault("insert_dir", {})[iid] = np.round(d, 6).tolist()
                break
    for st in steps:
        if st.get("mount"):
            sname = st["mount"]
            si = steps.index(st)
            ids, bench = order.present_at_mount(st.get("scope", "bench"), si)
            obs = [I[j] for j in ids if j in I and I[j].category != "labware"] + ([table] if bench else [])
            mem = [I[j] for j in order.members(sname, si) if j in I and not I[j].is_fastener and I[j].category != "labware"]
            cur = np.array((st.get("insert_dir") or {}).get(sname, [0, 0, -1]), float)
            for d in [cur] + cands:
                if all(stage2.insertion_test(m, d, obs)["passed"] for m in mem):
                    st.setdefault("insert_dir", {})[sname] = np.round(d, 6).tolist()
                    break
    json.dump(dict(steps=steps), open(OUT / "assembly_sequence.json", "w"), indent=1)
    asm = sub.assembly
    asm["mechanisms"] = {
        "carousel": dict(type="revolute", base="servo_m45_01", axis_point=CAROUSEL_AXIS_TASK.tolist(), axis_dir=[0, 0, 1],
                         moving=["horn_02", "TT-03", "TT-02", "TT-04"] + sorted(i for i in I if i.startswith("scr_M3x12"))
                         + ["beaker_05", "beaker_06", "beaker_07", "beaker_08"]),
        "stage": dict(type="prismatic", base="rail_07", axis_dir=[0, 1, 0],
                      moving=["ST-11", "ST-07", "ST-05", "flask_01", "funnel_01", "ST-15_2", "bearing_02", "nut_M5_01", "scr_M5x25_01"]),
        "stage_crank": dict(type="revolute", base="servo_m45_02", axis_point=I["horn_03"].T[:3, 3].tolist(), axis_dir=[0, 0, 1],
                            moving=["horn_03", "ST-13", "ST-15_1", "bearing_01", "ST-14"]),
        "auger": dict(type="revolute", base="servo_fb_01", axis_point=I["horn_01"].T[:3, 3].tolist(),
                      axis_dir=I["horn_01"].T[:3, 2].tolist(), moving=["horn_01", "DH-02"]),
    }
    save_asm(asm)

    loc = [("RK-03_1", "RK-04", "ring", "0 0 1", "removed"), ("RK-03_2", "RK-04", "ring", "0 0 1", "removed"), ("RK-03_3", "RK-04", "ring", "0 0 1", "removed"),
           ("TT-01", "TT-05", "pocket", "0 0 1", "removed"), ("rail_05", "TT-05", "slot", "0 0 1", "removed"),
           ("beaker_02", "RK-03_1", "ring", "0 0 1", "removed"), ("beaker_03", "RK-03_2", "ring", "0 0 1", "removed"), ("beaker_04", "RK-03_3", "ring", "0 0 1", "removed"),
           ("beaker_05", "TT-04", "pocket", "0 0 1", "removed"), ("beaker_06", "TT-04", "pocket", "0 0 1", "removed"),
           ("beaker_07", "TT-04", "pocket", "0 0 1", "removed"), ("beaker_08", "TT-04", "pocket", "0 0 1", "removed"),
           ("flask_01", "ST-05", "ring", "0 0 1", "removed"), ("funnel_01", "flask_01", "ring", "0 0 1", "removed"),
           ("ST-14", "bearing_01", "ring", "0 0 1", "restrained"),
           # measured registers (0.25 mm lateral play each): parts the CAD holds by a fit, with no screws modelled
           ("TT-04", "TT-02", "pocket", "0 0 1", "restrained"), ("ST-07", "ST-11", "pocket", "0 0 1", "removed"),
           ("ST-05", "ST-07", "ring", "0 0 1", "removed")]
    with open(OUT / "located.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["part", "locating_part", "feature", "lift_out_direction", "transport"])
        w.writerows([l for l in loc if l[0] in I])
    GAPS.append("located.csv: the parts the overview names (RK-03 stands in RK-04's rings, TT-01 and E5 in TT-05's pocket and slot) plus the glassware in its holders.")


def settle_nut_tools(arms=None):
    """For nuts that are not captive: keep 'driver' where the nut driver reaches at the installation step, else 'pliers'."""
    from wetlab_verify.world import Order, TableObstacle
    lib, sub = load()
    I = sub.instances
    order = Order(sub, extra_ids=[f"arm:{n}" for n in (arms.names if arms else [])])
    table = TableObstacle()
    rows = list(csv.DictReader(open(OUT / "fasteners.csv")))
    cache = {}
    for row in rows:
        if row["nut_retention"] != "driver":
            continue
        ids, bench = order.before(row["id"])
        obs = [I[k] for k in ids if k in I and I[k].category != "labware" and k not in (row["id"], row["receiver"])] + ([table] if bench else [])
        sg = joints.screw_geo(I[row["id"]])
        if not stage2.driver_test(sg, I[row["receiver"]], lib, obs, cache)["passed"]:
            row["nut_retention"] = "pliers"
    with open(OUT / "fasteners.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["id", "receiver", "receiver_type", "clamped", "nut_retention"])
        w.writeheader()
        w.writerows(rows)


def write_gaps():
    p = OUT / "ADAPTER_GAPS.md"
    p.write_text(p.read_text() + "\n".join(f"- {g}" for g in GAPS) + "\n")


if __name__ == "__main__":
    gap_fills()
    add_missing_fasteners()
    print("nut pockets added:", add_nut_pockets())
    arms = None
    try:
        from wetlab_verify import arm
        arms = arm.Arms(load()[1])
    except Exception as e:
        print("no arms yet:", type(e).__name__, e)
    j = derive_schedule(arms)
    sequence_and_located(j, arms)
    settle_nut_tools(arms)
    write_gaps()
    print(len(j), "screws scheduled")
