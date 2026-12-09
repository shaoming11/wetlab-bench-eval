"""Stage 3: does it hold together (connectivity, located parts under a 30 deg tilt, transport declarations)."""
from __future__ import annotations
import math
import numpy as np
import networkx as nx
from . import geom
from .report import Stage, r

TILT_DEG = 30.0
LATERAL_PLAY_MM = 2.0
TOUCH_MM = 0.5
SETTLE_MAX_MM = 12.0
CAPTURE_MM = 2.0          # a bought bearing counts as held when it sits within this of two different parts


def build_graph(sub, arms=None):
    """Connectivity graph: nodes are structural parts, arms and the table; edges are fastened / located / fitted joints."""
    I = sub.instances
    G = nx.Graph()
    G.add_node("table")
    arm_ids = ["arm:" + n for n in (arms.names if arms is not None else [])]
    struct = [i for i in I.values() if not i.is_fastener and i.category != "labware"]
    for i in struct:
        G.add_node(i.id)
    for a in arm_ids:
        G.add_node(a)
    nfast = {n: 0 for n in G.nodes}
    joints_list = []
    rails = [i for i in I.values() if i.category == "rail"]

    def holder_of(rec):
        """Part that carries a T-nut / insert: the nearest structural part it touches."""
        best, bd = None, TOUCH_MM
        for i in struct:
            if geom.aabb_gap(i.bounds, rec.bounds) > TOUCH_MM:
                continue
            d, _, _ = geom.fcl_distance(rec.obj, i.obj)
            if d < bd and (rec.category != "tnut" or i.category == "rail"):
                best, bd = i.id, d
        return best

    for row in sub.fasteners:
        sid = row["id"]
        if sid not in I:
            continue
        members = [c.strip() for c in row["clamped"].replace(",", ";").split(";") if c.strip() in G]
        rec = I.get(row["receiver"])
        if rec is not None:
            if rec.category in ("tnut", "insert"):
                h = holder_of(rec)
                if h:
                    members.append(h)
            elif rec.id in G:
                members.append(rec.id)
        members = list(dict.fromkeys(members))
        for m in members:
            nfast[m] += 1
        for a, b in zip(members, members[1:]):
            G.add_edge(a, b, kind="fastener")
        joints_list.append((sid, members))
    located = {}
    loc_probs = []
    for row in sub.located:
        p, lp = row["part"], row["locating_part"]
        if p not in I or (lp not in I and lp != "table"):
            loc_probs.append(f"located.csv: unknown part '{p}' or locating part '{lp}'")
            continue
        if row["feature"] not in ("pocket", "ring", "slot"):
            loc_probs.append(f"located.csv: {p}: feature must be pocket, ring or slot")
            continue
        if row["transport"] not in ("removed", "restrained"):
            loc_probs.append(f"located.csv: {p}: transport must be 'removed' or 'restrained'")
            continue
        try:
            d = np.array([float(x) for x in row["lift_out_direction"].replace(";", " ").replace(",", " ").split()])
            d = d / np.linalg.norm(d)
            assert d.shape == (3,)
        except Exception:
            loc_probs.append(f"located.csv: {p}: bad lift_out_direction")
            continue
        located[p] = dict(lp=lp, d=d, row=row)
        if p in G and lp in G:
            G.add_edge(p, lp, kind="located")
    # library fits and clamps
    for i in struct:
        if i.category == "horn":
            for j in struct:
                if j.category == "servo" and geom.aabb_gap(i.bounds, j.bounds) == 0 and geom.fcl_distance(i.obj, j.obj)[0] <= TOUCH_MM:
                    G.add_edge(i.id, j.id, kind="spline")
                    nfast[i.id] += 2
        if i.category == "clamp":
            nfast[i.id] += 2
            G.add_edge(i.id, "table", kind="clamp")
            for j in struct:
                if j.category == "rail" and geom.aabb_gap(i.bounds, j.bounds) <= TOUCH_MM and geom.fcl_distance(i.obj, j.obj)[0] <= TOUCH_MM:
                    G.add_edge(i.id, j.id, kind="clamp")
    # bought bearings carry no screws of their own: captured between two parts they count as held
    for i in struct:
        if i.category in ("bearing", "lazysusan") and nfast[i.id] == 0 and i.id not in located:
            nb = []
            for j in struct:
                if j.id == i.id or geom.aabb_gap(i.bounds, j.bounds) > CAPTURE_MM:
                    continue
                if geom.fcl_collide(i.obj, j.obj) or geom.fcl_distance(i.obj, j.obj)[0] <= CAPTURE_MM:
                    nb.append(j.id)
            if len(nb) >= 2:
                nfast[i.id] += 2
                for j in nb:
                    G.add_edge(i.id, j, kind="captured")
    mech = set()
    for mname, m in (sub.assembly.get("mechanisms") or {}).items():
        mv = [x for x in m.get("moving", []) if x in G]
        mech.update(mv)
        if m.get("base") in G and mv:
            G.add_edge(m["base"], mv[0], kind="joint")       # the guided link rides on its base (slide / pivot / spline)

    return dict(G=G, nfast=nfast, joints=joints_list, located=located, loc_probs=loc_probs, mech=mech, struct=struct)


def run(sub, arms=None) -> Stage:
    st = Stage("stage3", "Stage 3: does it hold together")
    I = sub.instances
    gb = build_graph(sub, arms)
    G, nfast, located, loc_probs, mech = gb["G"], gb["nfast"], gb["located"], gb["loc_probs"], gb["mech"]
    items, bad = [], []
    grounded = nx.node_connected_component(G, "table")
    for n in sorted(G.nodes):
        if n == "table":
            continue
        k = nfast[n]
        loc = n in located
        ok_hold = k >= 2 or (k >= 1 and (loc or n in mech)) or loc
        ok_ground = n in grounded
        items.append(dict(id=n, fasteners=k, located=loc, mechanism_link=n in mech, connected_to_table=ok_ground, passed=bool(ok_hold and ok_ground)))
        if not (ok_hold and ok_ground):
            bad.append(n)
    st.add("3.1", "No free motion: every part has 2 fasteners, or 1 fastener plus a locating feature, or is located; nothing floats",
           not bad and not loc_probs, len(bad), 0, "free parts", "; ".join(loc_probs[:5] + bad[:20]), items)

    # ---- tilt test for located parts
    titems = []
    tilts = [np.array(v, float) for v in ((1, 0), (-1, 0), (0, 1), (0, -1))]
    s, c = math.sin(math.radians(TILT_DEG)), math.cos(math.radians(TILT_DEG))
    for p, L in sorted(located.items()):
        part = I[p]
        lp = I.get(L["lp"])
        d = L["d"]
        res = dict(id=p, locating_part=L["lp"], passed=True, detail="")
        if lp is None:
            res.update(passed=False, detail="the table is not a locating feature")
            titems.append(res)
            continue
        obj = geom.fcl_obj(geom.fcl_bvh(part.mesh))
        # let the part settle into its feature (CAD often leaves a small gap): move against the lift-out direction until contact
        settle = 0.0
        while settle < SETTLE_MAX_MM:
            geom.fcl_set(obj, geom.translation(-d * (settle + 0.25)))
            if geom.fcl_collide(obj, lp.obj):
                break
            settle += 0.25
        worst_play, lift = 0.0, False
        for t in tilts:
            g = np.array([t[0] * s, t[1] * s, -c])
            if g @ d > 1e-9:
                lift = True
            lat = g - (g @ d) * d
            if np.linalg.norm(lat) < 1e-6:
                continue
            lat /= np.linalg.norm(lat)
            play, step = None, 0.25
            k = 1
            while k * step <= LATERAL_PLAY_MM + 2.0:
                geom.fcl_set(obj, geom.translation(lat * k * step - d * settle))
                if geom.fcl_collide(obj, lp.obj):
                    play = k * step
                    break
                k += 1
            worst_play = max(worst_play, play if play is not None else 99.0)
        res.update(lateral_play_mm=r(worst_play, 2), gravity_lifts_out=lift, settled_mm=r(settle, 2))
        if lift:
            res.update(passed=False, detail="tilted gravity has a component along the lift-out direction")
        elif worst_play > LATERAL_PLAY_MM:
            res.update(passed=False, detail="not restrained sideways by the locating feature within 2 mm")
        titems.append(res)
    bad = [i["id"] for i in titems if not i["passed"]]
    st.add("3.2", "Located parts stay put when the bench is tilted 30 deg toward each side", not bad, len(bad), 0, "parts",
           "; ".join(f"{i['id']}: {i['detail']}" for i in titems if not i["passed"])[:600], titems)

    # ---- loose items / transport
    loose = [i.id for i in I.values() if i.category == "labware" and i.id not in located]
    st.add("3.3", "Loose items: all glassware is located and every located part is declared removed or restrained for transport",
           not loose, len(loose), 0, "items", ", ".join(loose[:20]))
    return st
