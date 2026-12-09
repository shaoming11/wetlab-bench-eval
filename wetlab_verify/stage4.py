"""Stage 4: load checks recomputed by the verifier from the submitted geometry and fastener schedule.

Nothing the submission reports is trusted: section properties are cut from the part meshes, bolt patterns come from the
instance transforms, masses from volumes and the library manifest.  Each check is a closed-form strength calculation
(see PROMPT section 6, Stage 4) - deliberately simple so that it is reproducible and bounded.
"""
from __future__ import annotations
import math
import numpy as np
import networkx as nx
from . import geom, joints, stage3, fea
from .report import Stage, r

G_ACC = 9.81
MU = 0.3
PRELOAD_N = {3: 1000.0, 4: 2000.0, 5: 3000.0}
CLEAR_HOLE = {3: 3.4, 4: 4.5, 5: 5.5}
PILOT_PRELOAD_N = 500.0
PLA_ALONG, PLA_ACROSS, PLA_BEARING = 30.0, 10.0, 50.0      # MPa
BUMP_N = 50.0
RHO = dict(printed=1.24e-6 * 0.6, rail=2.70e-6, bracket=2.70e-6, screw=7.85e-6, nut=7.85e-6, tnut=7.85e-6, insert=8.5e-6,
           horn=2.70e-6, bearing=7.85e-6, clamp=7.85e-6 * 0.5, lazysusan=2.70e-6)   # kg / mm3
ARM_MASS_KG = 1.2
LIQUID_KG = {"labware/beaker_100mL_PP_EISCO": 0.100, "labware/erlenmeyer_250mL_glass": 0.250}


def mass_of(inst):
    e = inst.info
    if "mass_g" in e:
        return e["mass_g"] / 1000.0
    m = abs(inst.local_mesh.volume) * RHO.get(inst.category, 1.2e-6)
    if "mass_empty_g" in e:
        m = e["mass_empty_g"] / 1000.0 + LIQUID_KG.get(inst.part, 0.0)
    return m


def section_props(mesh, origin, normal):
    """Area, centroid (3D), second moments about the centroid in the cutting plane (u, v), max radius; via Green's theorem."""
    n = np.asarray(normal, float)
    n = n / np.linalg.norm(n)
    F = geom.frame_from_z(origin, n)
    u, v = F[:3, 0], F[:3, 1]
    V = mesh.vertices
    d = (V - origin) @ n
    tri = mesh.faces
    dd = d[tri]
    cross = (dd.min(1) < 0) & (dd.max(1) > 0)
    if not cross.any():
        return None
    T = tri[cross]
    D = dd[cross]
    P = V[T]
    fn = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
    segs = []
    for k in range(len(T)):
        pts = []
        for i in range(3):
            a, b = D[k, i], D[k, (i + 1) % 3]
            if (a < 0) != (b < 0):
                t = a / (a - b)
                pts.append(P[k, i] + t * (P[k, (i + 1) % 3] - P[k, i]))
        if len(pts) == 2:
            p0, p1 = pts
            # orient so that the solid is on the left: direction = n x face_normal
            dirn = np.cross(n, fn[k])
            if (p1 - p0) @ dirn < 0:
                p0, p1 = p1, p0
            segs.append((p0, p1))
    if not segs:
        return None
    S = np.array(segs)
    x0, y0 = (S[:, 0] - origin) @ u, (S[:, 0] - origin) @ v
    x1, y1 = (S[:, 1] - origin) @ u, (S[:, 1] - origin) @ v
    cr = x0 * y1 - x1 * y0
    A = cr.sum() / 2
    if abs(A) < 1e-9:
        return None
    sgn = 1.0 if A > 0 else -1.0
    A = abs(A)
    cx = sgn * ((x0 + x1) * cr).sum() / (6 * A)
    cy = sgn * ((y0 + y1) * cr).sum() / (6 * A)
    Ixx = sgn * ((y0 ** 2 + y0 * y1 + y1 ** 2) * cr).sum() / 12 - A * cy ** 2
    Iyy = sgn * ((x0 ** 2 + x0 * x1 + x1 ** 2) * cr).sum() / 12 - A * cx ** 2
    Ixy = sgn * ((x0 * y1 + 2 * x0 * y0 + 2 * x1 * y1 + x1 * y0) * cr).sum() / 24 - A * cx * cy
    rmax = float(np.sqrt(((np.concatenate([x0, x1]) - cx) ** 2 + (np.concatenate([y0, y1]) - cy) ** 2).max()))
    xs, ys = np.concatenate([x0, x1]) - cx, np.concatenate([y0, y1]) - cy
    return dict(A=A, c=origin + cx * u + cy * v, Iu=Ixx, Iv=Iyy, Iuv=Ixy, J=Ixx + Iyy, rmax=rmax, u=u, v=v, xs=xs, ys=ys)


def long_axis(inst):
    v = inst.mesh.vertices
    c = v.mean(0)
    w, vec = np.linalg.eigh(np.cov((v - c).T))
    ax = vec[:, np.argmax(w)]
    ext = np.sort(np.ptp((v - c) @ vec, axis=0))
    return c, ax, ext            # ext sorted ascending


def print_up_world(inst):
    up = inst.info.get("print_up")
    if up is None:
        return None
    up = np.asarray(up, float)
    return inst.T[:3, :3] @ (up / np.linalg.norm(up))


def preload(sub, sid, row, I):
    s = I[sid]
    d = int(round(s.info["d"]))
    P = PRELOAD_N.get(d, 1000.0)
    cl = [c for c in row["clamped"].split(";") if c]
    soft = any((c in I and I[c].category == "printed") or c.startswith("arm:") for c in cl)
    if soft:
        P = min(P, PLA_BEARING * math.pi / 4 * (s.info["head_dia"] ** 2 - CLEAR_HOLE.get(d, d + 0.5) ** 2))
    if row["receiver_type"] == "pilot":
        P = min(P, PILOT_PRELOAD_N)
    return P


def run(sub, arms=None, traj=None) -> Stage:
    st = Stage("stage4", "Stage 4: load checks")
    I = sub.instances
    gb = stage3.build_graph(sub, arms)
    Gr = gb["G"]
    rows = {r_["id"]: r_ for r_ in sub.fasteners if r_["id"] in I and I[r_["id"]].category == "screw"}
    mass = {n: (ARM_MASS_KG if n.startswith("arm:") else mass_of(I[n])) for n in Gr.nodes if n != "table"}
    # glassware and fasteners ride on what holds them
    for i in I.values():
        if i.category == "labware":
            lp = gb["located"].get(i.id, {}).get("lp")
            if lp in mass:
                mass[lp] += mass_of(i)

    # ---- 4.1 slip of every bolted joint under 3 g set-down (SF 1) and 1 g + 0.5 g carry (SF 2)
    groups = {}
    for sid, members in gb["joints"]:
        if sid in rows and len(members) >= 2:
            groups.setdefault(frozenset(members), []).append(sid)
    items, worst = [], None
    for members, sids in groups.items():
        H = Gr.copy()
        ms = list(members)
        for a in ms:
            for b in ms:
                if a < b and H.has_edge(a, b) and H[a][b].get("kind") == "fastener":
                    H.remove_edge(a, b)
        grounded = nx.node_connected_component(H, "table")
        carried = [n for n in H.nodes if n not in grounded and n != "table"]
        if not carried:
            carried = [n for n in ms if n in mass and (n not in I or I[n].category != "rail")]
        M = sum(mass.get(n, 0.0) for n in carried)
        cap = MU * sum(preload(sub, s, rows[s], I) for s in sids)
        sf3 = cap / max(3 * G_ACC * M, 1e-9)
        sf1 = cap / max(math.hypot(1.0, 0.5) * G_ACC * M, 1e-9)
        ok = sf3 >= 1.0 and sf1 >= 2.0
        items.append(dict(id="+".join(sorted(sids))[:60], carried_kg=r(M, 3), friction_capacity_N=r(cap, 0), sf_setdown=r(sf3, 1), sf_carry=r(sf1, 1), passed=bool(ok)))
        worst = min(sf3, sf1 / 2) if worst is None else min(worst, sf3, sf1 / 2)
    bad = [i["id"] for i in items if not i["passed"]]
    st.add("4.1", "Bolted joints do not slip: 3 g set-down (SF >= 1) and 1 g + 0.5 g carry (SF >= 2)", not bad and bool(items),
           r(worst, 2), 1.0, "min normalised SF", ", ".join(bad[:8]), items)

    # ---- 4.2 bump: 50 N at the free end of every printed part, bending at its sections
    items, worst = [], None
    for inst in I.values():
        if inst.category != "printed" or inst.info.get("material") != "PLA":
            continue
        c, ax, ext = long_axis(inst)
        L = ext[2]
        if L < 60 or ext[2] < 1.5 * ext[1] or abs(ax[2]) < 0.85:
            continue                                   # only upright posts act as free-standing cantilevers
        # fixed end: the end nearer the part's fasteners / locating contact
        anchors = [joints.screw_geo(I[s])["seat"] for s, r_ in rows.items() if inst.id in r_["clamped"].split(";") or r_["receiver"] == inst.id]
        s_all = (inst.mesh.vertices - c) @ ax
        lo, hi = s_all.min(), s_all.max()
        sa, free_end = (lo, hi) if ax[2] > 0 else (hi, lo)        # fixed at the bottom, pushed at the top
        up = print_up_world(inst)
        across = up is not None and abs(up @ ax) > 0.7
        allow = PLA_ACROSS if across else PLA_ALONG
        smax, at = 0.0, None
        for f in np.linspace(0.1, 0.9, 17):
            sp = sa + f * (free_end - sa)
            sec = section_props(inst.mesh, c + sp * ax, ax)
            if sec is None or sec["A"] < 1.0:
                continue
            Mb = BUMP_N * abs(free_end - sp)                       # N mm
            # M c / I for the worst sideways direction: with the moment vector M (cos p, sin p) in the section plane,
            # sigma(x, y) = M [cos p (Iv y - Iuv x) + sin p (Iuv y - Iu x)] / (Iu Iv - Iuv^2); its maximum over p at a
            # point is M sqrt(a^2 + b^2), and the peak is taken over the section outline.
            det = sec["Iu"] * sec["Iv"] - sec["Iuv"] ** 2
            if det <= 1e-6:
                continue
            a_ = (sec["Iv"] * sec["ys"] - sec["Iuv"] * sec["xs"]) / det
            b_ = (sec["Iuv"] * sec["ys"] - sec["Iu"] * sec["xs"]) / det
            sig = Mb * float(np.sqrt(a_ ** 2 + b_ ** 2).max())
            if sig > smax:
                smax, at = sig, sp
        if at is None:
            continue
        sf = allow / max(smax, 1e-9)
        worst = sf if worst is None else min(worst, sf)
        items.append(dict(id=inst.id, peak_bending_MPa=r(smax, 2), allowable_MPa=allow, stress_across_layers=bool(across), sf=r(sf, 1), passed=bool(sf >= 2.0)))
    bad = [i["id"] for i in items if not i["passed"]]
    st.add("4.2", "Bump: 50 N sideways at the top of every upright printed post (SF >= 2)", not bad, r(worst, 2), 2.0, "min SF", ", ".join(bad[:8]), items)

    # ---- 4.3 actuator stall through each horn into the driven printed part
    items, worst = [], None
    for horn in (i for i in I.values() if i.category == "horn"):
        servo = next((sv for sv in I.values() if sv.category == "servo" and geom.aabb_gap(sv.bounds, horn.bounds) == 0
                      and geom.fcl_distance(sv.obj, horn.obj)[0] <= 0.5), None)
        if servo is None:
            continue
        Tq = float(servo.info["stall_torque_Nm"]) * float(servo.info.get("stall_check_fraction", 1.0)) * 1000.0     # N mm
        axis_p, axis_d = horn.T[:3, 3], horn.T[:3, 2] / np.linalg.norm(horn.T[:3, 2])
        bolts = [s for s, r_ in rows.items() if r_["receiver"] == horn.id]
        driven = sorted({c for s in bolts for c in rows[s]["clamped"].split(";") if c in I and I[c].category == "printed"})
        rec = dict(id=horn.id, servo=servo.part.split("/")[-1], stall_Nm=servo.info["stall_torque_Nm"], checked_at_Nm=round(Tq / 1000.0, 3), bolts=len(bolts), driven=driven, passed=True, detail="")
        if not bolts or not driven:
            rec.update(passed=False, detail="no printed part is bolted to this horn")
            items.append(rec)
            continue
        # bolt bearing in the driven part
        radii = []
        for s in bolts:
            sg = joints.screw_geo(I[s])
            rel = sg["seat"] - axis_p
            radii.append(float(np.linalg.norm(rel - (rel @ axis_d) * axis_d)))
        F = Tq / max(sum(radii), 1e-9)
        sg0 = joints.screw_geo(I[bolts[0]])
        p, z, lo, hi = joints.receiver_axis(horn)
        t_clamp = max(min(abs((p + lo * z - sg0["seat"]) @ sg0["dir"]), abs((p + hi * z - sg0["seat"]) @ sg0["dir"])), 0.5)
        bearing = F / (sg0["d"] * t_clamp)
        rec.update(bolt_shear_N=r(F, 0), bearing_MPa=r(bearing, 1))
        ok = bearing <= PLA_BEARING
        # solid FEA of every PLA part of this drive that has mesh nodes within 9 mm of the servo axis (recipe: wetlab_verify/fea.py)
        mech_def = next((m for m in (sub.assembly.get("mechanisms") or {}).values() if horn.id in (m.get("moving") or [])), None)
        cand = set(driven) | ({j for j in (mech_def.get("moving") or []) if j in I and I[j].category == "printed"} if mech_def else set())
        parts_out, worst_part = [], None
        for pid in sorted(cand):
            part = I[pid]
            if part.info.get("material") != "PLA":
                continue
            c, ax, ext = long_axis(part)
            up = print_up_world(part)
            shaft = abs(ax @ axis_d) > 0.7
            if shaft:      # torsion shears the layer planes when the shaft was printed along its axis
                a_allow = PLA_ACROSS if (up is not None and abs(up @ axis_d) > 0.7) else PLA_ALONG / math.sqrt(3)
            else:
                a_allow = PLA_ACROSS if (up is not None and abs(up @ ax) > 0.7) else PLA_ALONG
            inv = np.linalg.inv(part.T)
            pr = dict(part=pid, mode="torsion" if shaft else "bending", allowable_MPa=r(a_allow, 1))
            try:
                res = fea.stall_fea(sub.root / "parts" / f"{part.part}.step", (inv @ np.append(axis_p, 1.0))[:3], inv[:3, :3] @ axis_d, Tq,
                                    "shaft" if shaft else "crank", float(abs(part.local_mesh.volume)), cache_dir=sub.lib.cache)
            except fea.MeshFailure as e:
                pr.update(passed=False, detail=f"could not be meshed with the stated Gmsh command: {e}"[:300])
                parts_out.append(pr)
                ok = False
                continue
            pr.update(nodes=res["nodes"], element_mm=res["element_mm"], lever_mm=res["lever_mm"])
            if res["status"] == "off_axis":
                pr.update(passed=True, detail="no node within 9 mm of the servo axis; not analysed")
            elif res["status"] == "compact":
                pr.update(passed=True, detail="compact part: no node lies outside the zones that are not read; not analysed")
            else:
                pk = float(res["peak_MPa"])
                pr.update(peak_MPa=r(pk, 2), at=res["at"], passed=bool(pk <= a_allow), detail="")
                ok = ok and pk <= a_allow
                sf = a_allow / max(pk, 1e-9)
                worst = sf if worst is None else min(worst, sf)
                if worst_part is None or sf < worst_part[0]:
                    worst_part = (sf, pr)
            parts_out.append(pr)
        rec["parts"] = parts_out
        if worst_part is None:
            if not any(not q["passed"] for q in parts_out):
                rec.update(detail="no part of this drive has a section outside the zones that are not read; only the screw bearing stress is checked")
        else:
            rec.update(peak_MPa=worst_part[1]["peak_MPa"], mode=worst_part[1]["mode"], allowable_MPa=worst_part[1]["allowable_MPa"], worst_part=worst_part[1]["part"])
        bad_parts = [q["part"] for q in parts_out if not q["passed"]]
        if bad_parts:
            rec["detail"] = (rec.get("detail", "") + " failing: " + ", ".join(bad_parts)).strip()
        rec["passed"] = bool(ok)
        items.append(rec)
    bad = [f"{i['id']} ({i.get('mode')}, {i.get('peak_MPa')} MPa)" for i in items if not i["passed"]]
    st.add("4.3", "Actuator stall: stall torque through each horn into its printed parts (solid FEA, locally averaged stress)", not bad and bool(items),
           r(worst, 2), 1.0, "min SF vs allowable", ", ".join(bad[:8]), items)

    # (check 4.4, arm-base bolts under the arm's overturning moment, was removed on 2026-12-08 at the participant's request)
    return st
