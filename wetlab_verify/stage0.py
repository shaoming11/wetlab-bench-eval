"""Stage 0 gates."""
from __future__ import annotations
import itertools
from collections import Counter
import numpy as np
from . import geom, schema
from .report import Stage, r

PRINT_VOLUME = 256.0
OVERLAP_T_MM = 0.30      # mean overlap thickness 2V/A allowed between two parts
OVERLAP_V_MM3 = 1.0      # ...and overlaps smaller than this volume are ignored
BAG = np.array([560.0, 360.0, 230.0])


def exempt_pairs(sub):
    """Pairs whose overlap is an intended functional fit."""
    ex = set()
    for row in sub.fasteners:
        ex.add(frozenset((row["id"], row["receiver"])))          # thread engagement
    return ex


def overlap_exempt(A, B, ex):
    if frozenset((A.id, B.id)) in ex:
        return True
    cats = {A.category, B.category}
    if cats == {"servo", "horn"}:                                 # horn on the servo spline (library fit)
        return True
    if "tnut" in cats and "rail" in cats:                         # T-nut seated under the slot lips (library fit)
        return True
    if "labware" in cats:                                         # glassware resting in holders is not rigid CAD
        return True
    return False


def run(sub, arms=None) -> Stage:
    st = Stage("stage0", "Stage 0: gates")
    I = sub.instances
    # 0.1 files
    probs = list(sub.problems)
    for pid in sub.printed:
        p = sub.root / "parts" / f"{pid}_print.stl"
        if not p.exists():
            probs.append(f"missing file parts/{pid}_print.stl")
            continue
        try:
            m = geom.load_mesh(p)
        except geom.GeometryError as e:
            probs.append(str(e))
            continue
        if not geom.is_closed_manifold(m):
            probs.append(f"parts/{pid}_print.stl is not a closed manifold mesh")
        used = [i for i in I.values() if i.part == pid]
        if used:
            v_step, v_stl = abs(used[0].local_mesh.volume), abs(m.volume)
            if abs(v_step - v_stl) > 0.02 * max(v_step, 1.0):
                probs.append(f"parts/{pid}_print.stl volume {v_stl:.0f} mm3 differs from parts/{pid}.step {v_step:.0f} mm3 by more than 2 %")
        # the declared build direction must be the print STL's +Z: the part's extent along print_up equals the STL's Z extent
        try:
            up = np.asarray(sub.printed[pid].get("print_up"), float)
            up = up / np.linalg.norm(up)
            assert up.shape == (3,) and np.all(np.isfinite(up))
        except Exception:
            probs.append(f"{pid}: print_up must be a 3-vector")
            continue
        src = used[0].local_mesh if used else None
        if src is None:
            jp = sub.root / "parts" / f"{pid}.step"
            if jp.exists():
                try:
                    src = geom.load_mesh_cached(jp, sub.lib.cache)
                except geom.GeometryError:
                    src = None
        if src is not None and abs(float(np.ptp(src.vertices @ up)) - float(m.extents[2])) > 0.5:
            probs.append(f"{pid}: print_up does not match parts/{pid}_print.stl (extent along print_up {np.ptp(src.vertices @ up):.1f} mm, STL height {m.extents[2]:.1f} mm)")
    for pid in sub.printed:
        if not any(i.part == pid for i in I.values()) and not any(j.get("part") == pid for a in (sub.assembly.get("arms") or {}).values() for j in a.get("jaws", [])):
            probs.append(f"printed part {pid} is declared but never instanced")
    st.add("0.1", "Files load", not probs, len(probs), 0, "problems", "; ".join(probs[:12]), probs)

    # 0.2 library integrity (library parts are instanced by key with rigid transforms; verified at load)
    bad = [i.id for i in I.values() if i.category != "printed" and i.part not in sub.lib.parts]
    mats = [f"{p}: material '{rec.get('material')}'" for p, rec in sub.printed.items() if rec.get("material") not in ("PLA", "TPU95A")]
    st.add("0.2", "Library integrity and materials", not bad and not mats, len(bad) + len(mats), 0, "problems", "; ".join(bad + mats))

    # 0.3 site envelope
    viol = []
    y_front = schema.TABLE_Y[0] + schema.KEEPOUT_FRONT
    margin = None
    for i in I.values():
        b = i.bounds
        if i.category == "clamp":
            continue
        m = min(b[0][0] - schema.TABLE_X[0], schema.TABLE_X[1] - b[1][0], b[0][1] - y_front, b[0][2] + 0.0)
        margin = m if margin is None else min(margin, m)
        if b[0][0] < schema.TABLE_X[0] - 0.05 or b[1][0] > schema.TABLE_X[1] + 0.05:
            viol.append(f"{i.id}: outside the left/right table edges")
        if b[0][1] < y_front - 0.05:
            viol.append(f"{i.id}: {y_front - b[0][1]:.1f} mm inside the front keep-out")
        if b[0][2] < -0.1:
            viol.append(f"{i.id}: {-b[0][2]:.1f} mm below the table surface")
    st.add("0.3", "Site envelope (front keep-out, side edges, table plane; rear overhang allowed)", not viol,
           r(margin, 2), 0.0, "mm margin", "; ".join(viol[:10]), viol)

    # 0.4 travel fit
    st_travel(sub, st, arms)

    # 0.5 bill of materials
    probs = []
    cnt = Counter(i.part for i in I.values() if i.category != "printed")
    for part, n in sorted(cnt.items()):
        q = sub.lib.parts[part].get("qty_available")
        if q is not None and n > q:
            probs.append(f"{part}: {n} used, {q} available")
    for pid in sub.printed:
        p = sub.root / "parts" / f"{pid}_print.stl"
        if p.exists():
            try:
                ext = geom.load_mesh(p).extents
                if (ext > PRINT_VOLUME + 1e-6).any():
                    probs.append(f"{pid}: print extents {np.round(ext, 1).tolist()} exceed {PRINT_VOLUME:.0f} mm")
            except geom.GeometryError:
                pass
    st.add("0.5", "Bill of materials (library quantities, <= 8 uncut rails, print volume)", not probs, len(probs), 0,
           "problems", "; ".join(probs[:10]), probs)

    # 0.6 static interference
    ex = exempt_pairs(sub)
    worst, viol = 0.0, []
    ids = list(I)
    for a, b in itertools.combinations(ids, 2):
        A, B = I[a], I[b]
        if geom.aabb_gap(A.bounds, B.bounds) > 0 or overlap_exempt(A, B, ex):
            continue
        if not geom.fcl_collide(A.obj, B.obj):
            continue
        try:
            v, area = geom.intersection(A.mesh, B.mesh)
        except geom.GeometryError:
            viol.append(f"{a} x {b}: surfaces intersect and at least one part is not a closed solid")
            continue
        t = 2 * v / area if area > 0 else 0.0
        if v > OVERLAP_V_MM3:
            worst = max(worst, t)
            if t > OVERLAP_T_MM:
                viol.append(f"{a} x {b}: overlap {v:.1f} mm3, mean thickness {t:.2f} mm")
    st.add("0.6", "No static interference (mean overlap thickness 2V/A)", not viol, r(worst, 3), OVERLAP_T_MM, "mm",
           "; ".join(viol[:10]), viol)
    return st


def st_travel(sub, st, arms):
    """modules.json: {"modules":[{"name":..., "instances":[ids], "packed_transform":4x4}], "arms": {name: {"q":[6], "packed_base_transform":4x4}}}
    packed_transform maps assembled world coordinates into the bag frame (interior box 0..560, 0..360, 0..230)."""
    mods = sub.modules
    probs = []
    if not mods or not isinstance(mods.get("modules"), list):
        st.add("0.4", "Travel fit (carry-on 560 x 360 x 230)", False, None, None, "", "modules.json missing or has no 'modules' list")
        return
    seen, boxes = set(), []
    for m in mods["modules"]:
        try:
            T = geom.check_rigid(m["packed_transform"])
        except Exception as e:
            probs.append(f"module {m.get('name')}: bad packed_transform ({e})")
            continue
        vs = []
        for iid in m.get("instances", []):
            if iid not in sub.instances:
                probs.append(f"module {m.get('name')}: unknown instance {iid}")
                continue
            if iid in seen:
                probs.append(f"instance {iid} is packed twice")
            seen.add(iid)
            vs.append(geom.transformed(sub.instances[iid].mesh, T))
        if vs:
            lo = np.min([v.bounds[0] for v in vs], axis=0)
            hi = np.max([v.bounds[1] for v in vs], axis=0)
            boxes.append((m.get("name"), lo, hi, vs))
    for name, a in (mods.get("arms") or {}).items():
        if arms is None or name not in schema.ARM_NAMES:
            probs.append(f"arm module '{name}' cannot be evaluated")
            continue
        try:
            T = geom.check_rigid(a["packed_base_transform"])
            meshes = arms.link_meshes_world(name, np.asarray(a["q"], float), base_T=T)
        except Exception as e:
            probs.append(f"arm module {name}: {e}")
            continue
        seen.add("arm:" + name)
        lo = np.min([v.bounds[0] for v in meshes], axis=0)
        hi = np.max([v.bounds[1] for v in meshes], axis=0)
        boxes.append(("arm:" + name, lo, hi, meshes))
    need = set(sub.instances) | {"arm:" + n for n in schema.ARM_NAMES}
    missing = sorted(need - seen)
    if missing:
        probs.append(f"{len(missing)} items are not packed: {', '.join(missing[:8])}")
    worst = 0.0
    for name, lo, hi, _ in boxes:
        over = max(float((-lo).max()), float((hi - BAG).max()))
        worst = max(worst, over)
        if over > 0.05:
            probs.append(f"module {name} extends {over:.1f} mm outside the bag")
    for (n1, lo1, hi1, v1), (n2, lo2, hi2, v2) in itertools.combinations(boxes, 2):
        if (np.minimum(hi1, hi2) - np.maximum(lo1, lo2) > 0.05).all():
            # boxes overlap: test the actual geometry
            hit = False
            for a in v1:
                oa = geom.fcl_obj(geom.fcl_bvh(a))
                for b in v2:
                    if geom.aabb_gap(a.bounds, b.bounds) == 0 and geom.fcl_collide(oa, geom.fcl_obj(geom.fcl_bvh(b))):
                        hit = True
                        break
                if hit:
                    break
            if hit:
                probs.append(f"packed modules {n1} and {n2} intersect")
    st.add("0.4", "Travel fit (carry-on 560 x 360 x 230)", not probs, r(worst, 2), 0.0, "mm outside", "; ".join(probs[:10]), probs)
