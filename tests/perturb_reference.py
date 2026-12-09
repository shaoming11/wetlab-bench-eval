"""Perturbed references: each changes one thing in the converted reference and must flip the expected check.

Run after run_reference.sh:  .venv/bin/python -m tests.perturb_reference
Writes work/perturbed/<name>/ and work/perturbed/results.json.
"""
from __future__ import annotations
import csv, json, math, shutil, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wetlab_verify import geom
from wetlab_verify.__main__ import verify

PIPE = Path(__file__).resolve().parents[1]
REF = PIPE / "work/reference_submission"
OUT = PIPE / "work/perturbed"
LIB = PIPE / "task/library"
CACHE = PIPE / "work/meshcache"


def clone(name):
    d = OUT / name
    if d.exists():
        shutil.rmtree(d)
    shutil.copytree(REF, d)
    return d


def jload(p):
    return json.load(open(p))


def jdump(o, p):
    json.dump(o, open(p, "w"), indent=1)


def rows(p):
    return list(csv.DictReader(open(p)))


def wrows(p, rs):
    with open(p, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rs[0].keys()))
        w.writeheader()
        w.writerows(rs)


def p_arm_base_40mm(d):
    a = jload(d / "assembly.json")
    T = np.array(a["arms"]["transfer"]["base_transform"])
    T[0, 3] += 40.0
    a["arms"]["transfer"]["base_transform"] = T.tolist()
    jdump(a, d / "assembly.json")


def p_delete_bracket_fasteners(d):
    gone = {"scr_M5x8_01", "scr_M5x8_02", "tnut_M5_01", "tnut_M5_02"}
    a = jload(d / "assembly.json")
    a["instances"] = [i for i in a["instances"] if i["id"] not in gone]
    jdump(a, d / "assembly.json")
    wrows(d / "fasteners.csv", [r for r in rows(d / "fasteners.csv") if r["id"] not in gone])
    s = jload(d / "assembly_sequence.json")
    for st in s["steps"]:
        st["add"] = [x for x in st["add"] if x not in gone]
    jdump(s, d / "assembly_sequence.json")
    m = jload(d / "modules.json")
    for mod in m["modules"]:
        mod["instances"] = [x for x in mod["instances"] if x not in gone]
    m["modules"] = [mod for mod in m["modules"] if mod["instances"]]
    jdump(m, d / "modules.json")


def scale_part(d, pid, sx, sy, sz):
    """Scale a printed part about its bounding-box centre (keeps it in place)."""
    from OCP.gp import gp_GTrsf, gp_Mat, gp_XYZ
    from OCP.BRepBuilderAPI import BRepBuilderAPI_GTransform
    shp = geom.read_step(d / "parts" / f"{pid}.step")
    m = geom.tessellate(shp)
    c = (m.bounds[0] + m.bounds[1]) / 2
    g = gp_GTrsf()
    g.SetVectorialPart(gp_Mat(sx, 0, 0, 0, sy, 0, 0, 0, sz))
    g.SetTranslationPart(gp_XYZ(*(c - np.array([sx, sy, sz]) * c)))
    out = BRepBuilderAPI_GTransform(shp, g, True).Shape()
    geom.write_step(out, d / "parts" / f"{pid}.step")
    geom.tessellate(out).export(d / "parts" / f"{pid}_print.stl")


def p_necked_auger_screw(d):
    """A 3 mm long neck is turned into the auger screw DH-02: only a 5.6 mm core is left between Z 30 and 33 (hub: 8 mm)."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
    shp = geom.read_step(d / "parts" / "DH-02.step")
    ax = gp_Ax2(gp_Pnt(0, 0, 30.0), gp_Dir(0, 0, 1))
    ring = BRepAlgoAPI_Cut(BRepPrimAPI_MakeCylinder(ax, 30.0, 3.0).Shape(), BRepPrimAPI_MakeCylinder(ax, 2.8, 3.0).Shape()).Shape()
    out = BRepAlgoAPI_Cut(shp, ring).Shape()
    v0, v1 = abs(geom.tessellate(shp).volume), abs(geom.tessellate(out).volume)
    assert 20.0 < v0 - v1 < 0.2 * v0, (v0, v1)
    geom.write_step(out, d / "parts" / "DH-02.step")
    geom.tessellate(out).export(d / "parts" / "DH-02_print.stl")


def p_thin_post(d, f):
    scale_part(d, "PS-01", f, f, 1.0)


def p_deck_before_servo_screws(d):
    s = jload(d / "assembly_sequence.json")
    for st in s["steps"]:
        if "TT-02" in st["add"] and "scr_M3x20_01" in st["add"]:
            scr = [x for x in st["add"] if x.startswith("scr_M3x20")]
            rest = [x for x in st["add"] if not x.startswith("scr_M3x20")]
            st["add"] = rest + scr
    jdump(s, d / "assembly_sequence.json")


def p_short_bridge_screw(d):
    a = jload(d / "assembly.json")
    for i in a["instances"]:
        if i["id"] == "scr_M5x12_01":
            i["part"] = "fasteners/SHCS_ISO4762_M5x8"
    jdump(a, d / "assembly.json")


def e_glassware_not_listed_as_moving(d):
    """Equivalent submission, not a wrong one: glassware resting on a mechanism is left out of its `moving` list.
    The prompt says it rides anyway, so every check must still pass."""
    a = jload(d / "assembly.json")
    glass = {r["part"] for r in rows(d / "located.csv") if r["part"].split("_")[0] in ("beaker", "flask", "funnel")}
    n = 0
    for m in a["mechanisms"].values():
        keep = [j for j in m["moving"] if j not in glass]
        n += len(m["moving"]) - len(keep)
        m["moving"] = keep
    assert n >= 6, n
    jdump(a, d / "assembly.json")


def p_beaker_not_located(d):
    wrows(d / "located.csv", [r for r in rows(d / "located.csv") if r["part"] != "beaker_05"])


def _relocate(d, part, locating_part):
    rr = rows(d / "located.csv")
    assert any(r["part"] == part for r in rr), part
    for r in rr:
        if r["part"] == part:
            r["locating_part"] = locating_part
    wrows(d / "located.csv", rr)


def p_located_on_arm(d):
    _relocate(d, "RK-03_1", "arm:pourer")


def p_located_on_glassware(d):
    _relocate(d, "RK-03_1", "beaker_02")


def p_scale_base_one_screw(d):
    gone = {"scr_M5x12_02", "tnut_M5_10"}
    a = jload(d / "assembly.json")
    a["instances"] = [i for i in a["instances"] if i["id"] not in gone]
    jdump(a, d / "assembly.json")
    wrows(d / "fasteners.csv", [r for r in rows(d / "fasteners.csv") if r["id"] not in gone])
    s = jload(d / "assembly_sequence.json")
    for st in s["steps"]:
        st["add"] = [x for x in st["add"] if x not in gone]
    jdump(s, d / "assembly_sequence.json")
    m = jload(d / "modules.json")
    for mod in m["modules"]:
        mod["instances"] = [x for x in mod["instances"] if x not in gone]
    jdump(m, d / "modules.json")


def p_part_into_keepout(d):
    """Move the soap + dye beaker (not handled by the arms) and its stand into the front 80 mm."""
    a = jload(d / "assembly.json")
    for i in a["instances"]:
        if i["id"] in ("beaker_03", "RK-03_2"):
            T = np.array(i["transform"])
            T[1, 3] = -381.0 + 40.0
            i["transform"] = T.tolist()
    jdump(a, d / "assembly.json")


def p_stage_travel_short(d):
    """The stage carries the flask 50 mm instead of 97.3 mm."""
    pr = jload(d / "process.json")
    n = 0
    for m in pr["mechanisms"]:
        if m["name"] == "stage":
            m["delta"] = math.copysign(50.0, m["delta"])
            n += 1
    assert n == 1, n
    jdump(pr, d / "process.json")


def p_screw_into_pilot_hole(d):
    """One scale screw is declared as driven into a pilot hole of the printed part it clamps instead of its T-nut."""
    rs = rows(d / "fasteners.csv")
    a = jload(d / "assembly.json")
    printed = {i["id"] for i in a["instances"] if i["part"] in a["printed_parts"]}
    for r in rs:
        cl = [c for c in r["clamped"].split(";") if c in printed]
        if r["receiver_type"] == "tnut" and cl:
            r["receiver_type"], r["receiver"] = "pilot", cl[0]
            break
    else:
        raise AssertionError("no T-nut screw clamps a printed part")
    wrows(d / "fasteners.csv", rs)


CASES = [
    ("arm_base_moved_40mm", p_arm_base_40mm, ["stage1"], "an arm base 40 mm off: its recorded paths no longer reach / clear the stations"),
    ("bracket_fasteners_deleted", p_delete_bracket_fasteners, ["3.1"], "bracket_01 loses both screws and T-nuts"),
    ("post_thinned_to_50pct", lambda d: p_thin_post(d, 0.5), ["4.2?"], "PS-01 section halved in X and Y"),
    ("post_thinned_to_25pct", lambda d: p_thin_post(d, 0.25), ["4.2"], "PS-01 section quartered in X and Y"),
    ("deck_fitted_before_servo_screws", p_deck_before_servo_screws, ["2.5"], "carousel servo screws installed after the deck that covers them"),
    ("scale_screw_too_short", p_short_bridge_screw, ["2.3"], "one M5x12 scale-saddle screw replaced by M5x8"),
    ("beaker_not_located", p_beaker_not_located, ["3.3"], "carousel beaker_05 removed from located.csv"),
    ("scale_base_one_screw", p_scale_base_one_screw, ["3.1"], "WS-01 loses one of its two screws"),
    ("located_on_arm", p_located_on_arm, ["3.1"], "rack stand RK-03_1 (held only by its located row) declared as located on an arm"),
    ("located_on_glassware", p_located_on_glassware, ["3.1"], "rack stand RK-03_1 declared as located on a beaker: glassware is not a connection to the table"),
    ("part_in_front_keepout", p_part_into_keepout, ["0.3"], "a rack stand and its beaker moved into the front 80 mm"),
    ("stage_travel_50mm", p_stage_travel_short, ["1.7"], "the stage moves the flask 50 mm instead of 97.3 mm"),
    ("screw_into_pilot_hole", p_screw_into_pilot_hole, ["2.2"], "one screw declared as threading into a pilot hole in a printed part"),
    ("auger_screw_necked", p_necked_auger_screw, ["4.3"], "the auger screw DH-02 gets a 3 mm neck that leaves a 5.6 mm core"),
]


def flat(rep):
    out = {}
    for s in rep.get("stages", {}).values():
        for c in s["checks"]:
            bad = sorted(str(i.get("id")) for i in c.get("items", []) if isinstance(i, dict) and i.get("passed") is False)
            out[c["id"]] = (c["passed"], c["measured"], (c["detail"] or "")[:200], bad)
    return out


def main(only=None):
    base = flat(jload(PIPE / "work/report_ref/report.json"))
    results = []
    for name, fn, expect, why in CASES:
        if only and name not in only:
            continue
        d = clone(name)
        fn(d)
        rep = verify(d, LIB, OUT / (name + "_report"), cache=CACHE)
        f = flat(rep)
        changed = {k: dict(reference=base.get(k, (None,))[0], perturbed=v[0], measured=v[1], detail=v[2]) for k, v in f.items()
                   if base.get(k, (None,))[0] != v[0] or (k in [e.rstrip("?") for e in expect])}
        newly = sorted(k for k, v in f.items() if base.get(k, (None,))[0] and not v[0])
        new_items = {k: sorted(set(v[3]) - set(base.get(k, (0, 0, 0, []))[3])) for k, v in f.items()}
        new_items = {k: v for k, v in new_items.items() if v}
        hit = all(any(k == e or (e == "stage1" and k.startswith("1.")) for k in list(new_items) + newly) for e in expect if not e.endswith("?"))
        results.append(dict(case=name, change=why, expected=expect, expected_check_reacted=hit, newly_failing_checks=newly, newly_failing_items=new_items,
                            checks=changed, score=rep["score"]["primary"]))
        print(f"{'OK ' if hit else 'MISS'} {name:34s} expected {expect}  newly failing checks {newly}  items {dict((k, v[:4]) for k, v in new_items.items())}")
    if only and (OUT / "results.json").exists():
        old = [r for r in jload(OUT / "results.json") if r["case"] not in {x["case"] for x in results}]
        results = old + results
    jdump(results, OUT / "results.json")


if __name__ == "__main__":
    main(set(sys.argv[1:]) or None)
