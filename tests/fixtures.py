"""Known-good and known-bad miniature assemblies for the geometric checks (Stage 0.6, 2.x, 3.x).

Good fixture: one rail clamped to the table, a printed plate with a locating ring bolted to its top slot with
two M5x12 screws into T-nuts, a beaker located in the ring.  Each bad variant changes exactly one thing.
Run:  .venv/bin/python -m tests.fixtures
"""
from __future__ import annotations
import copy, csv, json, shutil, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wetlab_verify import geom, schema, stage0, stage2, stage3
from wetlab_verify.world import Order

PIPE = Path(__file__).resolve().parents[1]
LIB = PIPE / "task/library"
CACHE = PIPE / "work/meshcache"
OUT = PIPE / "work/fixtures"


def box(x0, x1, y0, y1, z0, z1):
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
    from OCP.gp import gp_Pnt
    return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape()


def cyl(x, y, z0, z1, r):
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
    from OCP.gp import gp_Ax2, gp_Pnt, gp_Dir
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z0), gp_Dir(0, 0, 1)), r, z1 - z0).Shape()


def cut(a, b):
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    return BRepAlgoAPI_Cut(a, b).Shape()


def fuse(a, b):
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
    return BRepAlgoAPI_Fuse(a, b).Shape()


def plate_shape(thick=8.0):
    s = box(-70, 70, -32, 32, 0, thick)
    ring = cut(cyl(0, 0, thick, thick + 12, 32.0), cyl(0, 0, thick, thick + 12, 28.75))
    s = fuse(s, ring)
    for x in (-62, 62):
        s = cut(s, cyl(x, 0, -1, thick + 1, 2.75))
    return s


def write_part(d, pid, shape):
    (d / "parts").mkdir(parents=True, exist_ok=True)
    geom.write_step(shape, d / "parts" / f"{pid}.step")
    geom.tessellate(shape).export(d / "parts" / f"{pid}_print.stl")


def T(x, y, z):
    return geom.translation([x, y, z]).tolist()


def good():
    asm = dict(units="mm", printed_parts={"PLATE": dict(material="PLA", infill_pct=30, print_up=[0, 0, 1])}, instances=[
        dict(id="rail", part="frame/2020_extrusion_400mm", transform=T(-200, 0, 10)),
        dict(id="clamp", part="hardware/BESSEY_CM34DR_C-clamp", transform=None),
        dict(id="tn1", part="fasteners/T-nut_2020_drop-in_M5", transform=T(-62, 0, 18.2)),
        dict(id="tn2", part="fasteners/T-nut_2020_drop-in_M5", transform=T(62, 0, 18.2)),
        dict(id="plate", part="PLATE", transform=T(0, 0, 20)),
        dict(id="s1", part="fasteners/SHCS_ISO4762_M5x12", transform=T(-62, 0, 28)),
        dict(id="s2", part="fasteners/SHCS_ISO4762_M5x12", transform=T(62, 0, 28)),
        dict(id="beaker", part="labware/beaker_100mL_PP_EISCO", transform=T(0, 0, 28.2)),
    ])
    fast = [dict(id="s1", receiver="tn1", receiver_type="tnut", clamped="plate", nut_retention="n/a"),
            dict(id="s2", receiver="tn2", receiver_type="tnut", clamped="plate", nut_retention="n/a")]
    loc = [dict(part="beaker", locating_part="plate", feature="ring", lift_out_direction="0 0 1", transport="removed")]
    seq = dict(steps=[dict(name="rail", scope="bench", add=["rail", "clamp", "tn1", "tn2"], insert_dir={"clamp": [0, -1, 0]}),
                      dict(name="plate", scope="bench", add=["plate", "s1", "s2", "beaker"])])
    return dict(asm=asm, fast=fast, loc=loc, seq=seq, parts={"PLATE": plate_shape()})


def clamp_pose():
    """Pose of a C-clamp gripping the fixture rail: copied from the reference's clamp/rail relative pose."""
    ref_asm = PIPE / "work/reference_submission/assembly.json"
    if ref_asm.exists():
        ref = json.load(open(ref_asm))
        by = {r["id"]: np.array(r["transform"]) for r in ref["instances"]}
        rel = np.linalg.inv(by["rail_03"]) @ by["clamp_01"]
    else:  # same pose, saved from the reference so the fixtures run without it
        rel = np.array(json.load(open(PIPE / "tests/clamp_rail_pose.json"))["rel"])
    return (geom.translation([-200, 0, 10]) @ rel).tolist()


def write(name, fx):
    d = OUT / name
    if d.exists():
        shutil.rmtree(d)
    d.mkdir(parents=True)
    for r in fx["asm"]["instances"]:
        if r["id"] == "clamp":
            r["transform"] = clamp_pose()
    json.dump(fx["asm"], open(d / "assembly.json", "w"), indent=1)
    for pid, shp in fx["parts"].items():
        write_part(d, pid, shp)
    for fname, rows, cols in (("fasteners.csv", fx["fast"], ["id", "receiver", "receiver_type", "clamped", "nut_retention"]),
                              ("located.csv", fx["loc"], ["part", "locating_part", "feature", "lift_out_direction", "transport"])):
        with open(d / fname, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=cols)
            w.writeheader()
            w.writerows(rows)
    json.dump(fx["seq"], open(d / "assembly_sequence.json", "w"), indent=1)
    return d


def variants():
    out = {"good": (good(), {})}
    # key blocked: a printed hood over screw s1 installed BEFORE the screw (a box with a blind cavity over the head)
    v = good()
    hood = cut(box(-12, 12, -12, 12, 0, 40), box(-8, 8, -8, 8, 0, 30))
    v["parts"]["HOOD"] = hood
    v["asm"]["printed_parts"]["HOOD"] = dict(material="PLA", infill_pct=30, print_up=[0, 0, 1])
    v["asm"]["instances"].append(dict(id="hood", part="HOOD", transform=T(-62, 0, 28)))
    v["loc"].append(dict(part="hood", locating_part="plate", feature="pocket", lift_out_direction="0 0 1", transport="removed"))
    v["seq"]["steps"][1]["add"] = ["plate", "hood", "s1", "s2", "beaker"]
    out["hood_before_screw"] = (v, {"2.5": False})
    w = copy.deepcopy({k: v[k] for k in ("asm", "fast", "loc", "seq")})
    w["parts"] = v["parts"]
    w["seq"]["steps"][1]["add"] = ["plate", "s1", "s2", "hood", "beaker"]
    out["hood_after_screw"] = (w, {"2.5": True})
    # open-topped hood: the axis is clear but the walls stop the L-key from swinging (short leg) -> long leg down the well must pass
    v = good()
    well = cut(box(-12, 12, -12, 12, 0, 60), box(-8, 8, -8, 8, 0, 60))
    v["parts"]["WELL"] = well
    v["asm"]["printed_parts"]["WELL"] = dict(material="PLA", infill_pct=30, print_up=[0, 0, 1])
    v["asm"]["instances"].append(dict(id="well", part="WELL", transform=T(-62, 0, 28)))
    v["loc"].append(dict(part="well", locating_part="plate", feature="pocket", lift_out_direction="0 0 1", transport="removed"))
    v["seq"]["steps"][1]["add"] = ["plate", "well", "s1", "s2", "beaker"]
    out["deep_well_long_leg"] = (v, {"2.5": True})
    # a well deeper than the long leg: neither end works
    v = good()
    well = cut(box(-12, 12, -12, 12, 0, 160), box(-8, 8, -8, 8, 0, 160))
    v["parts"]["WELL"] = well
    v["asm"]["printed_parts"]["WELL"] = dict(material="PLA", infill_pct=30, print_up=[0, 0, 1])
    v["asm"]["instances"].append(dict(id="well", part="WELL", transform=T(-62, 0, 28)))
    v["loc"].append(dict(part="well", locating_part="plate", feature="pocket", lift_out_direction="0 0 1", transport="removed"))
    v["seq"]["steps"][1]["add"] = ["plate", "well", "s1", "s2", "beaker"]
    out["well_deeper_than_key"] = (v, {"2.5": False})
    # screw too short
    v = good()
    for r in v["asm"]["instances"]:
        if r["id"] == "s1":
            r["part"] = "fasteners/SHCS_ISO4762_M5x8"
    out["short_screw"] = (v, {"2.3": False})
    # screw floating 5 mm above its seat
    v = good()
    for r in v["asm"]["instances"]:
        if r["id"] == "s2":
            r["transform"] = T(62, 0, 33)
    out["floating_head"] = (v, {"2.4": False, "2.3": False})
    # one screw only
    v = good()
    v["asm"]["instances"] = [r for r in v["asm"]["instances"] if r["id"] not in ("s2", "tn2")]
    v["fast"] = v["fast"][:1]
    v["seq"]["steps"][0]["add"] = ["rail", "clamp", "tn1"]
    v["seq"]["steps"][1]["add"] = ["plate", "s1", "beaker"]
    out["single_screw"] = (v, {"3.1": False})
    # screw not scheduled
    v = good()
    v["fast"] = v["fast"][:1]
    out["unscheduled_screw"] = (v, {"2.2": False, "3.1": False})
    # beaker not located
    v = good()
    v["loc"] = []
    out["loose_beaker"] = (v, {"3.3": False})
    # lift-out direction sideways: gravity can pull it out when tilted
    v = good()
    v["loc"][0]["lift_out_direction"] = "1 0 0"
    out["sideways_liftout"] = (v, {"3.2": False})
    # no ring: plate without the locating ring
    v = good()
    s = box(-70, 70, -32, 32, 0, 8)
    for x in (-62, 62):
        s = cut(s, cyl(x, 0, -1, 9, 2.75))
    v["parts"]["PLATE"] = s
    out["no_locating_ring"] = (v, {"3.2": False})
    # plate sunk 2 mm into the rail
    v = good()
    for r in v["asm"]["instances"]:
        if r["id"] == "plate":
            r["transform"] = T(0, 0, 18)
    out["plate_in_rail"] = (v, {"0.6": False, "2.4": False})
    # plate installed before the rail it sits on is fine, but a part trapped under the plate is not insertable from above
    v = good()
    v["parts"]["SHIM"] = box(-5, 5, 12, 30, 0, 6)
    v["asm"]["printed_parts"]["SHIM"] = dict(material="PLA", infill_pct=30, print_up=[0, 0, 1])
    v["asm"]["instances"].append(dict(id="shim", part="SHIM", transform=T(0, 0, 13)))
    v["loc"].append(dict(part="shim", locating_part="plate", feature="slot", lift_out_direction="0 0 1", transport="removed"))
    v["seq"]["steps"][1]["add"] = ["plate", "s1", "s2", "shim", "beaker"]
    out["trapped_shim"] = (v, {"2.7": False, "3.2": False})
    return out


def hexagon(af, z0, z1):
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace
    from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
    from OCP.gp import gp_Pnt, gp_Vec
    import math
    rr = af / math.sqrt(3)
    poly = BRepBuilderAPI_MakePolygon()
    for k in range(6):
        a = math.radians(30 + 60 * k)        # flats at +-X, matching the library nut (across flats along Y is 2 * 4 mm ...)
        poly.Add(gp_Pnt(rr * math.cos(a), rr * math.sin(a), z0))
    poly.Close()
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(poly.Wire()).Face(), gp_Vec(0, 0, z1 - z0)).Shape()


def nut_joint(kind):
    """Two printed blocks bolted with an M5x20 and a hex nut underneath, built off the bench.
    kind: 'hex_pocket' (nut in a hex pocket), 'flat' (nut on a flat face), 'flat_walled' (flat face inside a narrow round well)."""
    import math
    top = cut(box(-15, 15, -15, 15, 10, 16), cyl(0, 0, 9, 17, 2.75))
    if kind == "hex_pocket":
        bot = cut(box(-15, 15, -15, 15, 0, 10), cyl(0, 0, -1, 11, 2.75))
        lib = schema.Library(LIB, CACHE)
        nb = lib.mesh("fasteners/hex_nut_ISO4032_M5").bounds
        # pocket = the nut's own outline grown by 0.1 mm per side, 4.7 mm deep, open downward
        from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
        pocket = hexagon(8.2, 0, 4.7)
        # the library nut has its corners on the X axis (bbox x +-4.62, y +-4.0): rotate the pocket to match
        if (nb[1][0] - nb[0][0]) > (nb[1][1] - nb[0][1]):
            pocket = geom.shape_transformed(pocket, geom.rot_axis([0, 0, 1], math.radians(30)))
        bot = cut(bot, pocket)
        nut_z = 0.0
    else:
        bot = cut(box(-15, 15, -15, 15, 4.7, 10), cyl(0, 0, 4, 11, 2.75))
        if kind == "flat_walled":
            skirt = cut(cyl(0, 0, -40, 4.7, 9.0), cyl(0, 0, -40, 4.7, 5.2))      # round well, 5.2 mm radius: nut spins, driver (r 6) cannot enter
            bot = fuse(bot, skirt)
        nut_z = 0.0
    asm = dict(units="mm", printed_parts={"TOP": dict(material="PLA", infill_pct=30, print_up=[0, 0, 1]),
                                         "BOT": dict(material="PLA", infill_pct=30, print_up=[0, 0, 1])}, instances=[
        dict(id="bot", part="BOT", transform=T(0, 0, 100)), dict(id="top", part="TOP", transform=T(0, 0, 100)),
        dict(id="nut", part="fasteners/hex_nut_ISO4032_M5", transform=T(0, 0, 100 + nut_z)),
        dict(id="scr", part="fasteners/SHCS_ISO4762_M5x20", transform=T(0, 0, 116))])
    return dict(asm=asm, parts={"TOP": top, "BOT": bot}, loc=[],
                seq=dict(steps=[dict(name="joint", scope="sub", add=["bot", "top", "nut", "scr"])]),
                fast=[dict(id="scr", receiver="nut", receiver_type="nut", clamped="top;bot", nut_retention="pocket")])


def nut_variants():
    out = {}
    v = nut_joint("hex_pocket")
    out["nut_in_hex_pocket"] = (v, {"2.6": True})
    v = nut_joint("flat")
    out["nut_on_flat_declared_pocket"] = (v, {"2.6": False})
    v = nut_joint("flat")
    v["fast"][0]["nut_retention"] = "driver"
    out["nut_on_flat_driver_free"] = (v, {"2.6": True})
    v = nut_joint("flat_walled")
    v["fast"][0]["nut_retention"] = "driver"
    out["nut_in_round_well_driver_blocked"] = (v, {"2.6": False})
    v = nut_joint("flat_walled")
    out["nut_in_round_well_declared_pocket"] = (v, {"2.6": False})
    return out


def run_one(d):
    lib = schema.Library(LIB, CACHE)
    sub = schema.load_submission(d, lib, None)
    order = Order(sub)
    res = {}
    for st in (stage0.run(sub, None), stage2.run(sub, order, None), stage3.run(sub, None)):
        for c in st.checks:
            res[c["id"]] = (c["passed"], c["measured"], c["detail"])
    return res


RELEVANT = ("0.6", "2.1", "2.2", "2.3", "2.4", "2.5", "2.6", "2.7", "3.1", "3.2", "3.3")


def main():
    ok_all = True
    rows = []
    cases = [(n, fx, ex, RELEVANT) for n, (fx, ex) in variants().items()]
    cases += [(n, fx, ex, ("2.6",)) for n, (fx, ex) in nut_variants().items()]       # free-standing joints: only the nut check is asserted
    for name, fx, expect_fail, relevant in cases:
        d = write(name, fx)
        r1, r2 = run_one(d), run_one(d)
        same = json.dumps(r1, default=str) == json.dumps(r2, default=str)
        got = {k: r1[k][0] for k in relevant}
        want = {k: expect_fail.get(k, True) for k in relevant}
        ok = got == want and same
        ok_all &= ok
        diff = {k: (got[k], r1[k][2][:90]) for k in relevant if got[k] != want[k]}
        rows.append(dict(fixture=name, expected_failures=sorted(k for k, v in expect_fail.items() if v is False), as_expected=ok, repeatable=same, unexpected=diff))
        print(("OK  " if ok else "BAD ") + f"{name:24s} expected fails {sorted(k for k, v in expect_fail.items() if v is False)}  {'' if ok else diff}")
    json.dump(rows, open(OUT / "fixture_results.json", "w"), indent=1, default=str)
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
