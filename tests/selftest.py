"""Verifier self-test (run inside the verifier image build): the converted reference must pass every check (score 1.0),
an equivalent way of writing it (glassware not listed in `moving`) must also score 1.0, six deliberately wrong answers
must each lose the stage they break, grading the reference twice must give identical reports, and a pour that starts
with the beaker upright and tips about its lip over the target must measure as on target.

  python -m tests.selftest            exits non-zero on any mismatch
"""
from __future__ import annotations
import json, shutil, sys, tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wetlab_verify.__main__ import verify
from tests import perturb_reference as P

PIPE = Path(__file__).resolve().parents[1]
REF = PIPE / "work/reference_submission"
LIB = PIPE / "task/library"
EXPECT_REFERENCE_FAILS = []
EXPECT_REFERENCE_SCORE = 1.0
EXPECT_REFERENCE_FEA_MPA = {"DH-02": 8.19, "ST-13": 18.37, "TT-02": 1.74}      # Gmsh 4.8.4 + CalculiX 2.20, recipe stall-fea-3


def strip(rep):
    rep = json.loads(json.dumps(rep, default=float))
    rep.pop("timing_s", None)
    rep.pop("wall_s", None)
    rep.pop("submission", None)
    return rep


def pour_cases(cache):
    """Check 1.4 on synthetic pours: the developer beaker tips about its lip, the lip held 60 mm above P1's rim.
    Each case is a declared pour sampled at the given tilts; `off` is how far the lip is from the target's centre.
    Returns [(name, ok, margin)] and the target's rim radius (the margin of a lip held over the centre)."""
    import math
    import numpy as np
    from wetlab_verify import arm, geom, schema, stage1
    from wetlab_verify.report import Stage
    sub = schema.load_submission(REF, schema.Library(LIB, cache), cache)
    arms = arm.Arms(sub)
    rp = stage1.Replay(sub, arms, stage1.gates(sub, arms, Stage("stage0", "gates")))
    objects = sub.process["objects"]
    src, tgt = objects["developer"], objects["P1"]

    def rim(i):
        lm = rp.I[i].local_mesh
        top = lm.vertices[lm.vertices[:, 2] > lm.bounds[1][2] - 0.5]
        c = np.array([*(top[:, :2].min(0) + top[:, :2].max(0)) / 2, lm.bounds[1][2]])
        return (rp.I[i].T @ np.append(c, 1))[:3], float(np.linalg.norm(top[:, :2] - c[:2], axis=1).max())
    (cs, rs), (ct, rt) = rim(src), rim(tgt)
    lip0 = cs - np.array([rs, 0, 0])        # the lip is the rim point on the -X side
    delta = {i: np.eye(4) for i in rp.I}
    tilts_ok = [True]

    def pour(tilts, off=lambda deg: 0.0):
        lip = stage1.PourLip()
        for deg in tilts:
            delta[src] = geom.translation(ct + [0, off(deg), 60]) @ geom.rot_axis([0, 1, 0], -math.radians(deg)) @ geom.translation(-lip0)
            margin, tilt = rp.pour_measure(src, delta, tgt)
            tilts_ok[0] &= abs(tilt - deg) < 1e-3
            lip.add(margin, tilt)
        return lip

    miss = rt + 10.0                         # lip 10 mm outside the target's rim
    late_off = lambda deg: miss if deg > 80.0 else 0.0
    on, out = (lambda m: m is not None and abs(m - rt) < 0.5), (lambda m: m is not None and abs(m + 10.0) < 0.5)
    cases = []
    # starts upright: a level rim has no lowest point and must not be measured (it used to be, at an arbitrary rim point)
    lip = pour((0.0, 0.5, 1.0, 2.0, 10.0, 45.0, 80.0, 100.0))
    band = [d for d in (0.0, 0.5, 1.0, 80.0, 80.5, 150.0) if stage1.lip_is_measured(d)]
    cases.append(("from_upright", band == [1.0, 80.0, 80.5, 150.0] and on(lip.margin) and lip.passed, lip.margin))
    # declared wholly above 80 deg, lip on target: measured over the whole pour and passes (it used to get no measurement and fail)
    lip = pour((95.0, 100.0, 112.0))
    cases.append(("declared_late_on_target", on(lip.margin) and lip.passed, lip.margin))
    # declared wholly above 80 deg, lip 10 mm outside: fails on a measured margin, not on a missing one
    lip = pour((95.0, 100.0, 112.0), lambda deg: miss)
    cases.append(("declared_late_off_target", out(lip.margin) and not lip.passed, lip.margin))
    # on target up to 80 deg, 10 mm outside above it: fails, the whole declared pour counts (above 80 deg used not to be counted)
    lip = pour((10.0, 45.0, 79.5, 85.0, 112.0), late_off)
    cases.append(("leaves_target_above_80", out(lip.margin) and not lip.passed, lip.margin))
    # starts just above 80 deg, off target
    lip = pour((80.5, 85.0, 112.0), late_off)
    cases.append(("starts_80.5_off_target", out(lip.margin) and not lip.passed, lip.margin))
    # on target but never tipped far enough to empty
    lip = pour((1.0, 30.0, 70.0))
    cases.append(("stops_at_70", on(lip.margin) and not lip.passed, lip.margin))
    # never tilted: nothing to measure, and not a pour
    lip = pour((0.0, 0.5))
    cases.append(("never_tilted", lip.margin is None and not lip.passed, lip.margin))
    return [(n, bool(ok and tilts_ok[0]), m) for n, ok, m in cases], rt


def main():
    tmp = Path(tempfile.mkdtemp(prefix="wetlab_selftest_"))
    cache = tmp / "cache"
    ok = True
    cases, rt = pour_cases(cache)
    for name, good, margin in cases:
        shown = "none" if margin is None else f"{margin:.2f} mm"
        print(f"pour {name}: lip margin {shown} (target rim radius {rt:.2f}): {'ok' if good else 'WRONG'}")
        ok &= good
    r1 = verify(REF, LIB, tmp / "r1", cache=cache)
    r2 = verify(REF, LIB, tmp / "r2", cache=cache)
    same = json.dumps(strip(r1), sort_keys=True) == json.dumps(strip(r2), sort_keys=True)
    failing = sorted(c["id"] for st in r1["stages"].values() for c in st["checks"] if not c["passed"])
    print("reference score", r1["score"]["primary"], "failing checks", failing, "| repeat identical:", same)
    # recorded reference result: every check passes
    ok &= failing == EXPECT_REFERENCE_FAILS and abs(r1["score"]["primary"] - EXPECT_REFERENCE_SCORE) < 1e-9 and same
    # same design written a second valid way: glassware on the carousel and the stage is not listed in `moving`
    d = tmp / "glassware_not_listed_as_moving"
    shutil.copytree(REF, d)
    P.e_glassware_not_listed_as_moving(d)
    rep = verify(d, LIB, tmp / "glassware_rep", cache=cache)
    eq_fail = sorted(c["id"] for st in rep["stages"].values() for c in st["checks"] if not c["passed"])
    print("glassware_not_listed_as_moving: score", rep["score"]["primary"], "(expected 1.0); failing checks", eq_fail)
    ok &= abs(rep["score"]["primary"] - 1.0) < 1e-9 and not eq_fail
    # the reference's FEA stresses (check 4.3) must stay at their recorded values: a drift means the tools or recipe changed
    got_fea = {q["part"]: q.get("peak_MPa") for c in r1["stages"]["stage4"]["checks"] if c["id"] == "4.3" for i in c["items"] for q in i.get("parts", [])}
    for part, want in EXPECT_REFERENCE_FEA_MPA.items():
        g = got_fea.get(part)
        good = g is not None and abs(g - want) <= 0.03 * want
        print(f"reference FEA {part}: {g} MPa (recorded {want}, band 3 %): {'ok' if good else 'DRIFT'}")
        ok &= good
    cases = [("scale_screw_too_short", P.p_short_bridge_screw, 0.75, "stage2"),
             ("stage_travel_50mm", P.p_stage_travel_short, 0.75, "stage1"),
             ("screw_into_pilot_hole", P.p_screw_into_pilot_hole, 0.75, "stage2"),
             ("bracket_fasteners_deleted", P.p_delete_bracket_fasteners, 0.75, "stage3"),
             ("auger_screw_necked", P.p_necked_auger_screw, 0.75, "stage4"),
             ("part_in_front_keepout", P.p_part_into_keepout, 0.0, "stage0")]
    for name, fn, want, stage in cases:
        d = tmp / name
        shutil.copytree(REF, d)
        fn(d)
        rep = verify(d, LIB, tmp / (name + "_rep"), cache=cache)
        got = rep["score"]["primary"]
        failed_stage = not rep["stages"][stage]["passed"]
        print(f"{name}: score {got} (expected {want}); {stage} failed: {failed_stage}")
        ok &= abs(got - want) < 1e-9 and failed_stage
    print("SELFTEST", "PASSED" if ok else "FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
