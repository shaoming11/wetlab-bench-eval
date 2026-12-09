"""CLI:  python -m wetlab_verify <submission_dir> --library <library_dir> --out <report_dir>"""
from __future__ import annotations
import argparse, json, sys, time
from pathlib import Path
from . import __version__, geom, schema, stage0, stage2, stage3, score
from .world import Order


def verify(sub_dir, lib_dir, out_dir, cache=None, stages=("0", "1", "2", "3", "4")):
    t0 = time.time()
    lib = schema.Library(Path(lib_dir), cache)
    report = dict(verifier_version=__version__, submission=str(sub_dir), stages={})
    try:
        sub = schema.load_submission(Path(sub_dir), lib, cache)
    except schema.SubmissionError as e:
        report["fatal"] = str(e)
        report["score"] = score.compute(report)
        return report
    arms = None
    try:
        from . import arm
        arms = arm.Arms(sub)
    except schema.SubmissionError as e:
        sub.problems.append(str(e))
    except ImportError:
        arms = None
    order = Order(sub, extra_ids=[f"arm:{n}" for n in (arms.names if arms else [])])
    timing = {}
    def run(key, fn):
        t = time.time()
        report["stages"][key] = fn().to_dict()
        timing[key] = round(time.time() - t, 1)
        # the motion replay moves instances' collision objects; every stage must start from the assembled pose
        for x in sub.instances.values():
            if x._obj is not None:
                geom.fcl_set(x._obj, geom.translation([0.0, 0.0, 0.0]))
    traj = {}
    def s0():
        nonlocal traj
        st = stage0.run(sub, arms)
        if arms is not None:
            from . import stage1
            traj = stage1.gates(sub, arms, st)
        else:
            st.add("0.7", "Trajectories present, continuous, within URDF joint limits", False, None, None, "", "arms are not defined")
            st.add("0.8", "Smooth motion (velocity, acceleration, jerk, singularity margin, tool speed)", False, None, None, "", "arms are not defined")
        return st
    if "0" in stages or "1" in stages:
        run("stage0", s0)
    if "1" in stages:
        from . import stage1
        from .report import Stage
        def s1():
            if arms is None:
                st = Stage("stage1", "Stage 1: arm paths")
                st.add("1.0", "Replay inputs", False, None, None, "", "arms are not defined")
                return st
            return stage1.run(sub, arms, traj)
        run("stage1", s1)
    if "2" in stages:
        run("stage2", lambda: stage2.run(sub, order, arms))
    if "3" in stages:
        run("stage3", lambda: stage3.run(sub, arms))
    if "4" in stages:
        from . import stage4
        run("stage4", lambda: stage4.run(sub, arms, traj))
    report["timing_s"] = timing
    report["score"] = score.compute(report)
    report["wall_s"] = round(time.time() - t0, 1)
    return report


def main(argv=None):
    ap = argparse.ArgumentParser(prog="wetlab_verify")
    ap.add_argument("submission")
    ap.add_argument("--library", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--cache", default=None)
    ap.add_argument("--stages", default="0,1,2,3,4")
    a = ap.parse_args(argv)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rep = verify(a.submission, a.library, out, Path(a.cache) if a.cache else None, tuple(a.stages.split(",")))
    json.dump(rep, open(out / "report.json", "w"), indent=1, default=float)
    (out / "report.md").write_text(score.markdown(rep))
    print(score.markdown(rep, brief=True))
    return 0


if __name__ == "__main__":
    sys.exit(main())
