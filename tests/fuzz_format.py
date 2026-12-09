"""Malformed submissions must come back as graded reports (failed checks), never as verifier tracebacks.
Run: .venv/bin/python -m tests.fuzz_format"""
import copy, json, shutil, sys, tempfile
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wetlab_verify.__main__ import verify
PIPE = Path(__file__).resolve().parents[1]
REF, LIB, CACHE = PIPE / "work/reference_submission", PIPE / "task/library", PIPE / "work/meshcache"


def mutate(d, fname, fn):
    p = d / fname
    o = json.load(open(p))
    fn(o)
    json.dump(o, open(p, "w"))


CASES = {
    "event_without_t": lambda d: mutate(d, "process.json", lambda o: o["events"][0].pop("t")),
    "event_bad_arm": lambda d: mutate(d, "process.json", lambda o: o["events"][0].update(arm="left")),
    "objects_missing_P1": lambda d: mutate(d, "process.json", lambda o: o["objects"].pop("P1")),
    "process_move_unknown_mechanism": lambda d: mutate(d, "process.json", lambda o: o["mechanisms"][0].update(name="nope")),
    "process_is_a_list": lambda d: (d / "process.json").write_text("[]"),
    "mechanism_without_axis": lambda d: mutate(d, "assembly.json", lambda o: o["mechanisms"]["carousel"].pop("axis_dir")),
    "mechanisms_is_a_list": lambda d: mutate(d, "assembly.json", lambda o: o.update(mechanisms=[])),
    "arms_missing": lambda d: mutate(d, "assembly.json", lambda o: o.pop("arms")),
    "arm_jaw_bad_link": lambda d: mutate(d, "assembly.json", lambda o: o["arms"]["pourer"]["jaws"][0].update(link="elbow")),
    "instance_without_transform": lambda d: mutate(d, "assembly.json", lambda o: o["instances"][0].pop("transform")),
    "print_up_missing": lambda d: mutate(d, "assembly.json", lambda o: o["printed_parts"]["PS-01"].pop("print_up")),
    "sequence_steps_missing": lambda d: (d / "assembly_sequence.json").write_text("{}"),
    "modules_bad_transform": lambda d: mutate(d, "modules.json", lambda o: o["modules"][0].update(packed_transform="x")),
    "trajectory_truncated": lambda d: (d / "trajectories/s3_pourer.csv").write_text("t,q1,q2,q3,q4,q5,q6\n0,0,0,0,0,0\n"),
    "fasteners_csv_wrong_header": lambda d: (d / "fasteners.csv").write_text("screw,nut\na,b\n"),
    "located_bad_vector": lambda d: (d / "located.csv").write_text("part,locating_part,feature,lift_out_direction,transport\nTT-01,TT-05,pocket,up,removed\n"),
}


def main():
    bad = 0
    for name, fn in CASES.items():
        d = Path(tempfile.mkdtemp(prefix="fz_")) / "sub"
        shutil.copytree(REF, d)
        fn(d)
        try:
            rep = verify(d, LIB, d.parent / "rep", cache=CACHE, stages=("0", "1", "2", "3", "4") if "trajectory" not in name else ("0", "1"))
            fails = [c["id"] for s in rep.get("stages", {}).values() for c in s["checks"] if not c["passed"]]
            print(f"OK   {name:34s} score {rep['score']['primary']}  failing {fails[:8]} {rep.get('fatal', '')[:60]}")
        except Exception as e:
            bad += 1
            print(f"CRASH {name:33s} {type(e).__name__}: {str(e)[:120]}")
        shutil.rmtree(d.parent, ignore_errors=True)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
