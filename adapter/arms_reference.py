"""Adapter pass: put the two arms into the reference submission (base poses and replacement jaws from work/arm/arm_fit.json)."""
from __future__ import annotations
import json, sys
from pathlib import Path
import numpy as np

PIPE = Path(__file__).resolve().parents[1]
OUT = PIPE / "work/reference_submission"
OCC = {"GR-01 gripper body": "GR01_body", "GR-02 moving jaw": "GR02_moving_jaw",
       "GR-03 fin-ray finger TPU (A fixed)": "GR03_fixed_finger", "GR-03 fin-ray finger TPU (A moving)": "GR03_moving_finger",
       "GR-03 fin-ray finger TPU (B fixed)": "GR03_fixed_finger", "GR-03 fin-ray finger TPU (B moving)": "GR03_moving_finger"}


def main():
    fit = json.load(open(PIPE / "work/arm/arm_fit.json"))["arms"]
    asm = json.load(open(OUT / "assembly.json"))
    id2path = json.load(open(PIPE / "work/ref_id_to_path.json"))
    arms = {}
    keep = []
    jaws = {"A": [], "B": []}
    for inst in asm["instances"]:
        if not inst["part"].startswith("GR-"):
            keep.append(inst)
            continue
        path = id2path[inst["id"]]
        tag = "A" if "(A" in path else "B"
        key = next(v for k, v in OCC.items() if path.startswith(k))
        g = fit[tag]["gripper"]["parts"][key]
        link = "gripper" if g["rides_on"] == "gripper" else "moving_jaw"
        jaws[tag].append(dict(part=inst["part"], link=link, transform=g["link_from_occurrence"]))
    for tag, a in fit.items():
        arms[a["role"]] = dict(base_transform=a["task_world_from_base"], jaws=jaws[tag])
    asm["instances"] = keep
    asm["arms"] = arms
    json.dump(asm, open(OUT / "assembly.json", "w"), indent=1)
    gaps = ["Arms: the CAD holds each SO-101 as 256 STEP solids in the as-built pose. The submission places the public MuJoCo model instead: "
            "base pose from a 6-DoF fit of the base-link printed parts to their CAD solids (0.4 mm RMS).",
            "Jaws: GR-01 body and the fixed GR-03 finger ride on the `gripper` link, GR-02 and the moving GR-03 finger on `moving_jaw`, "
            "at the poses the CAD gives them relative to the wrist. The CAD has no screws for the gripper parts; none were invented."]
    p = OUT / "ADAPTER_GAPS.md"
    p.write_text(p.read_text() + "\n".join(f"- {g}" for g in gaps) + "\n")
    print("arms:", {k: len(v["jaws"]) for k, v in arms.items()})


if __name__ == "__main__":
    main()
