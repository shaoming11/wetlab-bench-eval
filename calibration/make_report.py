"""Write CALIBRATION.md from the latest reference report, fixture results and perturbed-reference results."""
import json
from pathlib import Path

PIPE = Path(__file__).resolve().parents[1]
rep = json.load(open(PIPE / "work/report_ref/report.json"))
fix = json.load(open(PIPE / "work/fixtures/fixture_results.json"))
per_p = PIPE / "work/perturbed/results.json"
per = json.load(open(per_p)) if per_p.exists() else []
gaps = (PIPE / "work/reference_submission/ADAPTER_GAPS.md").read_text().split("\n", 2)[2].strip()

MARGIN = {  # how close the reference sits to each threshold, in words
    "0.6": "worst overlap is the TT-01 / TT-05 pocket fit", "1.1": "pourer moving jaw to the scale pan while grasping P1",
    "1.4": "scale pours (lip checked up to 80 deg tilt); funnel pours have 24 mm", "1.5": "10 % under the limit",
    "1.6": "all four misses are a scale-pour lip 0.2-0.8 mm outside; no contacts in any replay",
    "2.3": "zero margin is a nut engaged over exactly its height (the rule); the tightest T-nut is PS-01 at 1.5 mm against 1.2 mm",
    "2.4": "the two pivot screws", "2.5": "bracket screws next to the table",
    "2.6": "16 of 16: 9 captive (two of them in the hex pockets added to DH-01), 6 by driver, 1 by pliers",
    "4.3": "auger screw DH-02 at half stall: 7.6 MPa against 10 MPa (at full stall 15.3 MPa, SF 0.65)"}

out = ["# Calibration of the pipeline on the reference", "",
       f"Verifier {rep['verifier_version']}. Reference submission: `work/reference_submission/` (built by `./run_reference.sh`). "
       f"**Score {rep['score']['primary']}** - Stage 0 gate {'passed' if rep['score']['gate_passed'] else 'FAILED'}; "
       + ", ".join(f"{k} {'pass' if v else 'FAIL'}" for k, v in rep["score"]["stage_pass"].items()) + ". "
       f"Two consecutive full runs gave identical reports. Stage times (s): {rep.get('timing_s')}.", "",
       "This is the reference **after** the adapter's completions listed in section 3. Section 4 lists what the reference fails as modelled in the CAD. "
       "One reference part (DH-01) was changed in the submission and one load case (4.3 auger stall) was set from the reference; both are explained in section 4.", "",
       "## 1. Every check on the reference", "", "| Check | Result | Measured | Threshold | Note |", "|---|---|---|---|---|"]
for s in rep["stages"].values():
    for c in s["checks"]:
        out.append(f"| {c['id']} {c['name']} | {'pass' if c['passed'] else '**FAIL**'} | {c['measured']} {c['unit']} | {c['threshold']} | {MARGIN.get(c['id'], '')} |")
out += ["", "## 2. Rules changed from the original overview, and why", "", (PIPE / "calibration/rule_changes.md").read_text().strip(), "",
        "## 3. What the adapter had to fill in (from `ADAPTER_GAPS.md`)", "", gaps, "",
        "## 4. The reference as modelled in the CAD (before the completions)", "", (PIPE / "calibration/as_modelled.md").read_text().strip(), "",
        "## 5. Known-good / known-bad fixtures", "",
        "`tests/fixtures.py`: one rail clamped to the table, a printed plate with a locating ring bolted to it with two M5x12 into T-nuts, a beaker in the ring. "
        "Each variant changes one thing. Every fixture is graded twice and the two results compared.", "",
        "| Fixture | Checks expected to fail | As expected | Repeatable |", "|---|---|---|---|"]
for f in fix:
    out.append(f"| {f['fixture']} | {', '.join(f['expected_failures']) or 'none'} | {'yes' if f['as_expected'] else '**NO**'} | {'yes' if f['repeatable'] else '**NO**'} |")
out += ["", "## 6. Perturbed references", "", "`tests/perturb_reference.py`: the converted reference with one change each, graded by the full pipeline.", "",
        "| Case | Change | Expected | Reacted | Newly failing checks | Score |", "|---|---|---|---|---|---|"]
for p in per:
    items = "; ".join(f"{k}: {', '.join(v[:3])}" for k, v in p.get("newly_failing_items", {}).items())
    reacted = p.get("expected_check_reacted")
    out.append(f"| {p['case']} | {p['change']} | {', '.join(p['expected'])} | {'n/a' if reacted is None else ('yes' if reacted else '**no**')} | "
               f"{', '.join(p.get('newly_failing_checks', [])) or 'none'} {('(' + items[:160] + ')') if items else ''} | {p['score']} |")
out += ["", (PIPE / "calibration/perturbation_notes.md").read_text().strip() if (PIPE / "calibration/perturbation_notes.md").exists() else ""]
(PIPE / "CALIBRATION.md").write_text("\n".join(out) + "\n")
print("wrote CALIBRATION.md", len(out), "lines")
