"""Scoring: Stage 0 is a gate; the primary score is the mean of the Stage 1-4 pass flags."""
from __future__ import annotations

STAGES = ("stage1", "stage2", "stage3", "stage4")


def compute(report):
    st = report.get("stages", {})
    if report.get("fatal"):
        return dict(primary=0.0, gate_passed=False, stage_pass={s: False for s in STAGES}, note="submission could not be loaded: " + report["fatal"])
    gate = bool(st.get("stage0", {}).get("passed"))
    flags = {s: bool(st.get(s, {}).get("passed")) for s in STAGES}
    frac = {s: (st[s]["n_passed"] / st[s]["n_checks"] if s in st and st[s]["n_checks"] else 0.0) for s in STAGES}
    primary = 0.25 * sum(flags.values()) if gate else 0.0
    return dict(primary=primary, gate_passed=gate, stage_pass=flags, stage_check_fraction=frac,
                ungated=0.25 * sum(flags.values()))


def markdown(report, brief=False):
    sc = report.get("score", {})
    out = [f"# Verification report (verifier {report.get('verifier_version')})", ""]
    if report.get("fatal"):
        out += [f"**Submission could not be loaded:** {report['fatal']}", "", "Score: 0"]
        return "\n".join(out)
    out += [f"**Primary score: {sc.get('primary')}**  (Stage 0 gate {'passed' if sc.get('gate_passed') else 'FAILED'}; "
            f"ungated stage score {sc.get('ungated')})", ""]
    for key, s in report["stages"].items():
        out += [f"## {s['title']}: {'PASS' if s['passed'] else 'FAIL'} ({s['n_passed']}/{s['n_checks']})", "",
                "| Check | Result | Measured | Threshold | Detail |", "|---|---|---|---|---|"]
        for c in s["checks"]:
            det = (c["detail"] or "").replace("|", "/")
            if brief and len(det) > 150:
                det = det[:150] + "..."
            out.append(f"| {c['id']} {c['name']} | {'pass' if c['passed'] else '**FAIL**'} | {c['measured']} {c['unit']} | {c['threshold']} | {det} |")
        out.append("")
    return "\n".join(out)
