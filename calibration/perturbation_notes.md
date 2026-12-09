Notes
- `post_thinned_to_50pct`: PS-01 is printed upright (allowable 10 MPa across layers), so halving its section drops the bump safety factor from 4.4 to below 2 and 4.2 fails, as the overview expected. Scaling the part also opens interference and seating failures around it.
- `scale_base_one_screw` does **not** trip 3.1: the rule counts screws per part, as the overview states it, and the saddle still has two screws into the load cell. A part held to the frame by a single screw but bolted to something else passes. Tightening this to "two screws per joint" is a possible later change; it is not graded now.
- Checks not exercised by a failing case here or in the fixtures: 0.5 (quantities, print volume), 0.8 (smooth motion), 1.2 (keep-out sweep), 1.5 (torque), 4.1 (joint slip), 4.4 (arm-base bolts). 0.1, 0.4 and 0.7 are exercised by `tests/fuzz_format.py` (16 malformed submissions, all graded without a verifier error).
- The verifier image (`docker/verifier/Dockerfile`, linux/amd64; at the time it also ran `tests.selftest` on a baked-in reference) builds and runs `tests.fixtures` and `tests.selftest` during the build: 19 fixtures as expected; reference 1.0 on two identical runs; the three wrong answers score 0.75, 0.75 and 0.0 as recorded.

## Grader corrections after the first platform rollout (2026-12-07)

The first solver run (calibration run C1 (medium)) exposed two grader faults the reference could
not show, because the reference lists its glassware in each mechanism's `moving`:

1. Glassware resting on a mechanism now rides with it whether or not it is listed in `moving`, as the prompt states.
   Before, an equivalent reference with glassware left out of `moving` scored 0.75 (1.3, 1.4, 1.6 failed); now 1.0.
   `tests/selftest.py` holds that case.
2. Parts' collision poses are reset after each stage. Stages 0, 2, 3 and 4 give byte-identical results with and
   without Stage 1, for the reference and for the solver's submission.

Every measured value of the reference is unchanged by the two corrections (check-by-check comparison of the report
before and after: 0 differences).

## Hardening after the first 1.0 (2026-12-07)

calibration run C3 (medium) (medium) scored 1.0. Two rules were added, both passed by the reference unchanged, and one grader
gap was closed (see `HARDENING_PROPOSAL.md` for the measurements behind them):

- Check 1.7, stage travel ≥ 90 mm (reference 97.3 mm). Regraded as submitted: runs 1 / 2 / 3 measure 113 / 108 / 22 mm.
- Check 2.2 rejects pilot holes. Regraded as submitted: runs 1 / 2 / 3 have 6 / 6 / 10 such screws.
- Check 4.3 now computes torsion for a shaft that is wider than the bolt circle along its whole length (it was
  skipped with a note). No result changes on the reference or the three runs.

Under these rules the 1.0 run regrades to 0.5 (fails 1.7 and 2.2). Runs 1 and 2 also fail the travel-fit gate 0.4
now, because they were packed against the old library whose M4x8 screw had no shank.
