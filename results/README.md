# Results

Each `set*` folder is one frozen prompt/verifier version and its three final runs:

- `RESULTS.md`: the scores and the official deductions.
- `ANALYSIS.md`: a post-run audit, including whether each deduction is a real engineering mistake or a grader artefact.
- `runN/report.md`, `runN/report.json`: the verifier's report, with every measured value and threshold.
- `runN/submission/` (set 3 only): the graded submission, byte-identical to what the grader saw.
  Sets 1 and 2 keep only the solver's `COMPLETION.md`.
- `diagnostics_*`: one-off probes used in the audits. They are kept as a record and assume the original working
  layout, where `pipeline/` was this repo's root. They are not meant to run as-is.

The scores are the official grades from each run's own frozen verifier. Local regrades and probes never replace them.

Run labels: `vN run K` is final run K of the set frozen at verifier vN. `calibration run C1`–`C7` are exploratory runs
on development versions. `v10 excluded run` ran two overlapping solver sessions under one run, so it was left out of
the final set; see `set3_prompt-v7_verifier-v10/excluded_run/INCIDENT.md`.
