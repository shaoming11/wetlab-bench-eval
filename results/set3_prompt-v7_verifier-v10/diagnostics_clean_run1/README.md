# Clean v10 final run 1: nut-access diagnosis

Frozen files, saved solver answer and official score are unchanged. Probes import only the fixed v10 source under pipeline/platform/_verifier_ctx and its pinned library. The submission is the grading-time snapshot, independently reported identical to the terminal snapshot.

Commands (from the space root):

- `OPENBLAS_NUM_THREADS=1 resources/pipeline/.venv/bin/python resources/final_evaluation_v4/diagnostics_clean_run1/nut_probe.py`
- `OPENBLAS_NUM_THREADS=1 resources/pipeline/.venv/bin/python resources/final_evaluation_v4/diagnostics_clean_run1/nut_rotation_probe.py`
- `OPENBLAS_NUM_THREADS=1 resources/pipeline/.venv/bin/python resources/final_evaluation_v4/diagnostics_clean_run1/driver_depth_probe.py`

The first probe reproduces declared-driver failures, tests alternative declared modes without changing the actual answer, and checks actual driver/obstacle STEP common volumes. It passed the same assertions twice. The rotation probe samples full nut rotation every15degrees against all nearby installed non-screw obstacles; all exact STEP common volumes are zero. The depth probe tests shallower engagement, demonstrating that the reported driver collision is not solely caused by a deep-seating convention.

Result: the original driver declarations are physically blocked. Ear0 driver/shell overlap is9.93344mm3 at the reported pose; it stays positive until essentially no nut coverage remains. Ear1 driver intersects both shell and auger by large volumes. The solver did not claim nut access had been validated. Its L-key access routine explicitly excludes nut retention.

Separate checker caveat: pocket_test would accept these unchanged nuts if their rows said pocket, due to turned-core gaps0.22/0.12mm being less than the internal0.4mm allowance. The full nuts show no STEP obstruction in the rotation samples; that counterfactual acceptance is not evidence of a real antirotation pocket and is not a proposed repair or replacement grade.
