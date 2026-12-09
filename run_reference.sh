#!/bin/sh
# Rebuild the public library, convert the reference into a submission, and grade it. Run from the repo root.
# Needs the reference bundle: set WETLAB_REF_ROOT (default ./private), see README.
set -e
PY=${PY:-.venv/bin/python}
$PY library_build/build_library.py
$PY adapter/build_reference_submission.py
$PY -m adapter.arm_fit            # fits the SO-101 model to the reference arms -> work/arm/arm_fit.json
$PY -m adapter.ref_trajectories   # reference arm paths -> joint trajectories
$PY -m adapter.arms_reference
$PY adapter/complete_reference.py
$PY library_build/set_quantities.py
OMP_NUM_THREADS=1 $PY adapter/finish_reference.py
$PY -m wetlab_verify work/reference_submission --library task/library --out work/report_ref --cache work/meshcache
