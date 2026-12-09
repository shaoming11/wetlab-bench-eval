Stage 2 diagnosis only; frozen input, verifier, submission and official grade unchanged.

Command: OPENBLAS_NUM_THREADS=1 resources/pipeline/.venv/bin/python resources/final_evaluation_v2/diagnostics_run3/stage2_probe.py

The probe loads the exact saved submission with the existing verifier's schema and uses OpenCascade STEP Boolean intersections independently of its FCL/tessellation check. It recomputes nut axial extents, checks the three specified insertion offsets, samples both L-key ends at 0 and 90 degrees against the stated blocker, and obtains one real seated stage2 free-window midpoint before testing its withdrawal. These selected exact tool poses corroborate physical blockage; they are not an independent exhaustive angular search. The official verifier supplies the all-angle scan. The submitted self-check independently has no candidate for all seven flagged screws and explicitly acknowledges the rotor insertion conflict.

Both probe runs passed assertions: 4.9mm screw engagement vs5mm nut height, every exact insertion common volume>2mm3, and stage2 withdrawal at3mm has>7mm3 exact common volume with cradle while its seated pose is clear.
