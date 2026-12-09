# Run 3: drawer interference diagnosis

This analysis reads the saved submission of v6 run 3 and its frozen-verifier report. It changes no submission, task or verifier file.

## Gate 0.6 is reproduced

`overlap_probe.py` independently loads the delivered `ControllerDrawer.step` and `DrawerStop.step`, applies the `assembly.json` transforms, and runs both OpenCascade solid Common and the frozen verifier's mesh Boolean helper.

| Method | Common V (mm³) | Common A (mm²) | 2V/A (mm) |
|---|---:|---:|---:|
| OpenCascade exact solid | 82.0000000000 | 477.6000000000 | 0.3433835846 |
| Frozen verifier mesh Boolean | 82.0003128052 | 477.6002578735 | 0.3433847091 |
| Analytical rectangular intersection | 82 | 477.6 | 0.3433835846 |

The gate permits 0.3 mm. The excess is 0.0433836 mm (14.5%); disagreement between exact-solid and meshed results is only 0.00000112 mm. This is a reproducible nominal geometric clash, not tessellation or round-off noise.

The construction at `submission/source/build.py:114` gives the drawer floor a top at local Z=26.2 and extends it through local X=203. At line 118 the stop begins at local X=200.5, Z=25.8 and runs Y=4..86. Both are placed by the same transform (-100,264,0), so their common material is the rectangular region X=100.5..103, Y=268..350, Z=25.8..26.2. Its dimensions are 2.5 × 82 × 0.4 mm. The delivered rigid parts therefore have 0.4 mm of nominal penetration; resolving it requires some geometric clearance or deformation. The analysis does not assert that a printed physical specimen could never be forced together.

## The solver's own audit contradicts the final geometry

`submission/static_audit.json` says `failures: []`. Its delivered checker (`source/static_audit.py:8–21`) uses exact OpenCascade Common and the same volume/thickness gate. Calling that exact `common` helper on the final two STEP shapes gives 82 mm³ and 0.3433835846 mm. The pair is not exempt as a fastener/receiver or by category, and its AABB prefilter does not skip it. Consequently that source, run afresh on those final files, would flag the pair.

The trace establishes the missed-check mechanism as failing to invalidate and rerun a check after a late CAD edit. At **20:04:12.213 UTC** the solver launches `python submission/source/static_audit.py >/tmp/statfinal.log` in parallel with insertion, tool, handling and registration checks (`static_trace.json`, first entry's full command payload). It then dispatches the drawer correction at **20:09:33.892**, and the final STEP files are written at **20:09:47.6597** and **20:09:48.4517**. The pre-edit audit finishes at **20:10:59.9748**; its `failures: []` output is read at **20:11:07** and the old log is still consulted at **20:13:04**. There is no post-edit static-audit launch in the saved focused trace.

The code loads submission metadata at import (`source/geometry.py:11`), initializes its bounds from meshes once at the start (`source/static_audit.py:11`), and caches BRep/mesh objects in that process (`geometry.py:13–21`). Those are snapshots, not a guarantee of fresh geometry while another process rewrites STEP files. Its persistent mesh cache also uses part names and modification times rather than content hashes. No separate cache-corruption bug is needed to explain this case: the final design was changed while its pre-edit validation was running, and the check was not repeated. The post-edit report timestamp misleadingly looks fresh even though the audited geometry was loaded earlier. See `static_trace.json` and `trace_window.json`.

The final drawer-clearance check only establishes separation from sampled arm envelopes (`source/drawer_clearance.py:5–12`, saved minimum 89.2508 mm). It does not check the revised stop against the drawer itself.

## Strong motion results and conservative signoff

The official report passes every Stage 1 check: minimum clearance 6.83 mm versus 3 mm; minimum pour margin 10.7 mm versus zero; peak arm torque 1.723 N·m versus 2.23; robustness 50/50 versus 40; stage travel 103.1 mm versus 90. Motion smoothness also passes, and Stage 2 and Stage 4 pass entirely. The zero score comes from gate 0.6 despite an ungated stage score of 0.75.

The solver does not claim release success. `COMPLETION.md:1–3` says "NOT COMPLETE" and declines all three release claims. Lines 22, 30 and 38 explain its concerns: continuous base-error coverage and carousel range remain unproven; several supplier screw socket solids appear unable to engage a nominal key; load certification depends on applicable preloads and transport restraint. Those are its stated reservations, not the frozen verifier's reasons for the zero grade. Its claims about socket geometry and commissioning need separate review; they do not invalidate the reproduced drawer clash.

The separate Stage 3 interpretation is handled in the cross-run retention audit.
