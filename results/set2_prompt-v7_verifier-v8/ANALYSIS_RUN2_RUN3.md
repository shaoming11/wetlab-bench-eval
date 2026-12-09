# Audit of revised final runs 2 and 3

These are the new finals on frozen scenario: prompt/library v7 and verifier v8. Official scores remain **run 2: 0.25; run 3: 0.50**. No solver was resumed or steered; no frozen inputs or verifier files were edited. Diagnostics use terminal saved submissions. These findings do not establish corrected physical scores.

## Conclusion

Both submissions contain genuine motion and assembly mistakes sufficient to explain their Stage 1 and Stage 2 losses. No reproduced verifier defect rescues those stages. Run 2's Stage 3 loss is a **missing declared connection**, with an important physical qualification: it does not prove the scale pan would float or fall off. Both solvers explicitly withheld release/sign-off.

## Run 2 — v8 run 2

Solver runtime: **37 min 31.897 s**, from Codex starting/completed log timestamps. Gate and Stage 4 pass; Stages 1, 2, 3 fail.

| Check | Official measurement / requirement | Diagnosis |
|---|---|---|
| 1.1 Clearance | 0.27 mm / at least 3 mm | Reproduced for the pourer's moving jaw versus the parked developer beaker, s6 at 5.3 s. Independent exact-STEP distance is 0.25188 mm. This is an inadequate approach corridor. A contact-free nominal path is insufficient when 3 mm clearance is required. |
| 1.6 Base-error robustness | 29/50 / at least 40/50 | All 21 rejected replays report actual jaw/developer contacts, with positive pour margins. This is not the previous upright-pour artifact. |
| 2.7 Insertion | 1 blocked part / none | Exact STEP common volume is 540.0 mm³ between sense_strap and the already installed scale_foot at 5 mm remaining travel along the declared direction; zero at the final position. Genuine sequence/insertion error. |
| 3.1 Connectivity | 2 disconnected parts / none | Pan and sense_strap have two screws joining them to each other but no declared edge to the load cell/table chain. Both touch the load cell at zero gap, and the source intentionally forms an external clamp. An in-memory locator declaration to the valid load-cell instance makes Stage 3 pass without geometry changes. Thus the saved declaration is incomplete; the graph flag alone does not establish physical looseness. Actual clamp retention still requires engineering judgment. |

The public prompt requires clearance, tolerance robustness, unobstructed declared insertion, and declared connections. The solver's final review explicitly identified a separate failed grasp tolerance case and withheld release. Its own nominal collision screening used 0.20 s samples and events; it did not certify continuous clearance. Its replay also stores one minimum per body pair without a step key: intended near-contact during s3 release obscures the separate s6 near-pass in the summary. Selected exact insertion tests did not cover the strap. Neither incomplete checking nor stopping after discovering a blocker makes the final geometry satisfy the task.

Evidence: [official report](./run2/report.md), [solver final review](./run2/submission/COMPLETION.md), [probe results](./diagnostics_run2/probe_results.json), [locator diagnostic](./diagnostics_run2/locator_probe.json).

## Run 3 — v8 run 3

Solver runtime: **33 min 0.151 s**. Gate and Stages 3–4 pass; Stages 1–2 fail.

| Check | Official measurement / requirement | Diagnosis |
|---|---|---|
| 1.1 Clearance | 0 mm / at least 3 mm | Exact STEP intersection between fixed jaw and developer beaker is 13.5594 mm³ at s6 3.98 s, 97.3068 mm³ at 4.00 s, 928.1339 mm³ at 4.20 s. This is real penetration, not a tessellation/tangency artifact. Its own final review reports the same 3.98 s contact. |
| 1.6 Robustness | 0/50 / at least 40/50 | All 50 official rejected replays report jaw/developer contact at s6 4.0 s, with positive pour margins. Directly reproduced all 50 seeded contacts at that pose using both FCL and exact STEP, 47.24–117.69 mm³ overlap. All perturbations are within the stated bounds; exact event-time object placement also gives 50/50 contacts. Neither the previous pour bug nor sampled release placement explains the failure. |
| 2.3 Thread engagement | 4.9 mm / full 5.0 mm nut height | Two M5×25 pourer-foot screws end 0.1 mm inside the far nut face. Exact dimensions support the literal full-height rule. This is a small dimensional miss and does not by itself establish catastrophic joint weakness. |
| 2.5 Tool access | 7 screws without a valid access/withdrawal witness / none | Four auger-hub screws and scale1/2 have obstructed tool access; stage2 has 258.5° seated swing but blocked withdrawal. Exact selected poses corroborate obstructions: auger head 10.825 mm³; pan 110.851 mm³; stage cradle 7.297 mm³ at 3 mm withdrawal. The solver's own tool evidence independently lacks candidates for all seven. Selected STEP poses are corroboration; the official angular scan supplies the full search. |
| 2.7 Insertion | 3 blocked parts / none | Exact new intersections: rotor/head 27.053 mm³ at 2 mm remaining travel; servo/head 18.919 mm³ at 1 mm; upright/deck 3,887.569 mm³ at 40 mm. All have zero overlap in the final pose. These are real assembly-sequence errors. |

The solver explicitly called its revision incomplete, identified the motion contact, found an auger obstruction of 865.61 mm³ at 95 mm remaining travel, and reported that 15/44 screws lacked a tool-access witness. These are unresolved known mistakes, not a false claim of successful release.

Evidence: [official report](./run3/report.md), [solver final review](./run3/submission/COMPLETION.md), [exact motion probe](./diagnostics_run3/motion_probe.json), [all-50 robustness probe](./diagnostics_run3/robust_probe.json), [Stage 2 probes](./diagnostics_run3/stage2_probe.json), [probe method limits](./diagnostics_run3/STAGE2_METHOD.md).

## Limits

The audit targets the failing checks, not complete manufacturing qualification. Stage 3 retains the explicitly stated graph/tilt proxy conventions. Reproducing a failed check does not certify every passing check, and a counterfactual declaration is diagnostic evidence only. Official scores are unchanged.
