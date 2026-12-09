# Failure analysis of the frozen wet-lab evaluation

The frozen scores are **0.50, 0.50 and 0.00**, mean **0.333333**. All solver executions and all attached verifier executions completed. The numeric target was met under the frozen grader. **The results do not cleanly establish the intended engineering capability gap:** targeted reproduction found real solver mistakes, grader false positives, and a supplied-part defect.

No frozen prompt, library, environment, verifier, scenario or submission was edited. Official scores remain unchanged. These are post-run diagnostic findings, not replacement grades or assisted solver attempts.

## Outcome by run

| Run | Official score | Strongest supported finding | Interpretation |
| --- | --- | --- | --- |
| 1: v6 run 1 | 0.50 | Failed pour margins occur at effectively zero tilt; all 50 official perturbations have zero contacts. Several retention flags ignore real supports. | The reported failures do not establish a physical motion or retention mistake. Further physical qualification remains incomplete. |
| 2: v6 run 2 | 0.50 | Fixed jaw hits the developer beaker during warm-water pickup; 29/50 perturbed replays have contacts. | Genuine unresolved motion integration and robustness mistakes, mixed with pour-metric and retention artifacts. |
| 3: v6 run 3 | 0.00 | Final drawer floor and end stop overlap by 82 mm³, independently reproduced from exact STEP. | Genuine final-edit regression missed by an audit started before the edit. The gate turns an otherwise strong result into zero. |

All three passed the assembly and load stages. Run 3 also passed every arm-path check. All three explicitly withheld engineering signoff in their `COMPLETION.md`; none claimed a qualified, completed bench.

Runtimes and official reports are in [RESULTS.md](./RESULTS.md). The earlier calibration rollout is excluded.

## Run 1: pour and robustness findings are contaminated by an upright-rim metric

Official failing checks: **1.4** (lip margin −4.1 mm vs ≥0), **1.6** (0/50 vs ≥40), **3.1** (`neck_crown` disconnected) and **3.2** (`feed_end`, `feed_screw` lift-out flags).

The exact nominal pour replay reproduces the funnel margin as **−4.07176 mm at s4/s7, t=21.6 s**, when the beaker tilt is only **0.0000012°**. For samples tilted more than 1°, the nominal minimum margin is **+50.577 mm**.

The grader constructs 72 points on a circular rim and chooses the point with the lowest Z coordinate (`stage1.py`, lines 469–473). At upright, every point is level and there is no unique low lip. Tiny numerical differences select an arbitrary side of the rim. It then compares that arbitrary point to the target opening, even before meaningful tipping. This measures neither the intended lip nor demonstrated spilled liquid. The local replay also produced a different upright developer-pour verdict than the platform, although the stage result stayed failed; this exposes numerical tie sensitivity beyond the reference repeatability tests.

All 50 official perturbed replays report **zero contacts**. Their failures are lip-margin flags (−7.6 to −3.1 mm). Exact state-machine probes of seeded replays 0–2 reproduce the official funnel margins **−4.789, −6.075 and −4.737 mm**, with negative samples only at 0° tilt. Above 1°, their minima are **+27.04, +25.79 and +26.09 mm**. The other 47 were not independently instrumented; do not claim a fully corrected robustness pass.

The solver's nominal checker handles the upright case by choosing a rim point toward the target; its tolerance checker skips the undefined low-rim direction. That explains the discrepancy with its passing checks without implying intentional evasion.

Evidence: [nominal replay](./diagnostics_run1/exact_pour_replay.json), [seeded probes](./diagnostics_run1/robust_pour_probe.json), [diagnostic method](./diagnostics_run1/README.md), and [solver handoff](./run1/submission/COMPLETION.md).

## Run 2: a real collision remained after the solver found it

Official failing checks: **1.1** (0 mm vs ≥3 mm, 288 contact samples), **1.4** (−11.8 mm vs ≥0), **1.6** (0/50 vs ≥40), **3.1** (two rejected arm-pad locating references), and **3.2** (auger flight/motor lift-out flags).

The independent verifier and the solver's own full 50 Hz replay both find the pouring arm's fixed jaw touching the parked developer beaker at **s6, 2.64 s**, during warm-water pickup. The source interpolates joint configurations to the next pickup approach without an obstacle detour that clears that vessel. The solver's handoff explicitly records the same contact and withholds release. This is a known unresolved integration mistake, not an undiscovered test failure or a false success claim.

The official −11.8 mm pour result reproduces as **−11.759775 mm at s3, 9.86 s, tilt 0°**. It occurs at exactly one upright sample; all examined positive-tilt samples through 80° have margins at least **+27.775 mm**. This is the same degenerate rim measurement as Run 1, not evidence of liquid missing the target.

The official 0/50 robustness result is therefore contaminated, but the replay records independently contain **29 contact cases**. Only **21/50** are contact-free, below the required 40 even if the lip artifact is disregarded. Stage 1 still has a supported reason to fail. The solver tested only two opposing mounting-error cases and acknowledged that coverage did not prove robustness.

Evidence: [pour reproduction](./diagnostics_run2/pour_probe_output.json), [probe](./diagnostics_run2/probe_pour.py), [official report](./run2/report.json), and [handoff](./run2/submission/COMPLETION.md#L19).

## Run 3: a late drawer edit invalidated an in-flight check

Official failing checks: **0.6** (0.343 mm mean overlap thickness vs ≤0.300 mm), **3.1** (six rejected arm-seat references), and **3.2** (auger-servo lateral-restraint and electronics lift-out flags).

Independent exact STEP and frozen mesh calculations agree:

| Method | Common volume V | Common surface area A | 2V/A |
| --- | --- | --- | --- |
| Exact OpenCascade STEP Boolean | 82.000000 mm³ | 477.600000 mm² | 0.343383585 mm |
| Frozen verifier mesh Boolean | 82.000313 mm³ | 477.600258 mm² | 0.343384709 mm |

The drawer floor reaches local Z=26.2 mm and X=203 mm. The revised stop begins at X=200.5 mm and Z=25.8 mm. Their common solid is a **2.5 × 82 × 0.4 mm cuboid**. The thickness exceeds the gate by 0.04338 mm; the STEP/mesh difference is only 0.00000112 mm. This is an actual clash, not tessellation noise. The gate scoring rule makes its primary score zero; its ungated stage score is 0.75.

The solver's own static Boolean helper detects the clash on the final files. Its saved passing audit was stale:

1. Static audit launched **20:04:12 UTC**.
2. Drawer correction dispatched **20:09:33 UTC**; final STEP exported **20:09:47–48**.
3. The already-running audit finished at **20:10:59**, reporting no failures from its earlier geometry snapshot.
4. The solver read that output without rerunning the full static check against the final files. A later drawer/arm-clearance check did not test this internal interference.

This is a useful long-horizon failure: a local correction invalidates evidence generated concurrently, and the final handoff combines the revised artifact with an older passing check. A fresh output timestamp does not establish fresh inputs.

The motion work was strong: **6.83 mm** clearance, **10.7 mm** lip margin, **1.723 N·m** torque, **50/50** robustness and **103.1 mm** stage travel. The failure is not that the model could not plan arm paths.

Evidence: [independent overlap measurements](./diagnostics_run3/overlap_probe.json), [probe](./diagnostics_run3/overlap_probe.py), audit-launch trace (raw solver log, not included), edit trace (raw solver log, not included), and [run-specific diagnosis](./diagnostics_run3/ANALYSIS.md).

## Stage 3: the failed retention stage overstates physical evidence

The frozen Stage 3 replay was run twice locally and reproduced all three official reports identically. Isolated, in-memory diagnostic variants and exact STEP translation probes separate several causes. They are not official regrades.

### Connectivity graph omits valid physical endpoints

- Run 1 locates `neck_crown` on the flask. The graph deliberately excludes labware nodes, so it cannot connect the crown through the flask to its support. Adding only that missing endpoint chain makes it connected to the table. This shows a graph limitation, not a proven loose crown.
- Runs 2 and 3 use `arm:pourer`/`arm:transfer` as locating endpoints for arm pads/seats. Arms are graph nodes and are valid fastener clamped fields, but located-row validation accepts only ordinary instance IDs or `table`. These references are rejected before their geometry is evaluated. Adding their declared endpoint edges restores graph connectivity. The format restriction is not a physical test of the seat's fit; actual antirotation still requires inspection.

### Tilt proxy ignores some restraints in the full assembly

The tilt loop checks only the named locator and the declared lift-out direction. It does not account for the located part's screws or a different installed stop.

- **Run 1 `feed_end`:** held by two scheduled screws. Removing its redundant located row in memory removes that tilt flag without changing any geometry or fastener.
- **Run 1 `feed_screw`:** the installed, bolted `feed_end` obstructs axial translation between **0.5 and 1.0 mm**. Exact STEP common volume at 1 mm is **28.51 mm³**. A gravity component along the declared vector does not prove escape.
- **Run 2 `auger_motor`:** held by two screws. Removing its redundant located row removes that flag.
- **Run 2 `auger_flight`:** translation toward the coupler is blocked between **2 and 4 mm**; the other direction is blocked by the barrel between **0.5 and 1 mm**. The bare lift-vector test ignores these surrounding stops. These sampled probes bound axial motion; they do not constitute full dynamic stability verification.
- **Run 3 `auger_servo`:** held by two screws. Removing its redundant located row removes its lateral-play flag.
- **Run 3 `electronics`:** its named drawer is open in the declared removal direction, but the separate two-bolt `end_gate` blocks it between **0.5 and 1 mm**; exact common volume at 1 mm is **442.8 mm³**. The checker ignores this installed stop.

Do not describe all Stage 3 findings as proven loose assemblies. There may be real retention or tipping weaknesses, but the frozen proxy does not establish these particular failures correctly. Conversely, passing Stage 3 would not prove tipping stability: Run 2's own handoff identifies an ungraded scale-pan support issue.

Evidence: [repeatable Stage 3 diagnostics](./diagnostics_stage3/analysis.json), [script](./diagnostics_stage3/analyze.py), [Run 2 bidirectional axial probes](./diagnostics_stage3/run2_axial.json). Key implementation: `stage3.py` line 22 excludes labware, line 65 rejects arm locating endpoints, and lines 144–183 evaluate the named locator without fastener/end-stop restraint.

## Supplied screw geometry is inconsistent with the specified key

Runs 2 and 3 identified a real asset problem. Independent OpenCascade checks confirm that the complete rotational envelope of the specified **2.5 mm AF** key remains **0.65649 mm** away from the metal of supplied M3×8, ×16, ×20 and ×25 screw sockets, with zero overlap. A coaxial key cannot drive those modeled sockets.

This is a task-input defect. The assembly access check passes because it measures collision-free access and swing, not torque transmission at the socket. Thus a passing assembly stage cannot be read as full physical assembly qualification. The solver correctly distinguished those claims. The load-cell tap pattern is likewise manifest-based because its exchanged solid does not contain the tapped bores; that abstraction must be explicit in the report.

Evidence: [socket probe](./diagnostics_run2/probe_socket.py), [measurements](./diagnostics_run2/socket_probe_output.json).

## What the results support

The clearest demonstrated solver weaknesses are **closing a motion-integration mistake already found by its own checks** (Run 2) and **keeping verification synchronized with late geometry edits** (Run 3). All runs did substantial CAD, kinematics, packing, assembly-access and load-analysis work. None used the four-hour ceiling or crashed; solver phases lasted about 58–67 minutes. Their explicit HOLD dispositions are positive engineering judgment and should not be rewritten as overconfident completion claims.

The official mean meets the numeric target. The grader/input defects weaken the interpretation of that mean, particularly Run 1. The earlier reference and negative tests were insufficient to establish fairness across different valid representations and degenerate motion states. A corrected physical score is **not** established by these probes; do not silently rescore or substitute one.

For a future revision, test upright-to-pour transitions and numerical invariance; represent arm and glassware locating chains; include screws and all installed stops in retention analysis; reconcile screw sockets with tools; and require self-check outputs to identify immutable input geometry hashes. Changes to task assets or grading create a new evaluation version requiring new validation, a new freeze and three new final runs. No such changes or launches were made here.

Reproduction integrity: frozen-source SHA256 values still match the freeze record. The examined assembly, schedule, located rows, handoffs and Run 3 drawer STEP files match their saved terminal workspace archives ([integrity results](./diagnostics_stage3/workspace_integrity.json)). Diagnostic scripts/results are outside the frozen inputs. Fix/regression implementation was intentionally omitted because this request is analysis of a frozen evaluation.
