# Portable two-arm wet-lab bench: an integrated mechanical design evaluation

**9 December 2026 · Draft for participant review**

Engineering topic, reference design and motivation supplied by the participant; task packaging, verifier implementation, experiments and evidence collation assisted by agents. The report's engineering interpretation awaits participant review before submission.

## 1. Result

Three independent Astra 6.2 (`gpt-6.2-astra`) runs at `xhigh` effort scored **0.75, 0.75 and 0.50** on one frozen evaluation. Their mean is **0.6667**. None achieved full credit; the assessment's written target of a mean below 0.5 was **not met**.

The strongest observed problems were human assembly access and the integration of parts with a feasible assembly sequence. Independent STEP probes confirmed blocked nut-driver access in Run 1 and two blocked insertion paths in Run 3. Other deductions concern the submitted fastening/locator representation: Run 2's deduction does not establish that its actual assembled clamp lacks physical restraint. All three runs passed the frozen motion and load checks, and all three withheld an unconditional completion or release claim.

These results show specific incomplete engineering outcomes within the evaluation's models. They do not establish human parity or a universal model failure rate.

## 2. Engineering question and long-horizon rationale

The task is to design the complete mechanical system for a carry-on-portable wet-lab bench that performs an elephant-toothpaste demonstration on a folding table. Two borrowed SO-101 arms transfer and pour beakers. A carousel, dry-yeast auger, moving flask/funnel stage, reagent rack, load-cell pan, replacement gripper jaws and restrained electronics must work together.

The participant's starting concern was that plausible individual parts are insufficient: the assembled system must have usable screw and nut access, enough strength and drive capacity, and collision-free manipulation. A joint that cannot be assembled with the available tools is an engineering defect even when the final CAD placement looks correct. Changes to a motor mount, tool corridor or gripper can propagate into reach, trajectories, packing and load paths.

An expert would establish reach and station layout, design interfaces and printed parts, select individual fasteners, plan off-bench subassemblies and their insertion paths, check motion and loads, then revise the coupled design. This is useful work to delegate because the outcome is an integrated design package that a downstream engineer can inspect and rebuild, rather than a collection of calculations or a drawing alone.

**The 10+ hour baseline comes from the participant's prior design work.** Before uploading the reference model into this assessment, the participant worked on the design on the side and fixed it several times. They identify that development and repeated correction work as the basis for the 10+ expert-hour claim. The evaluation therefore draws on an existing engineering project and its revision burden, rather than a task-duration estimate generated for this report. No more precise logged duration is asserted.

The proposed difficulty is cumulative integration, particularly spatial reasoning about human assembly. The final runs support that narrower hypothesis: substantial motion planning succeeded, while a small number of assembly details remained wrong or incompletely represented. The participant's reported prior work supports the long-horizon rationale; it was not a controlled human attempt from exactly the frozen solver inputs, and it does not establish human–model parity. Solver runtime is not a measurement of human effort.

## 3. Task, supplied world and deliverables

The solver receives the prompt, purchased-part STEP/STL geometry, quantities and interface metadata, actual assembly-tool solids, and the public SO-101 kinematic/dynamic model. No custom printed parts, reference layout, reference trajectories, passing answer or verifier code are supplied.

| Constraint | Frozen task requirement |
|---|---|
| Site | Table 1829 × 762 × 45 mm; top at Z = 0; no side overhang; front 80 mm is a keep-out. Rear overhang is permitted. No table drilling; library C-clamps secure the frame. |
| Travel | All components and both folded arms packed into 560 × 360 × 230 mm. At most eight uncut 400 mm rails. |
| Prints | PLA or TPU 95A; each print fits a 256 mm cube. STEP, manifold print STL and build orientation must agree. |
| Arms and drives | Two SO-101 arms, unmodified except replacement printed jaws; at most two M45CHW servos and one FB5311M-360. |
| Threads | Only available library hardware; every screw has a metal receiver. Screws into printed pilot holes are prohibited. |
| Process | Eight steps, two measuring beakers, four required pours, carousel dosing/indexing, scale transfers, stage-only flask/funnel movement of at least 90 mm, and return to park. |

The deliverables are the complete assembly and every physical instance; custom STEP/STL parts; individual screw/receiver and located-part schedules; an ordered assembly plan with explicit subassemblies and insertion directions; packed modules; process events and mechanism movements; and sixteen timed joint-trajectory CSVs, one for each of eight steps and two arms, sampled at at least 50 Hz. `COMPLETION.md` records the solver's evidence and release decision but is not itself graded.

The reusable Linux task provides FreeCAD, Python OpenCascade (`OCP`), MuJoCo, mesh/collision libraries, numerical tools, Gmsh and CalculiX. Solver and verifier each receive eight shared CPUs and 16 GiB. The four-hour problem timeout is an infrastructure ceiling, not a task constraint or scoring criterion; none of the final solvers approached it. No turn or tool-call caps were imposed.

Sources: the [frozen prompt](../../task/PROMPT.md) and the catalogue accompanying it.

## 4. What the verifier measures

The verifier reconstructs the assembly and scene from submitted geometry and declarations, replays the trajectories with its own model, checks assembly operations in order, derives joints and loads, and runs selected solid FEA. It does not trust reported clearance, strength or completion claims. It uses deterministic code and numerical solvers; **there is no LLM judge**.

**Primary score:** any Stage 0 violation gives zero. Otherwise, score = 0.25 × (S1 + S2 + S3 + S4), where each Si is one only if every check in that stage passes. Per-check fractions and native-unit measurements remain available diagnostically. A single blocked nut driver therefore loses the assembly stage's 0.25. The score summarizes contract compliance across four stages; individual measurements explain the severity and physical meaning of each deduction.

| Stage and checks | Measurements and acceptance criteria |
|---|---|
| 0: eight validity gates | Parseable files and complete geometry; purchased-part/material integrity; site envelope; bag fit and module nonintersection; quantity/print-size limits; static interference; sixteen continuous, in-limit, cycle-closing trajectories; motion limits. Static interference fails when common volume exceeds 1 mm³ and mean overlap thickness 2V/A exceeds 0.3 mm, with listed mating exemptions. Velocity ≤ 4.5 rad/s, acceleration ≤ 15 rad/s², jerk ≤ 300 rad/s³, positional Jacobian minimum singular value ≥ 0.02 m/rad, tool speed ≤ 1 m/s. |
| 1: seven motion checks | Clearance ≥ 3 mm for arms, jaws and held glassware; front keep-out; both jaws at required grasps; four required pours with lip inside target opening; arm torque ≤ 2.23 N·m with 120 g payload; placement-uncertainty replay; stage-only funnel displacement ≥ 90 mm. |
| 2: seven assembly checks | Complete sequence; valid individual metal-thread schedule; thread engagement and head seating; real L-key approach, ≥ 60° continuous swing and withdrawal; every nut held in its declared pocket/driver/pliers mode; every part and mounted subassembly insertable along its declared straight direction. |
| 3: three holding checks | Explicit fastener/location alternatives plus a connection to the table; at four 30° tilts, gravity does not push a located part out and lateral travel is ≤ 2 mm after settlement up to 12 mm; glassware and transport removal/restraint declarations. |
| 4: three load checks | Bolted-joint slip at 3 g with SF ≥ 1, and 1.118 g with SF ≥ 2; qualifying upright printed posts under a 50 N top bump with SF ≥ 2; drive bearing/stall checks at 4.41 N·m for M45CHW or 0.76 N·m for the auger servo. |

The holding rule requires at least two screws, one screw plus a locator row, one screw plus membership in a mechanism's moving set, or a locator row, as well as a joint path to the table under the stated library-interface conventions. The public material/load definitions include PLA allowables of 30 MPa along layers, 10 MPa across layers and 50 MPa in bearing; prescribed M3/M4/M5 preloads of 1/2/3 kN, reduced for print bearing area; friction coefficient 0.3; and print orientation, density and manifest masses. The auger's half-stall load assumes a firmware cut-off specified by the task; it is not evidence that the historical physical bench implemented that protection.

Implementation details matter when interpreting the result. Nominal collision replay samples at 20 ms. Robustness uses 50 seeded replays at 100 ms, accepting at least 40; offsets combine two uniform ±1 mm X/Y and ±0.25° yaw errors per arm, within the prompt's ±2 mm / ±0.5° envelope. Robustness acceptance checks contact and pour outcomes but does not require perturbed jaw-contact checks to pass: an event still attaches the object rigidly even if the perturbed jaws miss it. Thus 50/50 means collision/pour robustness conditional on attachment, not physically robust grasp acquisition. The pour check takes the minimum lip margin over every tilted sample (at least 1°) in each declared pour window and requires a sufficiently tilted pour; v10 has no upper 80° exclusion. Fluid flow is not simulated.

Assembly insertion tests use offsets of 1, 2, 5, 10, 20, 40 and 80 mm and permit no more than 2 mm³ of added overlap beyond the final fit. The captive-pocket test uses turned-core proximity as an antirotation proxy. Selected drive FEA uses Gmsh 4.8.4 and CalculiX 2.20, C3D10 tetrahedra with nominal 2 mm sizing, prescribed load/constraint zones and stress averaging over 1.5 mm. Some compact/off-axis parts are not analysed for full stress and receive bearing-only coverage. These are bounded checks, not continuous collision proofs or comprehensive structural qualification.

The prompt intentionally states engineering requirements while withholding methods and some numerical tolerances. Thus this report does not claim that every internal tolerance or sampling rule was published. The consequences of the holding/tilt proxies and the stock mating abstraction are assessed explicitly below. The earlier arm-base overturning check 4.4 was removed before this freeze; it contributes no final credit or deduction.

## 5. Reference solution and verifier validation

The supplied reference CAD was converted into the required answer format. This was not an untouched physical ground truth: the adapter restored or supplied missing intended fasteners, aligned interfaces, mapped the arm model and grippers, created timed returns and packing, and documented every completion. The participant approved a real nut-pocket correction to the reference feeder mount. The reference scale-pour trajectories were also corrected before the final freeze because their lips left the target at high tilt.

The final converted reference scores **1.0 twice**, with identical grades and check values after excluding runtime/path fields. Key measurements are:

| Reference quantity | Measured | Requirement |
|---|---:|---:|
| Minimum arm/held-object clearance | 4.32 mm | ≥ 3 mm |
| Whole-pour minimum lip margin | 7.0 mm | ≥ 0 mm |
| Placement-perturbed replays | 50/50 | ≥ 40/50 |
| Minimum lip margin across perturbed replays | 2.7 mm | ≥ 0 mm |
| Maximum arm torque | 2.004 N·m | ≤ 2.23 N·m |
| Stage-only travel | 97.3 mm | ≥ 90 mm |
| Minimum key swing | 135° | ≥ 60° |
| Nut holding | 16/16 | All |
| Drive FEA: auger / stage crank / carousel | 8.19 / 18.37 / 1.74 MPa | Applicable 10 / 30 / 30 MPa |

Several reference clearances have useful margin, but not every check does: minimum reported thread-engagement margin is approximately zero; maximum head-seat gap is 0.99 mm against 1.2 mm; and static overlap thickness reaches 0.208 mm against 0.3 mm. A passing reference establishes feasibility under this contract, not manufacturing or handling qualification.

Validation before freeze included 19 miniature positive/negative assemblies, each checked twice, including real-key access, short screws, floating heads, missing screws, locator failures and five nut-retention cases. Seven synthetic pour cases cover late/high-angle declarations, loss of target above 80°, insufficient tilt and never-tilted events. An equivalent reference with glassware omitted from a mechanism's explicit moving list also passes, ensuring resting glassware still follows that mechanism.

Six full-answer mutations gave the expected partial credit:

| Known incorrect answer | Expected and observed outcome |
|---|---|
| Too-short scale screw | Stage 2 fails; score 0.75 |
| Stage travels only 50 mm | Stage 1 fails; score 0.75 |
| Screw receives a printed pilot hole | Stage 2 fails; score 0.75 |
| Bracket fasteners deleted | Stage 3 fails; score 0.75 |
| Auger screw necked down | Stage 4 fails; score 0.75 |
| Part enters front keep-out | Stage 0 fails; score 0.00 |

Reference FEA stresses reproduce their recorded values within 3%. A completed verifier image build executed the fixtures and self-test. The six full mutations were not all repeated twice, and not every criterion has a dedicated frozen failing fixture. Determinism evidence is therefore the repeated reference and repeated miniature fixtures, rather than an assertion that every possible answer was exhaustively tested.

Evidence: `tests.selftest`, `tests.fixtures` and `run_reference.sh` in this repo reproduce the self-test, fixture and reference reports, and the dated final sections of [CALIBRATION.md](../../CALIBRATION.md) record them. Early tables in that historical calibration file retain superseded values; the whole-pour correction and freeze manifest are authoritative for this report.

## 6. Calibration, fairness corrections and freeze

Three early medium-effort platform runs scored 0, 0 and 1.0 on their respective development versions. The first two exposed both genuine design mistakes and setup/grader defects. The 1.0 run built its own checks and solved the then-stated task. It also used permitted printed pilot holes and only 22 mm of stage travel, revealing that the initial prompt did not establish the intended metal-thread and eruption-travel requirements. Those requirements were made explicit before later evaluations; earlier grades are preserved rather than relabelled.

An exploratory xhigh run also scored 1.0 on an earlier version. Subsequent audits repaired malformed library screw geometry/sockets, movement of glassware resting on mechanisms, state reset between grading stages, a section-stress formula and pour measurement faults. The task's holding conventions were clarified. The arm-base check was removed. These changes are part of the development history; they prevent pooling earlier low scores with the current finals.

The last fairness correction removed an 80° pour-measurement cutoff. The reference itself had been relying on that cutoff, so its scale-pour paths were corrected first and required to pass the same whole-pour rule as solver answers. The final verifier measures every tilted sample in the declared pour window, including samples above 80°. Reference and regression checks passed before refreezing.

**Freeze: 9 December 2026, 05:19:28 UTC.** Prompt/library v7 and verifier v10, including the task environment, allowed tools, problem and model configuration, remained unchanged for the three clean finals. All 338 recorded source/archive hashes matched after the runs. Exact version identifiers are in Appendix A. No solver received hints, steering, resumed work or another run's outputs.

One earlier execution on this same frozen version, v10 excluded run, had two overlapping solver histories. Its grading-time and latest saved submissions differed. It was reported as a platform provenance incident and excluded before the clean final set was complete; its official 0.75 and both submissions remain preserved. The correct grading-time snapshot reproduces that report's insertion deductions, but this does not repair the ambiguous execution provenance. It was replaced on the same frozen version, not counted as a model execution mistake or silently omitted.

## 7. Three final runs

All final solvers and attached verifiers completed without crash or timeout. There was one solver start/completion history per run. Every submitted file matched between the grading-time and latest terminal snapshots: 91, 87 and 102 files for Runs 1–3. Solver durations were 55m 1.232s, 51m 34.689s and 66m 25.490s, respectively. These are solver execution times, excluding the post grader.

| Run | Model | Score / grading evidence | Rollout record | Why credit was lost |
|---|---|---|---|---|
| 1 | Astra 6.2 xhigh | [0.75](./run1/report.md) | v10 run 1 | Stage 2: two feeder-ear nuts cannot be held with the declared nut driver. |
| 2 | Astra 6.2 xhigh | [0.75](./run2/report.md) | v10 run 2 | Stage 3: underside scale shoe fails its declared settlement/lateral-stop proxy. |
| 3 | Astra 6.2 xhigh | [0.50](./run3/report.md) | v10 run 3 | Stage 2: two feeder insertion paths blocked. Stage 3: feed screw lacks a qualifying holding declaration. |

### What the model did well

Every run passed all eight gates, all seven motion checks and the three final load checks. The models produced detailed part geometry, fastener and assembly schedules, packing and timed trajectories. They solved substantial nominal reach, grasp, pour and clearance work under the supplied rigid-body conventions. The 50/50 replay result below is conditional on rigid attachment at declared grasp events, as described in Section 4.

| Metric | Run 1 | Run 2 | Run 3 | Requirement |
|---|---:|---:|---:|---:|
| Minimum clearance | 6.0 mm | 4.4 mm | 7.0 mm | ≥ 3 mm |
| Whole-pour lip margin | 27.0 mm | 26.9 mm | 26.2 mm | ≥ 0 mm |
| Peak arm torque | 1.454 N·m | 1.208 N·m | 1.303 N·m | ≤ 2.23 N·m |
| Robust replay | 50/50 | 50/50 | 50/50 | ≥ 40/50 |
| Stage travel | 109.6 mm | 126.0 mm | 121.2 mm | ≥ 90 mm |
| Minimum key swing | 151.5° | 151.5° | 360° | ≥ 60° |
| Minimum drive-check SF | 2.13 | 1.12 | 8.18 | ≥ 1 |

Run 3 has no qualifying upright printed post, so its bump check passes without a measured post safety factor; this is permitted design scope, not an extra strength measurement. A stage pass is evidence of meeting that stage's modeled cases, not a certificate of physical completeness.

### Run 1: confirmed nut-tool access mistake

Check 2.6 reports **12/14 nuts held**, displayed as 0.857 against the required 1.0. Both `feed_ear_0_nut` and `feed_ear_1_nut` declare driver retention. The assembly sequence places the completed motor/horn/auger assembly first, obstructing the later holding tool.

Independent exact STEP intersections reproduce the tool blockage. At the reported driver pose, the first nut's driver intersects the feeder shell by **9.933 mm³**. The second intersects the feed screw by **1,135.587 mm³** and the shell by **4,795.081 mm³**. Shallower usable driver engagement remains blocked, and the tested pliers alternative is also obstructed. This supports a real geometric defect in the submitted tool mode and sequence. The solver's own handoff withholds nut-access sign-off.

A diagnostic relabelling to pocket retention can pass the frozen pocket proxy, but sampled full-nut rotation finds no surrounding interference establishing antirotation. It is not a demonstrated hardware repair. This exposes a weakness of the alternative pocket proxy without invalidating the submitted driver-mode deduction.

Evidence: [nut probe](./diagnostics_clean_run1/nut_probe.json), [driver-depth sweep](./diagnostics_clean_run1/driver_depth_probe.json), [method notes](./diagnostics_clean_run1/README.md).

### Run 2: locator declaration/proxy mismatch

Check 3.2 reports **one located part failing**, against zero permitted: `live_shoe`, declared located on `scale_bar`, with +Z lift-out. The shoe is below the bar. The checker settles the shoe alone 12 mm downward, away from its mating position, and then finds no lateral stop. Its diagnostic 99 is a sentinel, not measured travel of 99 mm.

Exact geometry at the assembled height has stops within approximately **0.5 mm in ±X/+Y** and **1 mm in −Y**, below the 2 mm requirement. The shoe is bolted to the pan. Moving the bolted pan/shoe pair downward by just **0.25 mm** causes **79.375 mm³** overlap with the bar; at 1 mm the overlap is **317.5 mm³**. The isolated settlement is therefore not the assembled clamp's physical motion.

The direction declaration is inconsistent with the underside geometry and fails the stated proxy. The official 0.75 remains the frozen result, but it does **not** prove physical loss of lateral restraint. The solver itself did not claim tilt qualification. This is weaker capability evidence than Run 1's blocked real tool corridor.

Evidence: [geometry probe](./diagnostics_clean_run2/live_shoe_probe.json) and [reproducer](./diagnostics_clean_run2/probe_live_shoe.py).

### Run 3: confirmed insertion mistakes and a holding declaration

Check 2.7 reports **two blocked parts**, against zero permitted. The feeder body is already installed when the motor subassembly is lowered vertically into it; the feed screw is then inserted axially. Independent STEP intersections confirm:

| Declared insertion | Backoff from installed position | New exact overlap with feeder body |
|---|---:|---:|
| Feed screw, axial | +X 10 mm | 107.430 mm³ |
| Motor subassembly's coupling, vertical | +Z 20 mm | 250.058 mm³ |

Both pairs have zero overlap when installed. Their final poses fit, but the specified straight approaches do not. An alternative rotation/translation path has not been ruled out; it was not the submitted assembly operation.

Check 3.1 also reports **one part failing**: `feed_screw` has zero qualifying fasteners and no locator row. It is connected to the table through an inferred mechanism joint, so this is not a disconnected graph. The design includes a hex drive and thrust cap; the deduction establishes noncompliance with the explicit holding alternatives, not proven physical looseness.

The solver separately complained about literal stock servo-shaft/horn-bore compatibility. The frozen verifier idealizes that mating pair: it exempts static overlap, skips that pair during insertion and supplies an ideal spline connection. Neither insertion deduction above involves that stock pair. The prompt states the static exemption and fixed horn connection but does not repeat the insertion idealization in the insertion paragraph. This is a wording and physical-model limitation, not the cause of these official deductions.

Evidence: [assembly audit](./diagnostics_clean_run3/assembly_audit.md), [exact probes](./diagnostics_clean_run3/assembly_probe.json) and [stock-interface audit](./diagnostics_clean_run3/stock_interface_audit.md).

## 8. What the evidence supports

The evaluation exposed assembly integration mistakes despite substantial success in detailed design and numerical motion/load checks. Final-state fit was not enough to guarantee a usable nut-tool corridor or a clear part-insertion path. This matches the participant's original concern about spatial reasoning and human assembly.

The result is qualified in four ways. First, the below-0.5 target was missed. Second, one run's entire deduction is a locator/proxy mismatch and another includes a holding declaration failure; neither should be presented as a proven physical collapse. Third, the reference and grader use finite sampling, rigid grasps, idealized stock mating, selected FEA load paths and graph-based holding rules. Finally, three attempts with one model/configuration are too few to estimate a general failure rate or establish a comparison with human experts.

This evaluation does not test wet-grip friction, liquid dynamics, yeast-flow or auger throughput, all motor friction/jam modes, print-process variability, continuous collision freedom, complete assembled deflection/modal/random-vibration behavior, cushioning inside the bag, or actual robot/chemical operation. It also does not grade a native editable CAD feature tree. These are downstream engineering qualification tasks beyond the implemented contract.

The defensible finding is therefore: **Astra 6.2 completed substantial integrated engineering work, but none of the three fresh attempts passed the full frozen contract; confirmed geometric assembly errors remained in two attempts.** The formal score and the physical interpretation are both retained, including limitations that weaken particular deductions. No post hoc corrected physical scores or altered final verifier have been substituted.

## Appendix A. Tool versions

Tool evidence includes Node 18.20.4, FreeCAD 0.20.2, MuJoCo 3.2.7, Gmsh 4.8.4 and CalculiX 2.20. FreeCAD and Python OCP use different OpenCascade builds. The solver base uses a digest-pinned Debian image and package snapshot; the verifier has pinned core Python dependencies and version checks but not every transitive system package is explicitly pinned. Exact source/build identities therefore matter alongside package names.

## Appendix B. Development runs

Development and retired-version results are excluded from the final mean. Their original official scores are retained even where a later audit identified a setup or grading issue. Earlier 1.0 outcomes and the excluded 0.75 incident are included, not selected away.

All entries below use Codex with Astra 6.2. Execution and attached grader both completed in all 17 records. Original grades belong to each run's own frozen-at-launch version; they are not interchangeable.

| Rollout | Effort | Original score | Role |
|---|---|---:|---|
| calibration run C1 (medium) | medium | 0.00 | Exploratory |
| calibration run C2 (medium) | medium | 0.00 | Exploratory |
| calibration run C3 (medium) | medium | 1.00 | Exploratory |
| calibration run C4 (xhigh) | xhigh | 0.50 | Exploratory |
| calibration run C5 (xhigh) | xhigh | 1.00 | Exploratory |
| calibration run C6 (xhigh) | xhigh | 0.50 | Exploratory |
| v6 run 1 | xhigh | 0.50 | Superseded v6 final |
| v6 run 2 | xhigh | 0.50 | Superseded v6 final |
| v6 run 3 | xhigh | 0.00 | Superseded v6 final |
| calibration run C7 (xhigh) | xhigh | 0.25 | Exploratory |
| v8 run 1 | xhigh | 0.50 | Superseded v8 final |
| v8 run 2 | xhigh | 0.25 | Superseded v8 final |
| v8 run 3 | xhigh | 0.50 | Superseded v8 final |
| v10 excluded run | xhigh | 0.75 | Excluded v10 incident |
| v10 run 1 | xhigh | 0.75 | Clean v10 final |
| v10 run 2 | xhigh | 0.75 | Clean v10 final |
| v10 run 3 | xhigh | 0.50 | Clean v10 final |

## Appendix C. Review status

This draft has not been submitted. The participant has supplied the 10+ hour prior-work basis and repeated-fix history. The full report still awaits their confirmation that its engineering motivation and interpretation reflect their judgment, or their revisions. That review concerns authorship and domain judgment; the recorded scores, frozen version identifiers and provenance remain factual evidence.

## Appendix D. Measurement implementation references

The frozen implementation is the `wetlab_verify/` package in this repo, byte-identical to the v10 verifier. Its [score aggregation](../../wetlab_verify/score.py), [gates](../../wetlab_verify/stage0.py), [motion](../../wetlab_verify/stage1.py), [assembly](../../wetlab_verify/stage2.py), [holding](../../wetlab_verify/stage3.py), [loads](../../wetlab_verify/stage4.py) and [FEA implementation](../../wetlab_verify/fea.py) define the repeatable computation of each component. The solver never saw them.

Additional internal conventions needed to interpret borderline outcomes include:

| Measurement | Frozen implementation convention |
|---|---|
| Nominal grasp contact | Each of the two jaws must be within 2 mm of the beaker mesh at the declared grasp. |
| Thread engagement | T-nut: ≥ 1.2 mm, including a 1.3 mm tab allowance. Nut/nyloc: full height with 0.05 mm numerical slack. Insert: 2 mm when clamping a print/arm, otherwise the lesser of 0.6 × screw diameter and receiver height. Tapped horn/load-cell: ≥ 0.6 × screw diameter. Receiver alignment and bottoming are also evaluated from geometry. |
| Seating and piercing | The head-bearing annulus is within 1.2 mm of a listed clamped part; for every clamped part the sampled shank-to-wall distance must be ≤ screw radius + 1 mm. |
| Captive pocket | The middle half of the nut, rotated ±30°, must lie within 0.4 mm of a surrounding wall in both directions. This is the proxy whose limitation is discussed for Run 1. |
| Tool and insertion operations | Obstacles are reconstructed from earlier installed parts in the same scope or already mounted subassemblies, plus the table for bench operations. Tool solids and permitted end/orientation searches are implemented in the frozen access module. Insertion samples and overlap tolerance are stated in Section 4. |
| Diagnostic rounding | Native-unit check/item values are rounded for reports; pass flags are computed using the underlying comparisons. Per-stage fractions are explanatory and do not change the primary score. |

These implementation conventions describe how the frozen results were computed. Their presence here does not retroactively add them to the solver prompt or expand the physical claims supported by the experiment.
