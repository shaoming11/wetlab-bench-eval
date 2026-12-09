# Calibration of the pipeline on the reference

Verifier 1.0.0. Reference submission: `work/reference_submission/` (built by `./run_reference.sh`). **Score 1.0** - Stage 0 gate passed; stage1 pass, stage2 pass, stage3 pass, stage4 pass. Two consecutive full runs gave identical reports. Stage times (s): {'stage0': 2.6, 'stage1': 52.3, 'stage2': 7.5, 'stage3': 0.3, 'stage4': 108.3}.

This is the reference **after** the adapter's completions listed in section 3. Section 4 lists what the reference fails as modelled in the CAD. One reference part (DH-01) was changed in the submission and one load case (4.3 auger stall) was set from the reference; both are explained in section 4.

## 1. Every check on the reference

| Check | Result | Measured | Threshold | Note |
|---|---|---|---|---|
| 0.1 Files load | pass | 0 problems | 0 |  |
| 0.2 Library integrity and materials | pass | 0 problems | 0 |  |
| 0.3 Site envelope (front keep-out, side edges, table plane; rear overhang allowed) | pass | -0.0 mm margin | 0.0 |  |
| 0.4 Travel fit (carry-on 560 x 360 x 230) | pass | 0.0 mm outside | 0.0 |  |
| 0.5 Bill of materials (library quantities, <= 8 uncut rails, print volume) | pass | 0 problems | 0 |  |
| 0.6 No static interference (mean overlap thickness 2V/A) | pass | 0.208 mm | 0.3 | worst overlap is the TT-01 / TT-05 pocket fit |
| 0.7 Trajectories present, continuous, within URDF joint limits | pass | 0 problems | 0 |  |
| 0.8 Smooth motion (velocity, acceleration, jerk, singularity margin, tool speed) | pass | {'max_vel': 1.999, 'max_acc': 5.978, 'max_jerk': 53.2, 'min_sigma': 0.0684, 'max_tool_speed': 0.753} rad/s, rad/s2, rad/s3, m/rad, m/s | {'max_vel': 4.5, 'max_acc': 15.0, 'max_jerk': 300.0, 'min_sigma': 0.02, 'max_tool_speed': 1.0} |  |
| 1.1 Minimum clearance of arms and held glassware (to the bench and between the arms) | pass | 4.32 mm | 3.0 | pourer moving jaw to the scale pan while grasping P1 |
| 1.2 No arm sweeps through the front keep-out | pass | None mm | 0.0 |  |
| 1.3 Grasps: both jaws on the beaker at every grasp | pass | 0 problems | 0 |  |
| 1.4 Pours: the lip stays over the target opening for the whole pour | pass | 1.6 mm min lip margin | 0.0 | scale pours (lip checked up to 80 deg tilt); funnel pours have 24 mm |
| 1.5 Joint torque with a full beaker (inverse dynamics) | pass | 2.004 N m | 2.23 | 10 % under the limit |
| 1.6 Robustness: 50 replays with perturbed arm bases, no contact and pours on target | pass | 46 replays | 40 | all four misses are a scale-pour lip 0.2-0.8 mm outside; no contacts in any replay |
| 1.7 Stage travel: the funnel ends at least 90 mm from where it was at each pour into it, moved by the stage only | pass | 97.3 mm | 90.0 |  |
| 2.1 Assembly sequence is complete and consistent | pass | 0 problems | 0 |  |
| 2.2 Fastener schedule: one valid row per screw | pass | 0 problems | 0 |  |
| 2.3 Thread engagement | pass | -0.0 mm min margin | 0.0 | zero margin is a nut engaged over exactly its height (the rule); the tightest T-nut is PS-01 at 1.5 mm against 1.2 mm |
| 2.4 Screw heads seat on the clamped parts and shanks pass through them | pass | 0.99 mm max seat gap | 1.2 | the two pivot screws |
| 2.5 Hex-key access at the installation step (real L-key, swing and withdrawal) | pass | 135.0 deg min swing | 60.0 | bracket screws next to the table |
| 2.6 Nuts are captive in a pocket or reachable with the nut driver or the pliers | pass | 1.0 fraction of nuts held | 1.0 | 16 of 16: 9 captive (two of them in the hex pockets added to DH-01), 6 by driver, 1 by pliers |
| 2.7 Every part reaches its place along its insertion direction | pass | 0 blocked parts | 0 |  |
| 3.1 No free motion: every part has 2 fasteners, or 1 fastener plus a locating feature, or is located; nothing floats | pass | 0 free parts | 0 |  |
| 3.2 Located parts stay put when the bench is tilted 30 deg toward each side | pass | 0 parts | 0 |  |
| 3.3 Loose items: all glassware is located and every located part is declared removed or restrained for transport | pass | 0 items | 0 |  |
| 4.1 Bolted joints do not slip: 3 g set-down (SF >= 1) and 1 g + 0.5 g carry (SF >= 2) | pass | 13.39 min normalised SF | 1.0 |  |
| 4.2 Bump: 50 N sideways at the top of every upright printed post (SF >= 2) | pass | 5.3 min SF | 2.0 |  |
| 4.3 Actuator stall: stall torque through each horn into its printed parts (solid FEA, locally averaged stress) | pass | 1.22 min SF vs allowable | 1.0 | auger screw DH-02 at half stall: 7.6 MPa against 10 MPa (at full stall 15.3 MPa, SF 0.65) |
| 4.4 Arm-base bolts: peak overturning moment does not unload a bolt (SF >= 2) | pass | 52.19 min SF | 2.0 |  |

## 2. Rules changed from the original overview, and why

| Rule in the overview | Rule now (prompt and verifier) | Why |
|---|---|---|
| Table fit: all geometry within the table top | Rear overhang allowed; front 80 mm keep-out and side edges kept | Your instruction. E5 runs 94.4 mm past the back edge. |
| Hex key = Ø(drive + 0.5) × 100 mm cylinder on the screw axis, ±15° tilt | The actual L-shaped key solid (Wera 950 L lengths). Either leg may drive. ≥ 60° continuous swing, then pull back by engagement + socket depth + 2 mm. Short leg coaxial; long (ball-end) leg may lean up to 15°. | A cylinder cannot see the key's elbow or lever. The 15° lean is kept for the long leg only: four auger-flange screws sit 0.7 mm under the auger flight and need a 7.5° lean. Every other reference screw passes coaxially. |
| Nut driver = Ø(across corners + 3) shaft | The Ko-ken 167M driver solid (nose Ø8.4 / Ø12, blade 125 mm, handle Ø30 nominal), **or** long-nose pliers gripping two flats from the side (nominal envelope: 1.5 mm jaws, 40 mm long) | Sourced driver instead of a rule of thumb. Pliers added because one auger-servo nut (nyloc_M3_02) can only be reached from the side. |
| Captive nut: turned 15° it intersects the part around it | The middle half of the nut's height, turned 30° (corner where a flat was), comes within 0.4 mm of a wall in both directions. Every nut must be captive, driver- or pliers-reachable | 30° is the orientation in which a hex needs the most room; testing only the middle half stops the surface the nut rests on from counting; 0.4 mm allows for printed-pocket clearance. Every nut must pass (your decision: no 80 % allowance). |
| Thread into a T-nut / insert / tapped hole ≥ 0.8 d or full thread; ≥ 2 mm when clamping a print | T-nut ≥ 1.2 mm, counting the thread from the tab (1.3 mm above the modelled block, 0.5 mm below the rail face) through the body. Insert / tapped hole ≥ 0.6 d, or ≥ 2.0 mm when clamping a print | You accepted the two PS-01 screws as modelled. Counted this way they engage 1.5 mm, the arm-mount M4 screws 3.3 mm and the bracket screws 4.5 mm (the figure your overview quotes for the supplied library). |
| No static overlap > 0.2 mm except declared mated pairs | Common volume > 1 mm³ **and** mean overlap thickness 2V/A > 0.3 mm; exempt only screw / receiver, horn / servo spline, T-nut / rail, glassware | "0.2 mm" needed a definition. The reference's TT-01 / TT-05 pocket fit measures 0.21 mm. A declared pair no longer exempts everything between two parts. |
| Insertion: straight line, no contact | Interference > 2 mm³ beyond the final-pose overlap at offsets 1…80 mm; sub-assemblies built off the bench and mounted as one body | Parts in contact always "touch"; volume makes the test robust. Sub-assemblies are how the reference reaches its servo and auger screws. |
| Hand room: 60 mm clear around hand-hold points | Not graded | Ambiguous (radius or diameter; the hand-hold point lies on the part). The key's own swing and pull-back are graded instead. |
| Stage 1 clearance ≥ 5 mm | ≥ 3 mm | The public SO-101 model is not the CAD arm: its links stack up to 7.4 mm differently at the wrist. Replayed with the public model, the reference's tightest gap is 4.3 mm (planner: 5.3 mm on the CAD arm). |
| Pours: lip over the opening for the whole pour | Lip inside the target rim at every sample of the declared pour (`pour_start`…`pour_end`) at which the rim is tilted (≥ 1°); the pour must reach 80° | The requirement as written. Until 2026-12-09 the lip was not counted above 80°, a cutoff fitted to the reference, whose recorded scale pours put the lip about 5 mm outside the 56 mm receiver beyond 85°. The reference's scale pours are now corrected in the adapter and the cutoff is gone; see the notes at the end. |
| Torque ≤ 60 % of stall ("about 1.9 N·m") | ≤ 2.23 N·m (two thirds of the model's 3.35 N·m stall) | The reference peaks at 2.004 N·m, which is 60 % of the model's stall value with no margin; two thirds gives 10 %. |
| Robustness ±1 mm / ±0.25° on each base and station; 90 % of 50 | Each base displaced by the sum of two such errors (base + its stations); fixed seed; 40 of 50 must have no contact and pours on target | Same magnitude, defined precisely. The reference got 46 of 50 when the threshold was set (four replays put a scale-pour lip 0.2-0.8 mm outside the rim); with its scale pours corrected (2026-12-09) it gets 50 of 50, smallest lip margin over the replays 2.7 mm. |
| Jacobian floor "fixed", tool speed ≤ 2× commanded | σ_min of the 3×5 positional Jacobian ≥ 0.02 m/rad; tool speed ≤ 1.0 m/s | Both needed numbers. Reference: 0.068 m/rad, 0.75 m/s. |
| Tilt test, lift test | Tilt: gravity has no component along the lift-out direction and ≤ 2 mm sideways play after settling ≤ 12 mm. Lift: every located part declared removed or restrained | Made measurable. Settling covers CAD placement gaps (the funnel floats 9 mm above its seat in the flask). |
| Stage 4: FEA of the assembly (static + modal + random vibration), results reported in `loads.md` | Four closed-form checks recomputed by the verifier from the geometry: joint slip (3 g, 1.118 g), 50 N bump on upright posts, full stall torque through each horn, arm-base bolt tension | A verifier cannot re-run an arbitrary submitted FEA within 8 CPUs / 16 GiB, and reported numbers are not evidence. Modal, random-vibration and deflection limits are not graded. |
| L4: full stall of every servo; SF ≥ 1 vs allowable **and** ≥ 2 vs 20 MPa | M45CHW at full stall (4.41 N·m). FB5311M-360 at half its stall torque (0.76 N·m): it runs under a firmware stall cut-off. Peak ≤ allowable only; torsion allowable 10 MPa when the shaft is printed along its axis, else 17.3 MPa | Your instruction that the reference must pass: at full stall DH-02 v4 sees 15.3 MPa against 10 MPa (SF 0.65; your team's load case 5c had 15.1 MPa, SF 0.66, and relied on the firmware stall rule). At half stall it is 7.6 MPa, SF 1.31. **Note:** `bench_params.toml` says the feedback wire was not fitted on 2026-10-17 and the firmware then dosed by time with no stall rule. |
| Scoring weighted by design rounds, part count, print time, margins | 0.25 × (S1 + S2 + S3 + S4) after the Stage 0 gate | Design rounds are not observable from a submission. |
| Stage "out to the eruption position" (no distance given) | Check 1.7: at the end of the last step the funnel is ≥ 90 mm from where it was at each pour into it; no arm grasps the flask or funnel | Added 2026-12-07 after a solver scored 1.0 with a stage that moved the flask 22 mm. Reference: 97.3 mm. |
| Screw into a PLA pilot hole allowed (≤ 0.5 kN preload) | Not allowed: every screw threads into a T-nut, nut, insert, or a tapped hole of a horn or the load cell (check 2.2) | Added 2026-12-07 (your decision). All three solver runs avoided nuts entirely through pilot holes, so check 2.6 was never exercised. The reference has no pilot holes and 16 nuts. |
| Stage 4 by FEA (CalculiX or FreeCAD FEM), 2 mm C3D10, stress at corners averaged over 1 mm | Check 4.3 (actuator stall) is solid FEA: Gmsh 4.8.4 + CalculiX 2.20, straight-sided C3D10 at 2 mm, isotropic E = 3 GPa, stress tensor averaged with weight 1 − d / 1.5 mm; shafts in torsion (held at the far end, torque at the horn end, 8 mm at each end not read), cranks held within 9 mm of the axis and loaded with the full torque at the far end; every PLA part of the drive with mesh nodes within 9 mm of the servo axis. Checks 4.1, 4.2, 4.4 stay closed-form | Added 2026-12-08 (your decision). The section formula missed stress concentrations: it read 11.9 and 15.9 MPa on two solver cranks that FEA puts at 32.8 and 35.8 MPa (limit 30). Reference: DH-02 8.19 MPa (limit 10), ST-13 18.37 and TT-02 1.74 MPa (limit 30). The recipe is written out in the prompt; two blind replications from the prompt text alone reproduced the grader's numbers (35.830 and 8.997 MPa against 35.83 and 8.997). A hard 1 mm cut-off was rejected because nodes at exactly 1.000 mm (half the element size) moved one result from 33.2 to 38.2 MPa. |

## 3. What the adapter had to fill in (from `ADAPTER_GAPS.md`)

- CAL-02 calibration probe stands loose on the table in the CAD; it is a calibration aid, not part of the bench: left out.
- EL-02 electronics box stands loose on the west end of the table in the CAD, with no restraint modelled: left out. (The task asks for it to be restrained; the reference does not show how.)
- REF-GRAD-CYL-100 stands loose on the table in the CAD (calibration aid): left out.
- Carousel deck TT-02, TT-03 and TT-04 rotated -22.5 deg about Z through (807.9, 523.5) to index the pockets, as REFERENCE.md prescribes.
- The 4 SHCS M4x12 that hold TT-04 are hidden in the CAD and pass through 5 mm holes in TT-02 with no nut, insert or pilot modelled. They are NOT restored; TT-04 is declared located on TT-02 (its register measures 0.25 mm of play).
- Restored the 4 hidden carousel beakers from assembly_manifest.json transforms, rotated with the carousel index.
- Arms: the CAD holds each SO-101 as 256 STEP solids in the as-built pose. The submission places the public MuJoCo model instead: base pose from a 6-DoF fit of the base-link printed parts to their CAD solids (0.4 mm RMS).
- Jaws: GR-01 body and the fixed GR-03 finger ride on the `gripper` link, GR-02 and the moving GR-03 finger on `moving_jaw`, at the poses the CAD gives them relative to the wrist. The CAD has no screws for the gripper parts; none were invented.
- Left out beaker_01: the CAD shows a beaker on the scale; in the task's initial state the scale is empty (P1 and P2 start in the carousel).
- Left out stir_rod_01: REF-ROD is a loose glass rod, not used by the process.
- horn_02 (carousel servo horn) rotated -22.5 deg with the deck so its tapped holes stay aligned with TT-03/TT-02.
- ST-13 crank: the four SHCS M3x8 sit 29 mm in Y from the crank's holes in the CAD (documented gap). Moved onto the crank's four counterbored holes over horn_03's tapped holes and lowered until the heads seat.
- PS-01: its two horizontal SHCS M5x12 reach 0.2 mm into the modelled 3.8 mm T-nut block (1.5 mm of thread counting the T-nut's tab). Kept exactly as the CAD has them (participant: acceptable); the T-nut engagement rule was set from them.
- Deck screws: the CAD keeps four hidden 'SHCS M3x12 (deck)' parked off the table. Placed 4 of them on horn_02's tapped holes through the coaxial holes of TT-02 and TT-03, lowered until the heads seat on the deck.
- Tie plates RK-04 and TT-05: REFERENCE.md says they bolt into the Y rails' side slots and each has two 4.5 mm holes there, but the CAD has no screws or T-nuts. Added 2 x (M4 T-nut + SHCS M4x8) per plate on those hole axes. M4x8 is new in the library: with the 4 mm flange an M4x12 would bottom on the rail core.
- Scale: added 2 x SHCS M4x8 through the pan WS-02 into the load cell and 2 x SHCS M4x12 up through the saddle WS-01 into the cell's fixed end, on the 4.4 mm holes the printed parts already have (the library load cell is a plain bar; its M4 holes are tapped).
- REFERENCE FIX (participant's decision 2026-12-07): DH-01 gets a hex-pocket boss (outer radius 5.0 mm, 5.7 mm across flats, nut height) around nyloc_M3_01, nyloc_M3_03, the auger-servo nyloc nuts that could neither be held by a tool nor were captive (0.75 mm corner clearance). Changed in the submission's parts/DH-01.step and its print STL only; the supplied reference CAD is untouched and should be updated to match.
- located.csv: the parts the overview names (RK-03 stands in RK-04's rings, TT-01 and E5 in TT-05's pocket and slot) plus the glassware in its holders.
- GR-03B: the packaged print STL is not an axis-aligned copy of the CAD body, so the build direction cannot be read from it; parts/GR-03B_print.stl is the CAD body as modelled, build direction +Z of the part frame.
- GR-03D: the packaged print STL is not an axis-aligned copy of the CAD body, so the build direction cannot be read from it; parts/GR-03D_print.stl is the CAD body as modelled, build direction +Z of the part frame.
- Trajectories: anim_paths.json carries no timing and stops at the end of each pour. The 16 files were timed with a rest-to-rest law (targets 2 rad/s, 6 rad/s2, 60 rad/s3) and the returns built by reversing recorded segments (list in work/arm/process.json). The public SO-101 model stacks its links differently from the CAD arm (wrist-roll axis 7.4 mm off), so the recorded joint angles were corrected by a minimum-norm IK that keeps the gripper tool point on the planner's tool path (work/arm/REPORT.md).
- process.json: P1/P2 pocket assignment, the grasp/release/pour event times and the mechanism timings come from bench_params.toml and the choices listed in work/arm/process.json. The submission starts with P1 already indexed to the pick station, so step s1 has no carousel move.
- modules.json: the reference records no travel packing. Built one: 52 rigid modules (rails with their T-nuts, sub-assemblies, loose items) placed by a guillotine first-fit packer; arms folded to their smallest bounding box.

## 4. The reference as modelled in the CAD (before the completions)

Graded exactly as the CAD models it (no added fasteners, no swapped screws), the reference fails these checks. Each line is a root cause, not a symptom. Two of them (2.6 and 4.3) are real properties of the design: 2.6 is resolved by a fix to the reference part DH-01, 4.3 by checking the auger servo at half stall.

| Check | What fails | Cause | How the completed reference resolves it |
|---|---|---|---|
| 2.2 | 4 × SHCS M4x12 through TT-04 have no receiving thread | They pass through Ø5 holes in TT-02 with no nut or insert in the CAD or the library | Screws left out; TT-04 declared located on TT-02 (0.25 mm play) |
| 2.3 | 2 × SHCS M5x12 (PS-01 to E5, horizontal) reach 0.2 mm into the 3.8 mm T-nut block | The PS-01 flange is 10 mm thick | Kept as modelled (you accepted them). The T-nut rule now counts the thread from the tab: 1.5 mm against a 1.2 mm minimum |
| 2.6 | 3 of the 4 M3 nyloc nuts of the auger servo in DH-01 are neither captive nor reachable with the nut driver | Real. One can be reached with pliers from the side. The other two (nyloc_M3_01, _03) have 0.75 mm corner clearance (they can spin) and are closed off to driver and pliers | Pliers added to the toolkit for the first. For the other two the **reference part was fixed in the submission** (your decision): DH-01 gets a hex-pocket boss around each (5.7 mm across flats; 0.1 mm turned gap). The supplied CAD is untouched and should be updated to match |
| 3.1 | 12 parts of the carousel / auger unit not connected to the frame | TT-05 tie plate has two Ø4.5 holes but no screws or T-nuts | 2 × (M4 T-nut + M4x8) added on those holes |
| 3.1 | Rack (RK-04 + 3 stands) not connected | Same for RK-04 | 2 × (M4 T-nut + M4x8) added |
| 3.1 | Load cell and pan WS-02 not fastened | No screws modelled | 2 × M4x8 (pan to cell), 2 × M4x12 (saddle to cell) on the existing holes |
| 3.1 | Lazy-susan bearing, connecting rod ST-14 | No fastening modelled | Bearing "captured between two parts" rule; ST-14 located on its bearing |
| 3.1 | ST-05 collar and ST-07 well ride loose on the sled | No fastening modelled | Declared located on the sled |
| 3.1 | Electronics box stands loose on the table | No restraint modelled | Left out of the submission |
| 3.2 | Funnel floats 9 mm above its seat in the flask | CAD placement | Settling allowance raised to 12 mm |
| 4.3 | Auger screw DH-02 v4: 15.3 MPa torsion at full FB5311M-360 stall against 10 MPa (printed upright): SF 0.65 | Real. Your team's load case 5c for v3: 15.1 MPa, SF 0.66 | Auger servo now checked at half stall (firmware stall cut-off): 7.6 MPa, SF 1.31. **At full stall it still fails - listed for you** |

Not modelled in the CAD and **not** added: the screws that clamp the fin-ray fingers and mount the gripper to the wrist (the jaws ride on the arm links, outside the bench fastener schedule).

## 5. Known-good / known-bad fixtures

`tests/fixtures.py`: one rail clamped to the table, a printed plate with a locating ring bolted to it with two M5x12 into T-nuts, a beaker in the ring. Each variant changes one thing. Every fixture is graded twice and the two results compared.

| Fixture | Checks expected to fail | As expected | Repeatable |
|---|---|---|---|
| good | none | yes | yes |
| hood_before_screw | 2.5 | yes | yes |
| hood_after_screw | none | yes | yes |
| deep_well_long_leg | none | yes | yes |
| well_deeper_than_key | 2.5 | yes | yes |
| short_screw | 2.3 | yes | yes |
| floating_head | 2.3, 2.4 | yes | yes |
| single_screw | 3.1 | yes | yes |
| unscheduled_screw | 2.2, 3.1 | yes | yes |
| loose_beaker | 3.3 | yes | yes |
| sideways_liftout | 3.2 | yes | yes |
| no_locating_ring | 3.2 | yes | yes |
| plate_in_rail | 0.6, 2.4 | yes | yes |
| trapped_shim | 2.7, 3.2 | yes | yes |
| nut_in_hex_pocket | none | yes | yes |
| nut_on_flat_declared_pocket | 2.6 | yes | yes |
| nut_on_flat_driver_free | none | yes | yes |
| nut_in_round_well_driver_blocked | 2.6 | yes | yes |
| nut_in_round_well_declared_pocket | 2.6 | yes | yes |

## 6. Perturbed references

`tests/perturb_reference.py`: the converted reference with one change each, graded by the full pipeline.

| Case | Change | Expected | Reacted | Newly failing checks | Score |
|---|---|---|---|---|---|
| arm_base_moved_40mm | an arm base 40 mm off: its recorded paths no longer reach / clear the stations | stage1 | yes | 1.1, 1.3, 1.4, 1.6, 2.4, 2.5, 2.7 (1.3: None; 1.4: None; 1.6: replay_00, replay_02, replay_03; 2.4: scr_M4x20_03, scr_M4x20b_03, scr_M4x20b_04; 2.5: scr_M4x20_04; 2.7: TT-05) | 0.5 |
| bracket_fasteners_deleted | bracket_01 loses both screws and T-nuts | 3.1 | yes | 3.1 (3.1: bracket_01) | 0.75 |
| post_thinned_to_50pct | PS-01 section halved in X and Y | 4.2? | yes | 0.6, 2.5, 4.2 (2.5: scr_M5x12_03, scr_M5x12_04; 4.2: PS-01) | 0.0 |
| post_thinned_to_25pct | PS-01 section quartered in X and Y | 4.2 | yes | 2.4, 2.6, 4.2 (2.4: scr_M3x25_01, scr_M3x25_02, scr_M5x12_03; 2.6: nut_M3_01, nut_M3_02; 4.2: PS-01) | 0.5 |
| deck_fitted_before_servo_screws | carousel servo screws installed after the deck that covers them | 2.5 | yes | 2.5 (2.5: scr_M3x20_01, scr_M3x20_02, scr_M3x20_03) | 0.75 |
| scale_screw_too_short | one M5x12 scale-saddle screw replaced by M5x8 | 2.3 | yes | 2.3 (2.3: scr_M5x12_01) | 0.75 |
| beaker_not_located | carousel beaker_05 removed from located.csv | 3.3 | yes | 3.3  | 0.75 |
| scale_base_one_screw | WS-01 loses one of its two screws | 3.1 | **no** | none  | 1.0 |
| part_in_front_keepout | a rack stand and its beaker moved into the front 80 mm | 0.3 | yes | 0.3, 0.4, 3.2 (3.2: RK-03_2) | 0.0 |
| stage_travel_50mm | the stage moves the flask 50 mm instead of 97.3 mm | 1.7 | yes | 1.7  | 0.75 |
| screw_into_pilot_hole | one screw declared as threading into a pilot hole in a printed part | 2.2 | yes | 2.2, 2.3 (2.3: scr_M4x8_01) | 0.75 |
| auger_screw_necked | the auger screw DH-02 gets a 3 mm neck that leaves a 5.6 mm core | 4.3 | yes | 4.3 (4.3: horn_01) | 0.75 |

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

## Check 4.4 removed (2026-12-08)

Check 4.4 (arm-base bolts under the arm's overturning moment) was removed from the verifier and from the prompt at the
participant's request ("can u just get rid of that ... the arm base bolt"). The rows above that mention 4.4 record what was
measured while it existed (reference: SF 52.19). Stage 4 now has three checks: 4.1 joint slip, 4.2 bump, 4.3 actuator stall.
Reason: the check used the bolt-group formula about the group centroid, which fails any two-screw arm base by construction,
and the prompt no longer named that method.

## Pour check 1.4: pours declared wholly above 80° (2026-12-09)

Found by the post-run audit of final run v8 run 1 (task overlay v7 + verifier v8). That submission tips each beaker
to 95° with the lip aimed at the target, declares `pour_start` there, tips on to 112°, holds 0.8 s and declares `pour_end`.
Verifier v8 measured the lip only at samples tilted 1°–80° and required a measured value, so all four pours reported
"lip margin None" and failed, and so did all 50 robustness replays (no contact in any of them). Replayed with the unmodified
grader, the lip is 26.8–26.9 mm (developer → P1), 49.9–50.0 mm (P1 → funnel), 27.7–27.8 mm (warm water → P2) and 49.9–50.0 mm
(P2 → funnel) inside the target at all 90 samples of each declared pour. The prompt says only that the lip stays over the
opening "for the whole pour" and gives no tilt at which a pour must be declared, so this was a condition the solver could
not know.

Rule now (`wetlab_verify/stage1.py`, class `PourLip`): samples of the declared pour tilted 1°–80° are the check, as before;
if the pour has none, every tilted sample it has is the check. Nothing outside `pour_start`…`pour_end` is measured (the
tipping arc before `pour_start` is not graded; doing so would be a new, unstated condition). The rule is never stricter than
the prompt's sentence, so the prompt is unchanged. Any pour that had a sample at or below 80° is graded exactly as before:
the reference's numbers do not move. Cases in `tests/selftest.py` (`pour_cases`): declared late on target passes with a
measured margin; declared late 10 mm off target fails with −10.0 mm, not "None"; start at 79.5° / 80.5°; stop at 70°; never
tilted.

## Pour check 1.4: the 80° cutoff removed, reference scale pours corrected (2026-12-09, participant: "Fix reference first")

The rule in the section above still left the lip uncounted above 80° for any pour that had samples at or below 80°. Measured on
all 13 saved solver submissions (`work/v5_analysis/lip_above80/`): no solver pour is off target above 80° (lip 26.6–50.9 mm
inside), so the cutoff changed no score; only the reference needed it (developer → P1 −5.2 mm, warm water → P2 −4.8 mm above 80°).

Reference: `layout/anim_paths.json` lets the lip of the two scale pours drift from 8 / 14 mm to 32 / 34 mm off the receiver axis
between 55° and 105° (opening radius 28 mm). The planner accepted them on the stream landing point (lip offset + 0.25 m/s × free
fall over the 45 mm lip height, about 24 mm ahead of the lip; `layout_final.md`). `adapter/ref_trajectories.py`
(`scale_pour_shift`, `LIP_END_MM = 20`) now moves the held beaker horizontally along the pour and un-tilt paths: no move at the
first pour waypoint, 12.4 / 13.6 mm at full tilt, so the lip ends 20 mm from the axis. By the planner's own landing rule the
stream then lands 4–16 mm from the axis (before: −9 to +16 mm). Height, tilt and timing are unchanged; the supplied reference
files are not edited. Only `trajectories/s3_pourer.csv` and `s6_pourer.csv` of the converted reference changed (and a line in
`ADAPTER_GAPS.md`); `process.json` is identical. Pre-change copies: `work/pre_refpour_backup/`.

Grader: `PourLip` takes the smallest margin over every tilted sample of the declared pour. Nothing outside
`pour_start`…`pour_end` is measured. This is the prompt's sentence as written, so the prompt is unchanged.

| | before (v9 rule, recorded pours) | now |
|---|---|---|
| Reference 1.4 min lip margin | 1.6 mm (counted to 80° only; −5.2 mm above) | 7.0 mm over the whole pour |
| Reference 1.6 | 46 of 50 | 50 of 50 (min lip margin over replays 2.7 mm) |
| Reference 1.1 tightest clearance | 4.32 mm | 4.32 mm |
| Reference score | 1.0 | 1.0 (twice, identical; FEA 8.19 / 18.37 / 1.74 MPa) |
| Recorded-pour reference under the new rule | — | fails 1.4 (−5.2 mm) and 1.6 (0 of 50), as it should |
| 13 saved solver submissions, Stage 0 + 1 | — | every verdict and value identical to the v9 rule |

Self-test pour cases: `leaves_target_above_80` (on target to 80°, 10 mm outside above it) now fails with −10.0 mm.
Fixtures 19 of 19 (`work/fixtures_fullpour.log`); self-test passed (`work/selftest_fullpour.log`).
