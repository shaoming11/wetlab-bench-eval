# Hardening proposal (2026-12-07)

## Where the eval stands

| Run | Task files | Effort | Solver time | Score |
|---|---|---|---|---|
| calibration run C1 (medium) | overlay v1 | medium | 29 min | 0.0 |
| calibration run C2 (medium) | overlay v1 | medium | 21 min | 0.0 |
| calibration run C3 (medium) | overlay v2 | medium | 58 min | 1.0 |

Mean at medium: 0.33, on two task versions. The target (mean under 0.5) is defined at xhigh, which has not been run.

**The binding constraint.** Every check and threshold is stated in the prompt, and the reference must pass every check.
So any check added here can be reproduced by a solver that keeps working, and its threshold has to sit where the
reference passes. Each lever's effect below is therefore a prediction from the three submissions in hand; only a
rollout measures it.

## Levers, with what was measured

"As submitted" means: graded against the three existing submissions without giving the solver a chance to react.

| # | Lever | Reference | Run 1 | Run 2 | Run 3 (scored 1.0) | Changes |
|---|---|---|---|---|---|---|
| 1 | Stage must carry the flask at least 90 mm from fill to eruption position | 97.3 mm (slide) | 113 mm | 108 mm | **22 mm — fails** | prompt + grader |
| 2 | No pilot holes: every screw threads into metal (T-nut, nut, insert, horn or load cell) | 0 pilot holes, 16 nuts | 6 pilot, 0 nuts — fails | 6 pilot, 0 nuts — fails | **10 pilot, 0 nuts — fails** | prompt + grader |
| 3 | FEA for the stall check (4.3), raw peak stress | **auger screw fails**: 10.7–11.1 MPa vs 10 | not run | not run | **crank fails**: 41–49 MPa vs 30 | prompt + grader + reference + grader image |
| 3b | Same, stress taken at the 99.9th percentile of nodes (a stand-in for the overview's "averaged over 1 mm") | passes: 9.0–9.5 vs 10 | not run | not run | passes: 21–22 vs 30 | as above |
| 3c | FEA for the bump check (4.2) | 3.8 MPa vs closed-form 2.3; SF 2.6, passes | not run | not run | 1.45 and 3.1 MPa vs closed-form 1.30 and 2.83; passes | — no outcome changes |

### Lever 1 — stage travel (small, closes a real gap)
The prompt says the stage carries the flask "out to the eruption position" and gives no distance. Run 3 limited its
stage to 20° (22 mm at the funnel) because larger sweeps collided. A stated minimum of 90 mm makes run 3 fail as
submitted; meeting it means re-planning the pour and clearances around a flask that actually moves.

### Lever 2 — no pilot holes (small, brings a never-exercised check into play)
All three solvers avoided nuts completely by driving screws into pilot holes in printed parts; check 2.6 (nuts captive
or reachable) has therefore passed with "no nuts used" every time. The reference uses no pilot holes and 16 nuts. The
library has 16 M3 nuts, 4 M5 nuts, 4 M5 heat-set inserts and 43 T-nuts, so the rule is satisfiable. None of the 19
fixtures uses a pilot hole. Effect on a solver that reacts: it must design nut pockets or tool access for every
print-to-print joint. Size of that effect: unknown until run.

### Lever 3 — FEA (the only lever that tests something new, and the most expensive)
Trial: CalculiX 2.20 + Gmsh 4.8.4 (both already in the solver image), second-order tetrahedra, isotropic PLA
E = 3 GPa, boundary conditions picked by hand for each part.

- Bump on posts (4.2): FEA peaks are 1.1–1.7 × the section formula. Nothing changes. Not worth replacing.
- Stall (4.3): FEA sees the stress concentrations the section formula cannot. The reference's auger screw DH-02 at
  0.76 N·m peaks at 10.65 MPa (1.5 mm mesh) and 11.13 MPa (1.0 mm mesh) against 10 — it fails, and the peak is still
  rising with mesh refinement. Run 3's flask crank at 4.41 N·m peaks at 41 MPa (2.5 mm) and 49 MPa (1.5 mm) against
  30 — it fails too. The current grader gives 7.64 and 11.87 MPa for those two parts.
- At the 99.9th percentile both pass (3b). So the verdict for both designs depends on how peak stress is defined and
  on mesh size. As it stands that is a grade decided by meshing detail.

To use FEA fairly it needs: (a) a stress measure and mesh recipe written into the prompt so a solver gets the
grader's number; (b) the reference's DH-02 hub changed so it passes with margin, as was done for DH-01's nut pockets;
(c) boundary conditions derived automatically for any submitted part (the trial used hand-picked ones for two parts);
(d) CalculiX and Gmsh added to the grader image, and a defined result when a part cannot be meshed (the first trial
mesh had an invalid element until a mesher setting was changed; one 1.5 mm trial returned no result and was not
diagnosed). Estimate: 4–6 hours of build and calibration before a republish.

The overview's other FEA items (modal > 25 Hz, 0.5 mm deflection, random vibration) were not trialled.

### Levers that do not work
- **Print-volume, part-count or footprint budgets.** The reference is the largest design: 1640 cm³ printed and 188
  instances, against 937 / 1144 / 1244 cm³ and 126 / 113 / 121. A budget the reference passes binds nobody.
- **Tightening existing thresholds.** Run 3 beats the reference on each: clearance 6.62 vs 4.32 mm, pour lip margin
  25.8 vs 1.6 mm, torque 1.35 vs 2.00 N·m, robustness 50 vs 46 of 50, key swing 226° vs 135°, stall SF 2.53 vs 1.31.
- **Requiring the hopper or the electronics box.** The reference submission has neither as an instance.

### Ideas not measured on the reference
- Grip retention at pour tilt (all three solvers wrote that a jaw fit is not a demonstrated grip).
- Narrower clearance exemption for the grasped object (today the arm may touch the object it grasps anywhere in that step).

## Grader gap found while auditing run 3's passes
Check 4.3 skipped the torsion calculation for a shaft that is wider than the horn's bolt circle along its whole length
and passed it with a note ("no load-carrying section beyond the horn"). Run 3's auger screw was passed this way.
Fixed locally in `wetlab_verify/stage4.py` (stations past the screw-head seat plane are now always checked). Result on
the four designs: no outcome changes — run 3's auger computes to 0.27 MPa against 10; reference unchanged at 7.64 MPa.
Not republished.

## Recommendation
1. Apply levers 1 and 2 and the 4.3 gap fix together. They are small, the reference passes them unchanged, and they
   make all three existing submissions fail as submitted. About 1.5 hours including tests, republish and build.
2. Then run one xhigh rollout on that version. The target is defined at xhigh and nothing has been measured there.
3. Add FEA only if xhigh still scores high after step 1, because it needs a change to the reference part and a mesh
   recipe in the prompt.

## Corrections to earlier statements
- The reference stage is a slide that travels 97.3 mm, not a 97° turn.
- Run 3 having no hopper was not a shortcut: the reference has no hopper instance either.
- "Will probably miss the target" was too strong: medium is one pass in three and xhigh is unmeasured.

## FEA scoping study for the stall check (2026-12-08)

Every servo-driven shaft and crank in the reference and the four runs, CalculiX 2.20 + Gmsh 4.8.4, straight-sided
C3D10, isotropic E = 3 GPa, ν = 0.35, hub held within 9 mm of the servo axis and the torque reacted at the far end
(shafts: torque at the horn end, far end fixed). Stress tensor averaged over a 1 mm radius, then von Mises (÷ √3 for
torsion); zones next to the supports and loads excluded. Two mesh sizes.

| Part | Closed-form 4.3 | FEA 1 mm average, h = 2 / 1.2 mm | FEA raw peak, h = 2 / 1.2 mm | Allowable | FEA verdict |
|---|---|---|---|---|---|
| reference DH-02 (auger screw, 0.76 N·m) | 7.64 | 8.41 / 8.16 | 9.58 / 11.08 | 10 | pass |
| reference ST-13 (stage crank, 4.41 N·m) | 18.69 | 17.54 / 16.99 | 17.75 / 17.38 | 30 | pass |
| run 1 stage_cradle | 2.97 | 23.58 / 23.53 | 36.42 / 48.32 | 30 | pass |
| run 1 auger_rotor | 3.93 | 5.70 / 5.69 | 6.17 / 6.87 | 10 | pass |
| run 2 carrier | 15.92 | 37.78 / 39.17 | 56.16 / 77.59 | 30 | **fail** |
| run 2 screw_flight | 3.92 | 3.96 / 3.65 | 4.43 / 5.09 | 10 | pass |
| run 3 flask_crank | 11.87 | 33.19 / 33.21 | 40.45 / 51.28 | 30 | **fail** |
| run 3 metering_screw | 0.27 | 0.27 (h = 2) | 0.32 | 10 | pass |
| run 4 (xhigh) stage_cradle | 0.39 | 1.26 / 1.21 | 1.63 / 2.07 | 30 | pass |
| run 4 (xhigh) feed_screw | not checked | Gmsh could not mesh the STEP | — | — | unknown |
| run 4 (xhigh) auger_socket | not checked | solve returned no result (not diagnosed) | — | — | unknown |

With the 1 mm average the reference passes unchanged and the figure moves ≤ 3 % between the two meshes; the raw peak
moves up to 40 %. This supersedes the "reference fails" statement above, which was on raw peak. The supports and
loads here follow a simple rule; a real check must derive them from each submission's horn and screws.
