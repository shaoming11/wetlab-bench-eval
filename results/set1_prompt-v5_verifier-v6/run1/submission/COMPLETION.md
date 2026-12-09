# Verification record — not released for wet operation

**I am not declaring the three claims complete.** The parts, assembly, packing plan, fastener schedule and eight paired trajectories are present. The nominal motion and bench fastener tests give useful margins. They do not establish that a wet, loaded beaker stays in the jaws throughout the tolerance range, or that the loose packed parts survive handling.

## Artifact and envelope checks

`source/geometry_check.py` read the STEP solids, checked the print meshes, and evaluated candidate assembly intersections with OpenCascade. `source/audit.py` independently counted the assembly and sequence entries, checked rigid transforms, receivers and module membership, and reconstructed packed envelopes.

| Check | Measured result |
|---|---:|
| Physical instances, excluding the two arm models | 161 |
| Distinct print designs / scheduled bench screws | 21 / 62 |
| Rails | 7 uncut × 400 mm |
| Largest print extent / build limit | 219.99 / 256 mm |
| Largest absolute print- vs STEP-volume difference | 0.042% (limit 2%) |
| Largest build-height discrepancy | <0.001 mm (limit 0.5 mm) |
| Failed print manifold or winding checks / exceeded purchasing quantities | 0 / 0 |
| Non-clamp assembly bounds, X / Y / Z | −525…386 / −50…398 / 0…286.65 mm |
| Non-exempt static pairs over both interference thresholds | 0 |
| Packed bare-module bounds | (1.40, 1.40, 1.40) to (558.54, 358.18, 189.78) mm |
| Minimum separation of different packed bounding boxes, including folded arms | 1.40 mm |

Packing used a self-clear folded pose, the actual link vertices, and conservative disjoint axis-aligned envelopes. All 73 modules and both arms fit. The 1.40 mm margin is **space**, not shock isolation.

## 1. Arm paths

`source/motion.py` solved the five positioning joints against the supplied linkage. `source/replay.py` read the resulting CSVs, called MuJoCo for the `gripperframe` positional Jacobian and inverse dynamics, and used FCL for mesh separation. It moved each held cup by the gripper transform from its grasp event, not by a line drawn between station centres. All 16 files are at 50 Hz, with zero inter-step and park closure error. The inverse-dynamics estimate adds 120 g at the gripper site while carrying; it does not add an independently measured wet gripping force.

| Worst across both arms | Result | Requirement | Remaining margin |
|---|---:|---:|---:|
| Joint speed | 1.255 rad/s | ≤4.5 | 3.245 rad/s |
| Joint acceleration | 1.725 rad/s² | ≤15 | 13.275 rad/s² |
| Joint jerk | 6.489 rad/s³ | ≤300 | 293.511 rad/s³ |
| Minimum positional singular value | 0.06565 m/rad | ≥0.020 | 0.04565 m/rad |
| Site speed | 0.255 m/s | ≤1.0 | 0.745 m/s |
| Peak estimated joint demand, including payload acceleration | 1.353 N·m | ≤2.233 | 0.880 N·m |

The minimum joint-limit margin is 0.1304 rad. The four nominal pours reach 115° tilt. The lowest rim point remains within 0.03 mm horizontally of the target centre in the nominal replay; its minimum vertical clearance over the opening is 26.36 mm. The final stage motion moves the funnel 102.19 mm from both pour locations: **12.19 mm beyond the minimum**.

The final nominal clearance replay covered every 20 ms sample of all eight steps: **45,664** narrow-phase mesh distance queries, **zero** non-exempt pairs below 3 mm. The smallest distance among queried pairs was 8.54 mm. Pairs eliminated by the box test were separated on at least one axis by 4 mm, so **4 mm**, not 8.54 mm, is the defensible sampled lower bound for the checked pairs. The minimum arm Y was +18.42 mm, 319.42 mm behind the keep-out limit. The final moving-cheek bore correction only removed material and did not change the free-state contact surfaces or outer swept envelope.

`tolerance_check.json` contains all 64 pairs of extreme mounting errors for the two bases. Maximum pan placement offset: **2.61 mm** with 6 mm nominal radial cup clearance. Maximum horizontal lip error: **10.15 mm**, leaving at least 16.65 mm in the smaller, 26.8 mm-radius opening. Both free-state jaw surfaces intersect the intended cup at each checked grasp. That last result indicates contact is available; it does not measure the force or shape of the deflected leaf. Corner tests do not prove every intermediate error is safe. The nominal path replay excludes intentional grip/seat interactions and adjacent-link joints; it is not a continuous swept-volume proof for the whole tolerance box.

## 2. Assembly and access

`source/access.py` reconstructed the sequence in scope order. All **62 of 62** bench screws had at least one sampled 60° key sector with the supplied L-key mesh, at seated, partly withdrawn and fully backed-out heights. The search used 3° angular increments and tested axial withdrawal. Both servo-ear nuts declared `driver` admitted the actual 5.5 mm driver. Each other hex/nyloc receiver has a designed antirotation pocket. The test used model zero for fastening an arm to its saddle, and park for placing the finished saddle on the bench.

`source/key_sweep.py` then certified those **continuous** sectors on the tessellated models. It subdivided angle × axial position, bounding the displacement of every tool point by `maximum radius × half-angle width + half-slide width`. The test covered the sector at every backed-out position up to one full screw length and a 150 mm straight withdrawal. All 62 certificates passed across 27,134 cells; the smallest conservative residual bound was 0.0053 mm, not a manufacturing tolerance. Individual angles and bounds are in `key_sweep_check.json`.

The seated stack audit found **at least four engaged pitches**, full nut height for every external nut, and at least **0.40 mm** before any T-slot floor. The four screws per horn engage the actual **2.0 mm** threaded disc, not the 4.5 mm overall disc-plus-boss thickness. The head-side load path for the scale uses the manifest's nominal load-cell tap positions: the supplied solid itself has no tapped holes to inspect.

Straight-line insertion replay flagged nine sliding contacts. `source/insertion_sweeps.py` retested those paths through 620 mm of travel. It used the outer hex envelope for nuts and swept boundary faces for the clamp and motor flange. The largest common volume for the nine retests was **0 mm³**. Unflagged part insertions were sampled, not continuously certified. The borrowed arms' internal service screws are not separately modelled in the SO-101 XML; the bench screw audit therefore does not establish that replacing the stock jaws themselves needs no additional tool.

## 3. Handling and stall

`source/loads.py` meshed the STEP parts with Gmsh and solved linear-elastic tetrahedral load cases with CalculiX. The scripts specify constraints and load nodes. Values below are calculated stresses, **not** material tests. The selected elastic model is 3,000 MPa and Poisson ratio 0.35. The shaft tests distinguish shear from tensile/principal stress.

| Load case | Computed peak used for comparison | Allowable |
|---|---:|---:|
| Carousel jam, 4.41 N·m | 7.60 MPa absolute principal | 30 MPa |
| Stage jam, 4.41 N·m | 8.63 MPa absolute principal | 30 MPa |
| Motor cradle reacting 4.41 N·m | 7.05 MPa absolute principal | 30 MPa |
| Square drive dog, 0.76 N·m | 9.35 MPa shear | 17.3 MPa |
| Auger with distal flight obstruction, 0.76 N·m | 5.43 MPa shear | 17.3 MPa |
| Horizontal motor flange, 0.76 N·m | 1.62 MPa absolute principal | 30 MPa |
| Feed bridge top, 100 N in X / Y (50 N × 2) | 11.80 / 10.29 MPa absolute principal | 30 MPa |

Even if only the 6 mm thickness of the smaller dog flange is credited at a horn, four 3 mm bolts at radius 7 mm give an average projected bearing stress of `4410 / (4 × 7 × 3 × 6) = 8.75 MPa`, below 50 MPa. The dog actually receives the smaller torque.

The audit mass estimate is 9.174 kg, with all seven beakers and the flask counted full and the arms at 1.2 kg each. Applied to that estimate, 3 g is 270.00 N; the factored carry load is 201.24 N. Comparing each clamped-instance bolt group against the **whole bench** gives a minimum calculated slip-load ratio of 1.63. This is a preload/friction calculation, not a vibration-loosening test. The model-derived arm moments, conservatively scaled for arm mass, are 2.117 and 2.199 N·m. Minimum base-preload to **factored** overturning tension ratios are 3.30 (transfer) and 3.18 (pourer).

For the four 30° directions, `source/tilt_check.py` intersected vessel cavities with tilted liquid half-spaces and solved for the 100 mL and 250 mL fill levels. The smallest calculated distances from the gravity projection to the support edge are **11.49 mm** for a full beaker, **11.13 mm** for the flask carrying crown and funnel, **13.83 mm** for the funnel on its crown, and **6.22 mm** for the crown on the neck. The electronics footprint gives 21.68 mm. The hopper's widened flange gives 22.42 mm empty and at least 3.55 mm for a laterally centred load even with its centre of mass at the top. These are static tipping margins, not transient slipping, impact or granulate-rearrangement measurements.

### What prevents sign-off

- **Wet grip.** `grip_check.json` predicts 2.13 N and 2.91 N normal force at nominal closure. A stationary 120 g beaker already needs a contact coefficient of approximately `0.120 × 9.81 / (2.13 + 2.91) = 0.234`, before any margin for motion, wetting or torque about the grip. The preload calculation's 0.3 is not a measured wet PLA–PP coefficient. At a 16 mm one-sided deflection the linear spring estimates are 25.74 and 23.05 MPa; nonlinear cup/contact deformation, creep and the actual borrowed gripper's force limit have not been qualified. An interference-free rigid replay cannot close this gap.
- **Transport.** The four-direction tilt calculation supports the revised flask crown and hopper flange. It does not establish what happens to off-centre loose grain in a bump or to individual glass and hardware in the packed bag. No shock restraint or padding has been qualified for those items.
- **Release evidence still needed.** Verify the stock horn attachments and service tools; test a wet inert 120 g beaker at the least favourable seating offset and maximum carried acceleration; validate continuous arm/tool clearances over the tolerance range; and test the restrained packed assembly and four loaded 30° orientations. Until those checks pass, the overall completion claim would exceed the evidence.
