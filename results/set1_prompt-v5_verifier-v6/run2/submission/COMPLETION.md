# Release decision: HOLD — not complete

**Do not run the wet demonstration or rely on this assembly for transport.** The CAD, process, packing, sequence and trajectory files are present. The three requested sign-offs are not all supported. In particular, an unobstructed wrench swing is not evidence that the wrench can drive the screw. Exact solid checks below distinguish those two tests.

## 1. Arm paths

`reach.py`, `motion.py`, `replay.py`, and `inverse.py` used the supplied SO-101 model. The 16 traces contain 20,284 paired-arm CSV data rows in total at 50 Hz. Step boundaries and return to the original park are exact in the exported numbers. The smallest distance to a joint limit is 0.1745 rad.

| Scalar | Measured | Limit | Margin |
|---|---:|---:|---:|
| Joint speed (rad/s) | 1.2131 | ≤ 4.5 | 3.2869 |
| Joint acceleration (rad/s²) | 10.1139 | ≤ 15 | 4.8861 |
| Joint jerk (rad/s³) | 142.3546 | ≤ 300 | 157.6454 |
| Gripper site speed (m/s) | 0.2891 | ≤ 1 | 0.7109 |
| Minimum positional Jacobian singular value (m/rad) | 0.07227 | ≥ 0.02000 | 0.05227 |
| Peak inverse-dynamics torque with 120 g payload (N·m) | 1.5685 | ≤ 2.2333 | 0.6649 |
| Stage displacement after last funnel pour (mm) | 126.00 | ≥ 90 | 36.00 |

**Nominal clearance:** s6 pourer:6:fixed_finger | developer at 2.64 s: 0.000 mm. The minimum lower bound or measured distance reported by the mesh screen is 0.0000 mm. The conservative link-box minimum Y is -125.90 mm, 175.10 mm inside the front keep-out boundary. The replay checks all CSV samples, not continuous swept mesh volumes between samples. It excludes intended contacts: near grasp/release it excludes jaw–target contact, and while carrying it excludes the object's seats. Those exclusions are not a test of allowable penetration or jaw force.

There were 8 nominal grasp events; the largest jaw-to-target surface distance at a grasp was 0.00000 mm. Each of the four pours reached 126.00°. Using the lowest point on the circular rim, peak nominal horizontal lip error was 0.009 mm; minimum lip height above the opening was 27.46 mm. This is a rigid replay, not a measured liquid jet or dry-yeast dose.

**Installation-error checks** (every third CSV sample plus every event):
- Pourer base [-2.0, 2.0, -0.5] (X mm, Y mm, yaw °), transfer base opposite: s6 pourer:6:fixed_finger | developer at 2.64 s: 0.000 mm.
- Pourer base [2.0, -2.0, 0.5] (X mm, Y mm, yaw °), transfer base opposite: None below 3 mm in the screened pairs.

Worst sampled offset-case low-rim error across the four pours was 9.34 mm. The two opposing error cases do **not** exhaust independent base errors or prove collision-free continuous motion. The supposed rigid grasp also depends on the fabricated jaws actually retaining a tilted wet beaker.

## 2. Assembly and tools

`exports.py` verified exact instance accounting in both sequence and transport, library quantities, rigid transforms and one schedule row per screw. `access.py` found a 60° wrench sector for **53/53** screws, including the entire backed-out axial travel. The calculation encloses both legs of the supplied L-key, with the short leg inserted, and includes the table for bench operations. Yaw witnesses for each screw are in `measurements/access.json`.

**Failed physical drive interface.** For `carousel_disc0`, `interfaces.py` loaded `fasteners/SHCS_ISO4762_M3x8.step` and tested the full rotational envelope of the manifest's 2.5 mm AF key over the specified socket engagement (excluding 0.001 mm at each end). The envelope radius is **1.4434 mm**. Its minimum separation from the screw solid is **0.6565 mm**, and its common volume is **0.000 mm³**. No rotation of that coaxial key brings its flanks into contact. The current schedule also uses supplied M3×16, ×20 and ×25 solids with the same discrepancy. It is not a hidden-screw problem and rotating the surrounding assembly cannot fix it. This finding applies to these fasteners in this design; it is not a claim that every possible design from the inventory is impossible.

`insertion.py` checked 230 bounding-box candidate intervals at ≤2 mm increments, giving 5,147 mesh tests. Some mesh hits are sliding contact rather than obstruction: exact common-volume rechecks of representative rail/T-nut and clamp/rail paths gave zero. There remain unresolved near-seating candidates at the arm feet and at the funnel/flask. `measurements/insertion.json` retains the flags rather than counting all of them as passes. A flange captured by nut pockets, gravity seating and a correct nominal thread schedule do not override a failed drive interface.

## 3. Handling and stall loads

`static_check.py` used STEP booleans, not bounding boxes alone: 194 candidate pairs after exemptions, **0** exceeding both interference thresholds. Non-clamp instance bounds were [-392.0, -186.0, 0.0] to [440.0, 365.0, 290.900000000005] mm. All 24 print STL/STEP pairs reloaded; largest volume discrepancy was 0.048%. The packed configuration has 72 modules plus the two arms. Minimum wall clearance was 0.90 mm and minimum separating-axis gap between bounding boxes was 1.80 mm. No nonadjacent folded link intersections were found. Packing clearances are not drop protection.

`loads.py` calculated 9.332 kg under its mass assumptions, or 274.64 N at 3 g and 204.70 N for the factored carry case. Using the specified preloads, the minimum grouped friction/demand ratio (charging each joint group with the whole bench's translational demand) was 1.60. The smaller residual arm-base preload after doubling overturning tension was 614.4 N. These are **conditional** margins; the screw/key mismatch means the assumed preloads have not been established in the physical geometry.

`stall.py` meshed four drive parts with Gmsh and solved static obstruction cases with CalculiX. Peak von Mises stresses (MPa) were 5.73 for the carousel at 4.41 N·m, 5.63 for the stage at 4.41 N·m, 8.98 for the auger coupler and 17.63 for the flight at 0.76 N·m. Equal sharing among three horn screws gives 11.67 MPa projected bearing at either 4.41 N·m horn, 38.33 MPa below 50 MPa. The FEA is not an orthotropic material calibration or mesh-convergence study, and von Mises stress is not the shaft shear allowable. See `measurements/stall.json` for mesh sizes, loads and node counts.

Representative factored bending stresses were 3.94 MPa for the feeder column and 7.65 MPa for a controller restraint post. These section checks do not certify all joints or all upright features.

**Tilt warning:** `tilt.py` sliced the pan 0.01 mm below its support face. Its positive-X support extends 5.00 mm from centre. For a centred, full 120 g vessel, even a lower bound on the gravity-line shift at 30° is 9.77 mm: the upright tipping margin is at most **-4.77 mm**. The narrow supports give the lower jaw access but do not hold that vessel upright on their own. Eventual arrest by another surface or removal before transport is not equivalent to demonstrating in-seat stability. No packed-glass impact test was performed. **The handling claim is withheld.**

## What would change the decision

Reconcile the socket solids with the actual supplied screws or redesign around inventory with verified matching sockets. Recheck engagement, head seats, the blocked or marginal insertion paths, and all preloads on the revised geometry. Close the independent base-error envelope, verify the jaw grip and seat retention under tilt, then commission the interlocks and packing restraints with inert loads. No independent verifier score, bench test or successful live demonstration is asserted here. `REPRODUCE.md` identifies the scripts and raw result files.
