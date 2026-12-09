# Engineering disposition: not complete — simulation only

**Do not build, energize, carry loaded, or run this revision as a demonstration.** The design fits the bag and the arm programs satisfy the sampled motion limits, but an arm hits a non-target beaker, the auger cannot follow its installation path, and the replacement jaws have no verified mechanical attachment. These are independent reasons to withhold sign-off. No physical bench was assembled or tested.

| Required claim | Result | Decisive evidence |
|---|---|---|
| Both arms complete the process without interference | **Fails** | At `s6`, 3.98 s, the pourer's fixed jaw touches the developer beaker while approaching the water beaker. Measured separation 0 mm; required 3 mm. |
| A person can assemble the bench with the listed tools | **Fails** | With the auger rotor 95 mm short of its final position along its declared path, it occupies **865.61 mm³** of the already installed head. This is not a tool-search timeout: the printed solids intersect. |
| The assembled and packed bench survive handling | **Not established** | The four jaw attachments lack a scheduled metal load path. A rigid attachment in the MuJoCo replay is not a fastening. Packed bounding boxes also do not restrain the individually packed items. |

The plan view is `layout.svg`. Raw measurements are in `evidence/`. Everything below is a local engineering check, **not** a result from the independent verifier. The CSVs are simulation inputs, not hardware control files.

## 1. Arm motion

`src/paths.py` generated all 16 files. `src/motion_check.py` read them back and processed all 13,258 samples per arm at 50 Hz, including step continuity and return to park. It used the supplied XML's `gripperframe` positional Jacobian, all five positioning joints, and finite differences of the exported joint values.

| Quantity, worst over both arms | Measured | Limit | Margin |
|---|---:|---:|---:|
| Smallest positional singular value | 0.05980 m/rad | ≥0.020 | +0.03980 m/rad |
| Joint velocity | 1.103 rad/s | ≤4.5 | 3.397 rad/s |
| Joint acceleration | 7.634 rad/s² | ≤15 | 7.366 rad/s² |
| Joint jerk | 149.12 rad/s³ | ≤300 | 150.88 rad/s³ |
| Gripperframe speed | 0.3034 m/s | ≤1.0 | 0.6966 m/s |
| Loaded inverse-dynamics torque | 1.505 N·m | ≤2.233 | 0.728 N·m |
| Lowest arm Y | −81.94 mm | ≥−301 | 219.06 mm |
| Funnel displacement | 137.53 mm | ≥90 | 47.53 mm |

The torque calculation uses the stock model inertias plus a 120 g point payload at the site, including its estimated translational acceleration. It is not a measurement of jaw holding force or replacement-jaw motor temperature. The four nominal pours reach 116° tilt. The commanded low rim point has at most 0.0039 mm horizontal error relative to the target centre in the nominal IK calculation; this says nothing about the trajectory of a real liquid stream.

`src/replay.py 1` replayed both arms, the linked jaw meshes, indexed pockets, both carried beakers and the stage at every exported sample. For contact screening it excluded adjacent links, intended seat contacts and jaw approaches to the **named** grasp/release object. Five distinct pairs remained below 3 mm, including the non-target contact in the table. See `evidence/replay.json` for their times. The replay attaches each grasped object rigidly; it cannot prove that a physical grasp succeeded.

`src/tolerance.py` independently checked the developer grasp at `s3`, **7.98 s**, with the beaker left in its nominal rack position. Both pad distances are zero nominally. With the pourer base displaced **+2 mm X, −2 mm Y, −0.5° yaw**, the fixed pad is **5.087 mm away** while the moving pad touches. All eight tested error corners had a positive gap on at least one side. This disproves robust rigid two-sided contact for this revision; it is not evidence that all possible jaw designs fail.

## 2. Assembly, access and packing

- `src/static_check.py` imported the STEP placements for 110 bench instances. All scheduled screw IDs matched, all 110 IDs and both arms occurred exactly once in the add lists, and no library quantity was exceeded. There were no in-scope static site violations or interference failures among 173 broad-phase candidate pairs tested with OpenCascade common solids. This is a check of the **final** positions, not of how parts get there.
- `src/export_check.py` reloaded all 15 STEP/STL pairs. All print meshes were closed and consistently wound. The largest volume discrepancy was 0.041% (limit 2%), the largest build-height discrepancy was less than 0.000001 mm (limit 0.5 mm), and the largest print extent was 243 mm (13 mm spare).
- `src/packing.py` used the actual visual geometry of the folded arms with replacement jaws and separated bounding boxes for the modules. The 74 groups include both arms; every listed item is assigned once. Minimum between-group bounding-box separation and minimum wall clearance were both **0.65 mm**. Each folded arm occupied approximately 209.88 × 110.93 × 219.44 mm in its search frame. This is bare geometry, not allowance for foam, straps, bag tolerances or impacts.
- `src/tool_check.py` placed the listed L-key meshes in the screws' local frames and tested the parts installed so far in each sequence scope, including the table on bench steps. Of 44 screws, **29** had a sampled 60° swing and withdrawal candidate; **15** did not in this search. A sampled candidate is not a certified continuous swing. In particular, none of the four `auger_hub*` screws had a witness. No claim is made that thread engagement, nut retention and insertion have passed across the assembly.
- `src/export_check.py` produced the auger insertion counterexample from the STEP solids: common volume 865.61 mm³, mean overlap thickness 0.996 mm. Changing the order in prose without changing the physical insertion corridor would not fix it.

## 3. Handling and stall loads

`src/loads.py` generated solid tetrahedral meshes with Gmsh and ran linear-static CalculiX screens in N and mm. The moving parts were restrained near the four horn holes. Opposing tangential loads distributed over the output surface had zero net lateral force and the specified resultant torque. The post was restrained at its mounting holes and loaded separately in X and Y at its top. The 100 N post load **already includes** the factor of two on the specified 50 N bump.

| Part | Applied load | Tetrahedra | Result |
|---|---:|---:|---:|
| Auger rotor | 0.76 N·m | 4,145 | Peak component shear 6.07 MPa; 11.23 MPa below the transverse-print shaft allowance. |
| Carousel deck | 4.41 N·m | 31,778 | Peak von Mises stress 2.40 MPa. |
| Stage deck and collar | 4.41 N·m | 35,467 | Peak von Mises stress 5.62 MPa. |
| Auger post | 100 N | 27,336 | Peak von Mises stress 9.00 MPa in the X test and 10.05 MPa in the Y test. |

These are screening results with idealized supports, not mesh-converged anisotropic joint or impact analyses. The mass accounting in `evidence/loads.json` gives 8.73 kg. Under the prompt's preload rules a pair of M3 heads on plastic supplies about 440 N of nominal friction; assigning the entire estimated mass to that pair at 3 g leaves about 183 N of scalar shear capacity. This is **not** a joint-by-joint moment, clamp, insert pullout, fastener loosening or transport proof. The rotationally driven horn bearing loads, glassware lateral stops, packed restraints and all jaw hardware still require verification.

## Release blockers and next decision

1. Establish the jaw fastening interface before revising the grip. The schema gives the printed jaws link frames, but gives separately listed screws and receivers only world placements; `clamped` has no per-jaw instance ID. The two arm tokens are specified for base fasteners. **Clarify whether the borrowed arm's native jaw fasteners may be reused as part of the arm, or specify how to identify and attach library hardware to an articulated link.** This submission does not silently substitute an unlisted screw or a glued joint.
2. Give the grip a demonstrated tolerance range, or positively register the bases. Then reroute the reagent approaches and repeat the full replay with the perturbed bases. Do not infer a safe grip from the program's `grasp` event.
3. Split the dosing cartridge or provide an open insertion end. Demonstrate insertion, retaining-nut access and continuous key swing before testing stall loads. Add transport restraints and recheck the bag with their actual thickness included.
