# Engineering disposition: NOT COMPLETE

**Do not run these trajectories on hardware or use this assembly for the reaction.** This is an offline mechanical design candidate, not a validated bench. A permitted base mounting error makes one jaw miss the very first measuring beaker. No prototype, physical tool trial, load test, or chemical test was performed.

## 1. Arm motion — nominal motion is smooth; the robust grasp fails

The decisive test is reproducible with `python submission/design/grasp_check.py`. It loads the actual cup and replacement jaw meshes, rotates P1 with the carousel, and evaluates both jaw-to-cup distances at the `s2` grasp (7.38 s). Nominally both distances are zero. With the transfer base displaced **−2 mm X, +2 mm Y and +0.5° yaw**, the fixed jaw still contacts the cup, but the moving jaw is **1.471 mm away**. Contact requires zero gap. This is a failure before P1 leaves the carousel; a lip-on-target simulation that attaches the cup anyway cannot demonstrate a successful physical pour.

The 16 candidate files have 20,020 rows in total at 50 Hz. `design/replay.py` finite-differences the CSVs, evaluates the MuJoCo site Jacobian at every sample, and checks the loop closure. For the nominal trajectory:

| Quantity | Measured | Limit | Margin |
|---|---:|---:|---:|
| Peak joint speed | 0.9373 rad/s | 4.5 | 3.5627 rad/s |
| Peak joint acceleration | 2.8771 rad/s² | 15 | 12.1229 rad/s² |
| Peak joint jerk | 24.759 rad/s³ | 300 | 275.241 rad/s³ |
| Minimum positional singular value | 0.07260 m/rad | ≥0.02000 | 0.05260 m/rad |
| Peak site speed | 0.2732 m/s | 1 | 0.7268 m/s |
| Minimum joint-limit slack | 0.07521 rad | ≥0 | 0.07521 rad |
| Maximum position discontinuity at a step boundary or at loop closure | 0 rad | 0 | Exact to CSV precision |

The inverse-dynamics screening estimate, conservatively putting the 120 g point payload on the arm throughout, peaks at 1.3543 N·m against 2.2333 N·m (0.8790 N·m margin). It uses the supplied link inertias, not newly identified inertias for the printed jaws. The stage rotates a 70 mm offset through 90°, giving a 98.995 mm displacement (8.995 mm above the requirement).

`design/tolerances.py` separately propagates rigid grasps through 64 pairs of extreme base poses. Conditional on a successful attachment, its largest measuring-beaker release offset is 1.6713 mm against 1.85 mm radial pocket clearance. Maximum horizontal lip error **at pour event endpoints** is 8.7684 mm. Neither is a bound on every intermediate configuration or a cure for the failed grasp. The mesh sweep in `clearance_audit.json` reports contacts, including intended seat and approach contacts; it is not a continuous self-collision or full tolerance certificate.

## 2. Assembly — documented, not cleared for assembly

The package includes 143 explicit instances, 19 distinct printed designs, two arms, and one fastener-schedule row per installed screw (56 screws). `design/load_paths.py` checks quantities and exact ID coverage. Rail nuts slide in from the open end, farthest first; receiver subassemblies allow captive nuts to be placed before their pockets face the table. The electronics tray and scale precede the arms and turntable so those parts do not obstruct their mounting screws.

`design/toolcheck.py` uses the supplied **solid L-keys**, not cylindrical proxies. It checks 5° azimuth increments with the screw seated and backed out, against only the geometry already installed in that scope. A sampled swing is not proof of a continuous 60° swing. Insertion is screened at 13 approach offsets; the contact list in `assembly_audit.json` includes both possible obstructions and intended touching surfaces. For example, during insertion of `left_back` the screw mesh contacts the already installed `left_cross` mesh 0.75 mm before final placement in the corner bracket. These contacts have not all been resolved or shown benign. Captive-pocket antirotation and real tool withdrawal are not certified.

After reordering the build, all 56 screws had a sampled clear sector of at least **80°**, 20° more than the required swing. The independent insertion screen still flagged **21** approaches. The former does not cancel the latter.

There is also a specific input-model limitation: `library/hardware/load_cell_1kg_bar.step` is a six-planar-face block. The manifest describes tapped holes, but the STEP has **no bore surfaces**. The schedule uses the manifest's nominal hole positions; the solid itself cannot establish the actual thread depth or bottoming margin. Do not interpret the screw/receiver interference exemption as evidence of threads.

## 3. Handling — some load cases evaluated; no system sign-off

The packed placement uses 44 non-arm modules plus the two folded arms. `design/packing.py` encloses transformed part and arm meshes with boxes. `design/tolerances.py` independently measures those box placements: minimum wall clearance **1.00 mm**, minimum between-module clearance **1.00 mm**, before padding. This proves neither shock protection nor positive restraint of demounted hardware. `design/load_paths.py` finds a path to the table for each item in the declared joint graph; graph connectivity is not pullout or slip strength.

`design/strength.py` meshes the driven components in Gmsh and runs linear tetrahedral CalculiX static cases. The cases fix the drive-hole surfaces and distribute tangential forces near a pocket, collar, coupling bolt circle, or flight tip. They apply the full 4,410 N·mm or 760 N·mm in their respective models. The raw results include element and loaded-node counts in `drive_audit.json`. The stage rotor reached 4.788 MPa equivalent stress, the detachable metering coupling 1.096 MPa, and the metering screw 27.219 MPa. These are equivalent stresses for **specific load distributions**, not measured interlayer or maximum shear stresses. They cannot establish a safety factor for a localized jam or a print defect. A previous carousel run used the earlier pocket ring; repeat its analysis before using it for the present revision.

No positive whole-bench margin has been established for every 3 g joint-slip case, every 50 N bump direction, bearing and insert pullout, or transport retention. In particular, neither friction-grip capacity on a full cup nor eccentric joint slip follows from the nominal actuator torque check. I therefore make **none of the three completion claims**.

## Static screening and revision notes

`mesh_audit.json` is the static screen for the delivered geometry. After setting back the barrel entrance to clear the metering flange screw heads, it tested 166 candidate pairs and found no pairs above the specified overlap threshold. This uses the supplied library tessellations and is **not** a claim of passing the verifier's independent tessellation. `cad_audit.json` is a development-run report: the exact-STEP test in `design/inspect_cad.py` should be run afresh against the delivered files rather than treating a previous revision's result as certification. The diagnostics and CSVs are for model review only.

## Next design decision

Redesign the cup interface so that the allowed lateral base error cannot remove the opposing contact. Re-run the single `s2` witness first; only after it passes should the whole process be replayed with uncertain seating, perturbed bases, and self-collision enabled. Resolve the bracket insertion witness and verify the actual cell interface separately. These are changes to the physical design, not changes to pass/fail thresholds.
