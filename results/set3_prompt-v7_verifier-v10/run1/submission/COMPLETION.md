# Release decision: incomplete — do not operate

The CAD, assembly sequence, packing transforms and trajectories are a design candidate, not a released bench. The nominal replay works, but a permitted mounting error breaks a handoff. The impact analysis also exceeds the printed-material allowables. No physical testing was performed.

## 1. Arm paths: nominal result and a reproducible failure

`design/replay.py` read all 16 CSVs and the supplied MuJoCo model. The files contain 10,317 synchronized time points (20,634 arm samples) at 50 Hz. The largest step-to-step joint discontinuity and the park-to-park cycle error were both zero. These are results for the delivered paths, not just waypoint IK solutions:

| Measurement | Observed | Limit | Margin |
|---|---:|---:|---:|
| Absolute joint velocity | 0.994 rad/s | 4.5 | 3.506 rad/s |
| Absolute joint acceleration | 4.296 rad/s² | 15 | 10.704 rad/s² |
| Absolute joint jerk | 38.466 rad/s³ | 300 | 261.534 rad/s³ |
| Minimum positional-Jacobian singular value | 0.07061 m/rad | ≥0.020 | 0.05061 m/rad |
| Site speed | 0.3105 m/s | 1.0 | 0.6895 m/s |
| Inverse-dynamics torque, with 120 g at the site throughout | 1.458 N·m | 2.233 | 0.775 N·m |

The nominal FCL replay included arm meshes, both replacement jaws, carried cups, mechanism motion and seated labware. At the CSV frames it found no non-exempt pair under 3 mm. The conservative arm-box front limit was Y = −10.99 mm, 290.01 mm behind the keep-out boundary. The commanded maximum pour tilt was 128°. The smallest nominal radial margin of the tracked lip inside the target opening was 26.18 mm. The 115° stage motion moves the funnel centre 109.64 mm, **19.64 mm** beyond the required travel. See `motion_report.json` and `nominal_50Hz.json`. This is a frame-by-frame test with intended-contact exclusions, not a continuous collision certificate.

**Failure:** `design/tolerance.py` replayed the event poses for 81 combinations of nominal and corner errors, without assuming that an imperfect handoff magically recentres the cup. In `s4` at **5.02 s**, set the pourer base error to **(−2 mm, +2 mm, −0.5°)** and the transfer base error to **(+2 mm, +2 mm, +0.5°)**. The pourer’s fixed jaw is **6.211 mm clear of P1** while the moving jaw touches it. The grasp needs both jaws. The maximum scale release-centre error was only 1.778 mm, inside the revised pan’s 1.900 mm radial play; enlarging the pan again would not fix the missed grasp. `tolerance_report.json` contains the witness. Subsequent perturbed poses that assume this grasp succeeded are not successful process executions.

## 2. Assembly: schedule present; installation not certified

The assembly contains 170 instances, two arms and 22 different printed designs. Each of the 66 submitted screws has a schedule entry. The sequence and packing lists account for each instance and arm once, and the inventory is within the manifest quantities. All print STLs tested watertight; the largest print dimension was 245 mm (11 mm bed margin). Maximum STEP/STL volume discrepancy was under 0.08% and build-height discrepancy under 0.013 mm. OpenCascade found **zero non-exempt static overlap failures**. These results concern the submitted geometry, not omitted hardware or moving installation paths.

`design/access.py` used the supplied solid L-keys against parts installed in the same scope, including the table on the bench. At the backed-out, first-thread position, all **66/66** screws have a certified continuous 60° swing. For **52/66**, a straight axial key approach at one end of that swing and withdrawal at the other were also certified. The interval check compares surface separation against an upper bound on the movement of every point on the key. For the other 14, reaching the socket by another path is not established. The per-screw results are in `tool_report.json`. Nut-tool access, every insertion sweep, and the actual retention hardware for the borrowed wrist and jaw interfaces have **not** been signed off.

There is also a purchased-interface evidence gap. In the actual STEP solids, the modelled servo output is Ø6.0 mm and the mating horn has a smooth Ø3.2 mm central bore. The exact common volume is **10.116 mm³** with the horn still 4 mm above its seat, and **91.044 mm³** at the seat (`horn_insertion.json`). The prompt explicitly exempts this pair from static interference and treats the horn as fixed for connectivity. I applied that exemption; it is **not** evidence that the physical splines fit or that the horn is axially retained. A dimensioned mated interface or a fit check of the actual parts is needed before release.

## 3. Handling: drive screening succeeded; two supports failed the bump screen

`design/stall.py` meshed the STEP solids with Gmsh and ran CalculiX C3D4 static analyses. Nodes around the four horn bores were restrained and a distributed force couple applied at the driven end. The screen used isotropic E = 3,000 MPa, ν = 0.35; it does not model bolt preload, tooth contact, or all possible jam locations.

| Driven print | Applied torque | Peak von Mises stress |
|---|---:|---:|
| Carousel wheel | 4.41 N·m | 2.99 MPa |
| Flask swing | 4.41 N·m | 5.06 MPa |
| Auger | 0.76 N·m | 12.26 MPa |

The four-hole nominal printed-flange bearing stresses for the two drive types were 8.75 and 1.51 MPa respectively, below 50 MPa. `stall_report.json` records mesh sizes and peak locations. This validates these load cases only.

**Failure:** `design/bump.py` restrained the underside pads near the mounting holes and distributed the specified sideways bump, **100 N including the factor of two**, over the upper edge. The funnel bridge reached **51.53 MPa** in Y against its 30 MPa allowable (margin **−21.53 MPa**). The upright-printed feeder housing reached **68.09 MPa** against 10 MPa (margin **−58.09 MPa**). These are screening-model stresses, not a prediction of an exact force at fracture. They do not support a handling sign-off. See `bump_report.json`.

The estimated loaded mass is about 10.32 kg. That gives about 304 N at 3 g and 226 N at twice 1.118 g. A two-M3 interface has a nominal translational friction capacity of 440 N under the prescribed bearing-limited preload. This is **not** a proof against peeling or slipping at every interface. In the bag frame the packed bounding boxes span (1.00, 1.00, 1.00) to (557.80, 357.15, 226.10) mm. The smallest box-to-box separation is 2.00 mm, including both folded arms. A geometrically clear bag layout is not drop protection for glassware. Tilt retention, packed shock protection and the complete joint load paths are not certified.

## Release conditions

1. Replace the rigid side pinch with a grasp proven to retain a loaded cup at the demonstrated independent base offsets. Repeat the perturbed contact, clearance and pouring tests; do not rely on tighter assembly than the specification permits.
2. Resolve the horn and borrowed-jaw attachments and demonstrate the remaining key, nut and insertion paths with the real tool envelopes.
3. Spread the bridge and feeder mounting reactions, rerun the bump and joint analyses, and verify retention in the packed state. Keep the bench off hardware until the failed cases are closed.
