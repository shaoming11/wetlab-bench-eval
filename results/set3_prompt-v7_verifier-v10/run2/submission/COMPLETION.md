# Release decision: not complete

**Engineering prototype — simulation files, not an authorization to run the physical demo.** All three release claims are required. The modeled servo–horn interface cannot currently be signed off for assembly or stall torque. This is a finding about the supplied solids, not a claim that the physical manufacturer's horn cannot fit.

The submitted files contain **148 instances, 19 printed designs, 55 scheduled screws and 16 trajectories**. The assembly sequence and the packed inventory each cover every required item once. All 19 print STLs were single, watertight meshes; the largest STEP–STL volume discrepancy was 0.105%, and the largest build-height discrepancy was 0.003 mm. The longest print dimension was 229 mm (27 mm spare). An OpenCascade common-volume screen found no non-exempt static pair over both failure thresholds. The non-clamp site bounds were X −582.001…400, Y −53…514, Z 0…260 mm; this leaves 248 mm from the front keep-out.

The packing audit reassembled all 71 rigid modules and both folded arms, including the jaws, from `modules.json`. Minimum bag-wall clearance was 1.50 mm and minimum separation between **bounding boxes** was 3.00 mm. That establishes nominal geometric fit, not suitable cushioning for glass during travel. The CSV audit found zero joint-position mismatch at step boundaries and at the return to park.

## 1. Arm paths

The analytic inverse kinematics is derived from the supplied MuJoCo model. The two arms exchange measuring beakers on the pan, not directly with each other. The lower jaw enters underneath the cup, between two supports; the upper jaw closes on the rim. Contact normals point vertically, so a small horizontal base displacement does not open up the contact. The pouring path tracks the *lower lip*, not the wrist centre. The stage swings 60° on a 126 mm radius, giving 126 mm of displacement (36 mm over the requirement).

On the 50 Hz trajectory set, nominal MuJoCo replay measured 0.06175 m/rad minimum positional singular value (required 0.020); peak site speed 0.2627 m/s (limit 1.0); peak absolute joint velocity, acceleration, and jerk 0.9981 rad/s, 1.6034 rad/s², and 9.370 rad/s³ (limits 4.5, 15, 300). The screening inverse-dynamics calculation, including model joint dynamics and a 120 g gravity load at the site, reached 1.208 N·m versus 2.233 N·m permitted. This is not a proof of payload inertial torque over all perturbations.

FCL replay used the replacement jaw meshes and attached objects at grasp rather than teleporting them to a nominal wrist pose. All four nominal pours reached 122°. In a replay with the pourer at (+2,+2,+0.5°) and the transfer arm at (−2,−2,−0.5°), the maximum sampled horizontal low-lip miss was 3.73 mm. `offset_check.py` also tested both jaw gaps at the developer grasp for all eight corner offsets: the largest was below 0.000003 mm. These are samples, not continuous clearance certificates; none establishes safety over the entire independent base-error range.

## 2. Assembly

`source/access.py` uses the supplied L-key meshes against the components present in the same assembly scope, including the table for bench steps. It tests both the short tip and, with `--long`, the long tip, from the seated screw through withdrawal offsets. Sampled angle success is not a proof of an uninterrupted swing. T-nuts are preloaded from the ends of the rails; the rotor/horn joints are built away from the support stands. The split auger dog allows the four horn screws to be tightened before installing the flight.

For each of the 55 screws, at least one key orientation gave a sampled swing of 110° or more (50° above the requirement), at 5° angular increments and four axial offsets. `source/install_check.py` separately evaluated 753 solid intersections on sampled insertion paths. The only positive-thickness obstructions it found were the three horn/servo pairs: each still overlaps by approximately **50.58 mm³ with 2 mm of insertion remaining**. This screen uses plain screw envelopes, does not model the borrowed arms as insertion obstacles, and does not prove that the space between samples is clear.

**Unresolved mating geometry:** the STEP output cylinder has a 3.00 mm radius. The horn models a 1.60 mm radius through-bore rather than the female spline. At the modeled seated position, `source/interface_check.py` measures **91.04 mm³ of common material** at each drive, over the 4.5 mm axial engagement. The 0.6 exemption correctly prevents this pair from becoming a static gate failure. It does **not** supply the tooth profile, axial retention, tool access or engagement strength of a real joint. A matching sectional drawing/STEP and the actual retaining hardware are needed. Do not drill out the horn to match the cylinder.

The replacement jaw mounting interfaces, their attachment hardware on the borrowed arms, nut access, and continuous subassembly insertion also require closure before release. The arm trajectory model alone does not demonstrate that a jaw is fastened.

## 3. Handling and loads

`source/loads.py` meshes the moving PLA parts from the submitted STEP files with Gmsh and solves a linear tetrahedral stiffness system in N and mm. It loads an obstructed carousel pocket, blocked flask platform or final auger flight and reacts the prescribed torque at the drive interface. These are idealized jam cases, not drop tests: the material model uses a 3 GPa isotropic modulus and Poisson ratio 0.35; directional allowables must be checked separately. The calculation does not test grip friction, end stops, drive spline strength, clamp preload, or accumulated print defects.

The supplied horn has four holes on a 7 mm radius. Equal load sharing at 4.41 N·m gives 157.5 N per screw. The 6 mm carousel web gives 8.75 MPa nominal projected bearing stress on an M3 shank, below 50 MPa. Equal load sharing is an assumption, not evidence of a complete stall load path. The 30° tilt, axial retention, 50 N bump, bolted-joint slip, and stall strength of every drive component have not all been established. **Do not carry the assembled prototype, energize the mechanism, or use reagents on the strength of this submission.**

| Blocked-output case | Linear tetrahedra | Applied torque | Peak absolute normal stress across print layers | Margin to 10 MPa |
|---|---:|---:|---:|---:|
| Carousel pocket, `wheel` | 21,462 | 4.41 N·m | 4.78 MPa | +5.22 MPa |
| Flask platform, `swing` | 19,438 | 4.41 N·m | 8.39 MPa | +1.61 MPa |
| Final auger flight, `meter_screw` | 3,947 | 0.76 N·m | 9.40 MPa | +0.60 MPa |

The original Z-up stage print reached 11.66 MPa across layers and failed the screen. The submitted stage uses build normal (8,−1,7)/√114 instead. Peak stage displacement was 3.20 mm; peak auger shear was 4.73 MPa. These three parts passed this particular stress screen; they are not the complete drive. A local mesh-refinement study and validation of the bearing and horn boundary conditions are still needed. Verify the physical shaft/horn/retainer stack first, then rerun the jam, grip, access and handling cases on that revision.

## Reproduction

From the workspace root, use `freecad-python submission/source/build.py` for the STEP/STL assembly, `python submission/source/motion.py` for the CSVs, and `freecad-python submission/source/solid_audit.py` to create the part-frame collision meshes in `/tmp/bench`. The packing, replay, access, and load scripts use that scratch directory. `packing.py` writes the bag transforms to `modules.json`. No independent verifier or physical bench test was run.
