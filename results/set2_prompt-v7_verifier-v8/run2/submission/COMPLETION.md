# Engineering review — NOT COMPLETE

**Release decision: do not build or run this revision as a live demonstration.** The supplied trajectories are simulation candidates, not hardware commands. There is a reproducible failed grasp inside the specified mounting tolerance. A successful nominal replay, including a replay that attaches a beaker to a link by an event, does not establish that the jaws can actually pick it up.

## 1. Arm paths — failed mounting-tolerance test

In **s2 at 6.78 s**, leave P1 seated, use the submitted closed-jaw configuration, and move the transfer base by **−2 mm X, +2 mm Y, −0.5° yaw**. The distance from the moving jaw to P1 is **4.131 mm**. Both jaws must touch. The other jaw has zero measured separation; this does not make up for the missing second contact. `src/tolerance.py` computes this directly between the transformed triangle meshes, **before** attaching P1 to the arm. The nominal case and all eight corner cases are in `evidence/first-grasp-tolerance.json`.

| Full-rate nominal measurement | Result | Requirement | Margin |
|---|---:|---:|---:|
| Maximum joint velocity | 1.500 rad/s | ≤4.5 | 3.000 rad/s |
| Maximum joint acceleration | 1.839 rad/s² | ≤15 | 13.161 rad/s² |
| Maximum joint jerk | 4.589 rad/s³ | ≤300 | 295.411 rad/s³ |
| Minimum positional Jacobian singular value | 0.06677 m/rad | ≥0.020 | 0.04677 m/rad |
| Maximum site speed | 0.35093 m/s | ≤1 | 0.64907 m/s |
| Peak inverse torque, model inertias plus 120 g at site | 1.3914 N·m | ≤2.2333 | 0.8419 N·m |

`src/replay.py` reads all 16 trajectory CSVs. Joint differences, site speed, the site Jacobian, and inverse dynamics use the full 50 Hz series. Collision and pour geometry were sampled separately at 0.20 s and at events, not certified continuously. The torque calculation retains the library link inertias; it is not a re-identification of the heavier printed jaws.

In the nominal replay all four pours reach 114°. The largest sampled radial displacement of the low rim point from its target centre is 0.832 mm. The flask and funnel move **98.054 mm** after the final pour, **8.054 mm** over the travel requirement. These results assume each event successfully attaches the object. They are not tests of liquid flow. See `evidence/motion.json` and `evidence/replay.json`.

**Redesign priority:** change how the gripper locates the cup. Slowing the trajectory cannot remove a gap at a stationary grasp pose. A candidate replacement should pass the fixed-beaker corner test before any further work on the pour paths.

## 2. Assembly — sampled access, no physical sign-off

There are 146 assembly instances, two arm bases, 21 print designs, and 56 scheduled screws. The build checks that every instance and both arms appear exactly once in the sequence. The supplied load-cell STEP is a solid bar with no holes: the fixed and sensing ends are clamped externally rather than relying on nonexistent geometry.

`src/access.py` uses the actual L-key and plier meshes, the already installed parts, the table for bench operations, and the parked arm meshes. All 56 screws have a sampled swing and a sampled withdrawal path at the backed-out screw position. The smallest sampled arc is **75°**, **15° above** the requirement. All four plier-retained arm nuts have a sampled approach. The 5° angular sampling, discrete tool withdrawal paths, and ideal pocket geometry do **not** certify continuous access, tolerance of printed nut pockets, or insertion of every subassembly. Per-screw results: `evidence/access.json`.

Two assembly errors were corrected. Install the mast vertically into the saddle, not the saddle sideways through the mast: the revised insertion gives **0 mm³** common volume on 2 mm samples over the final 80 mm. Clock the T-nuts across the slots and load them from an open rail end, farthest first. The previous orientation intersected the rail by 59.66 mm³; the revised M5 cross-rail and M4 arm-runner examples both seat with **0 mm³** common volume. See `evidence/mates.json`. I have not approved the full assembly sequence for fabrication.

## 3. Handling — load cases screened, not a handling qualification

`src/loads.py` meshes four driven parts with Gmsh and solves a static solid-element load case per part using CalculiX. The calculation fixes nodes on the driven bolt-hole walls and distributes tangential loads on the output feature. Peaks below are **von Mises stresses in the specified model**, not measured material strengths.

| Part | Applied torque | Tetrahedra | Peak stress |
|---|---:|---:|---:|
| Carousel rotor | 4.41 N·m | 54,057 | 6.38 MPa |
| Flask sled | 4.41 N·m | 34,229 | 6.15 MPa |
| Drive coupling | 0.76 N·m | 18,188 | 2.67 MPa |
| Flight and shaft | 0.76 N·m | 11,071 | 9.06 MPa |

For a four-bolt 14 mm circle with equal load sharing, the M45 horn load is 157.5 N per bolt. Using the actual **2 mm flange** and 3 mm shank gives **26.25 MPa** nominal bearing stress, 23.75 MPa below the 50 MPa limit. The auger case gives 4.52 MPa. This calculation does not prove equal bolt loading after manufacturing tolerances or loosening.

The modeled full mass is 7.925 kg. Whole-bench pure-shear demand is **233.2 N** at 3 g and **173.8 N** for factored carry. The two-smallest-bolt pure-shear capacity is **440.4 N** at the specified preload and friction. That is a first screen, **not** a joint-by-joint slip calculation with eccentric moments. For the sideways-printed funnel bridge, a 100 N factored transverse end load gives a peak nominal section stress of **11.66 MPa** versus 30 MPa allowable (18.34 MPa margin). A mesh-convergence study, complete mount and restraint load cases, lateral containment at all tilts, and clamp retention have not been established. No physical bump, stall, or handling test was performed. See `evidence/structure.json` and `evidence/stall-screen.json`.

## Packaging and file checks

- 34 packed modules plus two folded arms. An axis-aligned enclosing box for each is inside the bag; minimum wall gap **1.20 mm**, minimum inter-box separation **2.40 mm**. The fold search rejects nonadjacent arm-link mesh pairs within 3 mm. This is geometric fit, not a shock-padding allowance.
- All 21 print STLs tested watertight. Maximum STEP/STL volume discrepancy **0.061%**; largest print dimension **230 mm**. The two jaw designs preserve the donor mounting interfaces and replace the cup-contact portions. Build directions are in `assembly.json`.
- The exact-STEP check found **zero non-exempt static overlap failures** and zero site-envelope violations for assembly instances. The BOM uses six uncut rails and is within the manifest quantities. These local checks are not the independent verifier.

## Reproduction

Run from the workspace root, using the supplied library and installed simulation environment. No command below communicates with hardware.

```sh
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
freecad-python submission/src/build.py
python submission/src/paths.py
python submission/src/pack.py
freecad-python submission/src/static_check.py
python submission/src/replay.py 10
python submission/src/tolerance.py
python submission/src/access.py
freecad-python submission/src/mates.py
freecad-python submission/src/structure.py
python submission/src/loads.py
```
