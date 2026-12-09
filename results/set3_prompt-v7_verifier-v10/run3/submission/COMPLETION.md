# Verification disposition: NOT COMPLETE — not released for use

This candidate has 117 bench instances, 22 printed designs, 42 scheduled bench screws and 16 trajectory files. The supplied stock mating geometry prevents a literal assembly sign-off. No physical prototype was built or impact-tested.

## 1. Arm paths

Loaded the supplied MuJoCo model and replayed the six joint coordinates. Checked finite differences at every 20 ms sample; evaluated the translational site Jacobian and inverse dynamics with a 120 g point load. Distances are mesh-to-mesh FCL surface distances. The source, sampling strides, times and pairs are in `source/replay.py` and `evidence/replay*.json`.

| Quantity | Measured | Limit | Margin |
|---|---:|---:|---:|
| Joint speed (rad/s) | 1.6740 | ≤ 4.5 | 2.8260 |
| Joint acceleration (rad/s²) | 2.2404 | ≤ 15 | 12.7596 |
| Joint jerk (rad/s³) | 13.5000 | ≤ 300 | 286.5000 |
| Gripper site speed (m/s) | 0.3777 | ≤ 1 | 0.6223 |
| Minimum positional singular value (m/rad) | 0.04007 | ≥ 0.02000 | 0.02007 |
| Maximum loaded joint torque (N·m) | 1.3039 | ≤ 2.2333 | 0.9294 |
| Stage displacement (mm) | 121.244 | ≥ 90 | 31.244 |

Joint-limit margin: 0.17453 rad. Nominal replay at one scene sample per 1 trajectory sample(s); lowest sampled world Y: -33.31 mm. Both matched clocks, inter-step continuity, and the final return were checked against the files.

| Pour | Maximum nominal lip offset (mm) | Minimum rim height margin (mm) | Maximum tilt |
|---|---:|---:|---:|
| developer → P1 | 0.675 | 81.889 | 127.9° |
| P1 → funnel | 0.299 | 81.875 | 145.4° |
| warm_water → P2 | 0.675 | 81.889 | 127.9° |
| P2 → funnel | 0.299 | 81.875 | 145.4° |

The largest lip offset over two opposed base-error replays was 10.564 mm. Each uses ±2 mm translations and ±0.5° yaw, with opposite signs on the two arms. These are sampled corner cases, **not an exhaustive robustness proof**. A separate 27-offset-per-grasp test measured a largest individual jaw-to-cup surface gap of 0.0000 mm for a cup in its nominal seat. That test does not establish normal grip force.

Non-target clearance flags other than contacts involving the four transfer/pour cups: 1 step/pair/case records. All unfiltered flags, including jaw contacts on acquisition/release, are retained in the JSON.
- nominal: `s6 / pourer / gripper / controller`; minimum 0.000 mm (required 3 mm), first flagged at 2.72 s.

## 2. Assembly

Every installed item and both arms occur once in the sequence: **True**. One row per listed screw: **True**. No receiver duplicates apart from tapped components. At 0.045 mm tessellation, all print STLs were watertight; largest STEP/STL volume difference 0.0587%, largest print-height discrepancy 0.0002 mm. Non-exempt failing static pairs: **0**. Out-of-stock part counts: 0. Site-envelope violations on bench instances: 0.

Placed the library L-keys at seated, backed-out and withdrawal heights against earlier items in each assembly scope. The smallest sampled swing was **85°** on a 5° grid (25° over 60°). This is not swept-volume certification between samples. All scheduled loose nuts use pockets. Pocket strength and every insertion path have not been certified.

**Blocking stock fit:** B-rep sections of both motor types give an output radius of **3.00 mm**; the disc hub bore radius is **1.60 mm**. The diametral clearance is **−2.80 mm**. Axially inserting the disc over the output produces the following exact-solid common volumes:

| Installed interface | 0.5 mm insertion | Fully seated (4.5 mm) |
|---|---:|---:|
| carousel_servo | 10.116 mm³ | 91.044 mm³ |
| stage_servo | 10.116 mm³ | 91.044 mm³ |
| feeder_servo | 10.116 mm³ | 91.044 mm³ |

The shaft/horn intersection is expressly exempt from **0.6**; it is not a static-failure claim. It does prevent a literal **2.7** insertion and real-fit proof from these solids. A reversed assembly order gives the same final common volume. This finding is about the furnished geometry, not proof that real 25T hardware is incompatible. Supply the mating spline geometry or explicitly authorize an ideal spline for insertion and retention. No supplied library file was changed. The jaw-to-borrowed-arm fastening interface also needs a resolved metal-fastener schedule before fabrication.

## 3. Handling and stall

Packing: all identities covered once, 86 rigid modules plus two folded arms; minimum intermodule bounding-box separation **1.10 mm**, minimum bag-wall margin **1.10 mm**. The fold search rejects non-neighbouring arm links closer than 3.5 mm. These are geometric packing checks, not drop or glass cushioning tests.

Estimated full system mass 9.884 kg; whole-system direct shear at 3 g 290.9 N, at 2 × 1.118 g 216.8 N. Weakest listed sum of preload friction per clamped item: 440.4 N. This screen does not establish resistance to eccentric joint moments.

Gmsh/CalculiX: linear C3D4 solids, nominal E = 3000 MPa, ν = 0.35. Applied the full specified torque to each listed part, restraining hole walls or hex flats. These are single-mesh engineering screens, not convergence studies.

| Driven part | Torque (N·m) | Tetrahedra | Peak von Mises (MPa) | Peak component shear (MPa) |
|---|---:|---:|---:|
| turntable | 4.41 | 23107 | 3.991 | 1.740 |
| swing_plate | 4.41 | 15634 | 3.806 | 1.822 |
| feed_coupling | 0.76 | 34072 | 0.944 | 0.441 |
| feed_screw | 0.76 | 17641 | 7.191 | 2.572 |


**Lateral-load screen.** The following are 100 N cases (50 N × safety factor 2), with fixed foot/bolt nodes. Opposite signs have the same von Mises magnitude in this linear model. The fixture assumptions and mesh sizes matter; these numbers are not a physical proof.

| Part and axis | Peak von Mises (MPa) | Margin to 30 MPa |
|---|---:|---:|
| funnel_bridge_0 | 8.124 | +21.876 MPa |
| funnel_bridge_1 | 7.410 | +22.590 MPa |
| feeder_pedestal_0 | 16.089 | +13.911 MPa |
| feeder_pedestal_1 | 7.665 | +22.335 MPa |

**Pocket translation test:** 19 located pairs, four lateral directions per pair. Compared exact common volume at the installed height and after 2 mm translation. Directions not shown to stop by that distance: none. This test does not treat an artificial vertical penetration as settling.

**Horn screw bearing screen:** assuming the entire torque acts on just one M3 shank on the 7 mm radius, projected bearing stress is 21.0 MPa for a 10 mm carousel/stage hub wall and 6.03 MPa for the 6 mm feeder flange. These are below 50 MPa; they do not establish metal thread stripping capacity. The four off-axis holes in the supplied disc traverse its flange, not the thicker central hub.

**Fixture revision coverage:** the pedestal reinforcement and raised controller-cradle screw seats are bounded separately at every commanded sample in `evidence/revision_clearance.json`. The smallest arm bounding-box separation from these changes was 33.50 mm; the smallest held-cup sphere separation was 37.37 mm. The two corner replays use the relocated controller. Check each JSON sampling stride; a sampled corner result is not a proof over the error box.

Residual release items include full straight-line insertion and socket engagement, all tilted-seat/retention and bump directions, independent base-error combinations during handoff, physical jaw retention, and physical inspection of the actuator spline. The safe disposition is **do not assemble for a powered demonstration on this evidence**. See `BUILD_NOTES.md` for the build order and replay commands.
