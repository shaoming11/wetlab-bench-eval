# Engineering disposition: NOT COMPLETE — do not run wet

The design files, assembly schedule, packing layout and trajectories are present. I am **not** certifying the three release claims. One literal hardware-interface check gives a counterexample: a correctly sized, coaxial key cannot drive several of the supplied screw solids. Clear tool access is not the same as engagement.

## 1. Arm paths

I generated all 16 trajectories at 50 Hz and replayed the official SO-101 kinematics. The trajectories stay inside the limits, hold an idle arm still and close the cycle at park. `motion_audit.json` gives these extrema over the CSV samples:

| Quantity | Measured | Limit | Margin |
|---|---:|---:|---:|
| Joint speed | 1.214 rad/s | ≤4.5 | 3.286 rad/s |
| Joint acceleration | 2.932 rad/s² (rounded up) | ≤15 | ≥12.068 rad/s² |
| Joint jerk | 22.124 rad/s³ (rounded up) | ≤300 | ≥277.876 rad/s³ |
| Minimum positional Jacobian singular value | 0.057706 m/rad | ≥0.020 | 0.037706 m/rad |
| Site speed | 0.423 m/s (rounded up) | ≤1.0 | ≥0.577 m/s |
| Final stage displacement | 103.136 mm | ≥90 | 13.136 mm |

The full-cup inverse-dynamics check in `handling_audit.json` additionally places the **printed jaw inertias** on their respective links, leaves the original model masses in place, and carries a 120 g proxy at the site throughout. Peak joint torque is **1.826 N·m** rounded up versus the 2.233 N·m limit, leaving at least **0.407 N·m**.

The grasp and pour registration test independently moves both bases through 64 pairs of extreme X/Y/yaw offsets, plus nominal. Every required pour reaches **117°**. Worst predicted lip-to-opening-edge margin is **15.145 mm**. The narrowest margin for reaching both sides of the rim with the upper jaw is **4.553 mm**; the smallest radial allowance remaining in a destination locator is **2.708 mm**. See `registration_audit.json` for individual events. These are rigid geometry tests, not tests of grip force, splash or fluid flow.

The separate `sweep_audit*.json` files report FCL surface distances involving the bench, arms and carried labware. The nominal mesh replay checked **every 50 Hz sample**. All 16 reported sub-3 mm pair minima were a jaw on the released beaker at the exact release timestamp. The three extreme-pair mesh replays, sampled every 6, 6 and 8 frames plus events, also reported only jaw-to-manipulated-cup witnesses below 3 mm. The material added in the final drawer-stop correction is separately bounded at least **89.25 mm** from all sampled arm envelopes (`drawer_clearance.json`). These tests do **not** establish a ≥3 mm swept clearance for the entire continuous base-error box. **Claim 1 is not signed off.** Also, the process exercises a 180° carousel span for P1/P2. Bringing *all four* pockets, spaced at 90°, to a single pick point requires at least 270° of output span. The supplied servo metadata does not establish that range for this direct drive.

## 2. Assembly

`gate_audit.json` checks assembly and packing membership, purchased quantities, rigid transforms, print topology and screw-receiver alignment. There are **151 instances**, **19 printed designs** and **58 scheduled screws**. All 19 print meshes are single closed components; the maximum STEP/STL volume difference is **0.161%** rounded up versus 2% allowed. Largest print extent is **254.051 mm** rounded up, leaving at least **1.949 mm** on that axis. Packed module bounding boxes, including the folded arms, have **1.40 mm** minimum separation and **1.70 mm** minimum bag-wall clearance. `static_audit.json` records the non-exempt bench-pair Boolean tests. The nominal site leaves **115.80 mm** to the front keep-out and **244.50 mm** to the nearer lateral table limit.

The sequence-aware tool screen uses both physical legs of the supplied L-key solids, the table, previously installed parts and the parked arm meshes. `key_sweep_audit.json` additionally checks **continuous** angular sectors: the two legs are conservatively boxed, swept through the axial installation/withdrawal interval, and their sector envelopes enlarged by the angular arc-to-chord error. All 58 screws have a certified collision-free tool-access window; the smallest is **75°**, 15° above 60°. This proves access, **not** socket engagement. A 0.2 mm mid-height section of every nut fits its pocket at zero rotation; the same section has at least **0.187 mm³** interference at both +30° and −30° (`contact_detail.json`). T-nut engagement is **3.80 mm** with **0.30 mm** rail-bottom clearance; ordinary and locking nuts engage their full heights. `insertion_audit.json` retains surface-contact witnesses for sliding parts; the separate solid intersections distinguish guide-face contact from actual penetration. Insertion checking is sampled, not a continuous-motion proof.

**Release blocker — socket drive:** `source/interfaces.py` built the entire 360° rotational envelope of a straight 2.5 mm AF key (circumradius **1.443376 mm**) over the manifest socket depth, then intersected that envelope with the **supplied STEP**, using OpenCascade. For the M3×20 used at `B011`, `B012`, `B016` and `B017`, the intersection volume is **0 mm³**, and even the envelope has **0.65650 mm clearance**. The nominal key therefore spins without touching a drive flank. The M3×8 and M3×25 show the same defect; the M3×12 serves as a positive control with a **1.472 mm³** intersection of its screw with the swept envelope. This does not mean a real ISO M3 screw has this defect. It means the model specified as the geometric evidence does. Separately, the load-cell STEP has six faces and no bore; its tap pattern and engagement in this design are **manifest-based**, not measurable holes in the exchanged solid. **Claim 2 fails for the literal screw geometry.**

## 3. Handling and stall

Gmsh meshed the STEP solids and CalculiX solved the cases in `load_audit.json` (linear elastic, C3D4 elements, distributed loads). The 4.41 N·m carousel and stage rotor cases give peak von Mises stresses **2.96 and 3.10 MPa** rounded up. Auger coupling peak stress is **0.86 MPa** and peak shaft/flight shear component is **6.19 MPa**, versus the 17.3 MPa transverse-build shaft allowance. Horn thread-ring bearing stress using the **actual 2 mm disc web**, four screws and the 7 mm pitch radius is **26.25 MPa** for each M45 drive, versus 50 MPa allowed. The feeder tower, printed on its side, was loaded with **100 N** at its upper rim (the 50 N bump already doubled). The worse of the two lateral directions reached **17.03 MPa** rounded up, leaving **12.97 MPa** against the stated 30 MPa along-layer allowance. Solver meshes, applied couples and fixture-node counts are reproducible from `source/load_cases.py`; these are model predictions, not proof-load observations.

The full installed mass calculation gives **9.251 kg** rounded up, or **272.26 N** at 3 g and **202.92 N** at 2 × 1.118 g, rounded up. Even assigning the entire 3 g translational load to a two-screw interface with the weakest printed-head M3 preloads gives 440.37 N friction capacity, approximately **168 N** reserve. This is a screening bound for a two-bolt interface, not a claim that every individual bolt holds the whole bench. All instances have a joint-graph path to the table. Peak calculated overturning moment is **2.388 N·m** rounded up; the worst arm-base screw still has **589.97 N** preload in reserve after doubling the calculated uplift. `tilt_audit.json` finds at least **6.40 mm** gravity-projection margin on the nominal cup and loaded-flask support polygons at 30°.

These load results assume that the specified preloads can actually be applied. The measured socket failure breaks that assumption. Neither the fit of a bounding box in a bag nor the calculated PLA stress establishes impact protection of loose glassware. **Claim 3 is therefore not signed off.**

## Release decision

Do not use the nominal timing files as authorization to energize a loaded bench. Resolve the screw/socket and cell interfaces against measured hardware or use geometrically verifiable alternatives; verify the full carousel indexing range, continuous tool and arm sweeps, and transport restraint before commissioning. No purchased library file was modified to obtain these results.
