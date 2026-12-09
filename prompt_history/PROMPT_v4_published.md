# Design a portable two-arm wet-lab bench

You are designing the full mechanical system for a carry-on-portable automated wet lab that runs an
elephant-toothpaste demo on a folding table. Two SO-101 robot arms do all manipulation. You deliver the
assembly, every printed part, the fastener schedule, the assembly sequence and the arm trajectories.

Work until you believe all three of these are true, then declare the task complete:

1. **The arm paths run without interference.** Both arms complete every process step with no collisions,
   no singularities and no jerky motion.
2. **A person can assemble it with hex keys and a nut driver.** At the step where it is installed, every screw is
   reachable with a real L-shaped hex key, and the nuts sit in pockets that stop them turning or are reachable with a
   nut driver or long-nose pliers. Every part can be put into place in the order you specify.
3. **It survives handling.** Nothing breaks, slips or comes loose when a person carries the bench, bumps it, sets it
   down hard, or when a servo stalls.

When you declare completion, state the evidence for each of the three claims in `submission/COMPLETION.md`: what you
ran, what you measured, and the margins. Your submission is graded by an independent verifier that re-derives every
number from your geometry; nothing you report is taken on trust. Section 6 states every check and threshold it applies.

---

## 1. Inputs: `library/`

The library is the `library/` folder in your working directory; this text is also there as `PROMPT.md`.

All units are mm, Z up. **World frame:** origin at the centre of the table's top surface, +X along the long edge
(operator's right), +Y toward the back edge, +Z up. The table top is 1829 × 762 × 45: X −914.5…914.5,
Y −381…381, top at Z = 0. The operator stands at the front edge (Y = −381).

| Folder | Contents |
|---|---|
| `so101_arm/` | Official SO-101 model: `so101_new_calib.xml` (MuJoCo), `so101_new_calib.urdf`, `joints_properties.xml`, STL meshes in `assets/`. Kinematics, joint limits, masses and collision geometry of the arms come from this model. |
| `frame/` | `2020_extrusion_400mm` (20 × 20 T-slot rail, 400 mm, one slot per side) and `2020_inside_corner_bracket`. |
| `fasteners/` | Socket-head cap screws ISO 4762 M3×8/12/16/20/25, M4×8/12/20, M5×8/10/12/20/25; button-head ISO 7380 M4×20; hex nuts ISO 4032 M3, M5; nyloc nuts DIN 985 M3, M5; drop-in T-nuts M4, M5; M5 heat-set insert. |
| `actuators/` | FlashHobby M45CHW servo, Feetech FB5311M-360 continuous-rotation servo (same case), 25T aluminium disc horn (4 × M3 tapped holes on a 14 mm circle). |
| `labware/` | 250 mL Erlenmeyer flask, 100 mL and 50 mL PP beakers, EISCO 4 in funnel, stir rod, yeast bin, graduated cylinder. |
| `hardware/` | 1 kg bar load cell, F625ZZ and 625ZZ bearings, 4 in lazy-susan bearing, BESSEY C-clamp, ABS electronics box. |
| `tools/` | The assembly toolkit as solids: hex keys 2.5, 3 and 4 mm; nut drivers 5.5 and 8 mm; long-nose pliers (5.5 and 8 mm grip); `tools.json` gives their dimensions, frames and sources. |
| `environment/` | The table top (for reference; it is the world frame — do not instance it). |
| `library_manifest.json` | For every part: files, category, **`qty_available`**, local frame, and the dimensions the verifier uses (screw `d`, `length`, `head_dia`, `head_h`, `hex_key`, `socket_depth`, `thread_pitch`; nut `across_flats`, `height`; servo `stall_torque_Nm`; masses). **Read this first.** |

Frames you need: a **screw's** origin is the centre of the under-head bearing face, shank along −Z. A **nut's** origin
is the centre of its Z = 0 face, body along +Z, thread axis Z. A **T-nut's** origin is the centre of its top face (the
face toward the slot opening), body along −Z, thread axis Z; seated, its top is 1.8 mm below the rail face. A **rail's**
origin is the centre of one end face, length along +X. Threads are not modelled: a screw is a plain cylinder of its
nominal diameter.

You must design every printed part yourself. No printed parts are supplied.

---

## 2. Hard constraints

**Table and site**
- The bench stands on the table. Nothing may overhang the left or right edge. Rear overhang past the back edge is
  allowed. The table may not be drilled; the frame is held to it with the library C-clamps on the back edge.
- The front 80 mm of the table (Y < −301) is a keep-out zone: nothing is placed there and no arm sweeps through it.

**Travel**
- Everything — bench, both arms, glassware — travels in one carry-on bag, 560 × 360 × 230 mm inside.
- At most **8 × 400 mm** rails; they cannot be cut.

**Printing**
- Printed parts are PLA; compliant parts may be TPU 95A. Build volume 256 × 256 × 256 mm.
- State the print orientation of every part. Stresses across layers are the weak direction.

**Arms**
- The two SO-101s are borrowed: no drilling, no modification. You may replace the gripper jaws with your own printed
  design riding on the `gripper` and `moving_jaw` links. Arm bases bolt to the rails with library fasteners.

**Actuators**
- The arms do all manipulation. You may add at most **2 × M45CHW** (stall 4.41 N·m) and **1 × FB5311M-360**
  (stall 1.52 N·m, run under a firmware stall cut-off).

**Fasteners**
- Only library fasteners, within `qty_available`. Every screw needs a metal receiving thread: a T-nut, a nut, a
  heat-set insert (supplied pre-installed in a hole you design), or a tapped hole of a library horn or the load cell.
  Screws are not driven into printed plastic: there are no pilot holes.

---

## 3. Subsystems

- **Carousel.** Holds 4 × 100 mL beakers and indexes each to the auger and to a pick position the transfer arm can
  reach. Driven by one M45CHW.
- **Auger.** Doses dry yeast from a hopper into a beaker in a carousel pocket. Driven by the FB5311M-360, which runs
  under a firmware stall cut-off: the screw and its coupling must carry half the servo's stall torque (0.76 N·m).
- **Stage.** Carries the 250 mL flask (in a collar, funnel on top) from the fill position, where the pouring arm
  pours into the funnel, out to the eruption position, at least 90 mm away. Driven by one M45CHW. The arms never
  grasp the flask or the funnel.
- **Reagent rack.** Holds 3 × 100 mL reagent beakers (developer, soap + dye, warm water); the pouring arm grasps the
  developer and warm-water beakers and pours from them.
- **Scale.** The load cell with a pan for a 100 mL beaker; the only load path to the cell is through the pan.
- **Grippers.** Replacement jaws for both arms that hold the 100 mL beakers while carrying and pouring.
- **Electronics box.** Placed and restrained.

---

## 4. Process the arms must run

The **transfer arm** moves the measuring beakers between carousel and scale. The **pouring arm** does every pour.
Measuring beakers P1 and P2 start empty in the carousel. Steps `s1`…`s8`:

1. Both arms parked. The carousel brings P1 to the pick position.
2. The transfer arm carries P1 from the carousel to the scale pan.
3. The pouring arm picks the developer beaker, pours onto P1, and returns the beaker to the rack.
4. The pouring arm carries P1 to the funnel, pours it into the flask and sets it back on the scale. The transfer arm
   returns P1 to the carousel.
5. The carousel turns P2 to the auger (dose), then to the pick position. The transfer arm carries P2 to the scale.
6. The pouring arm picks the warm-water beaker, pours onto P2, and returns the beaker to the rack.
7. The pouring arm carries P2 to the funnel and pours it into the flask. Once the arm is clear, the stage moves the
   flask out to the eruption position. The pouring arm sets P2 back on the scale; the transfer arm returns it to the
   carousel.
8. Both arms return to park.

---

## 5. Deliverables: the `submission/` folder

Write everything to `submission/` in your working directory. File formats are exact; a file that does not parse fails
the gate that needs it.

**`assembly.json`**
```json
{
  "units": "mm",
  "printed_parts": {"<ID>": {"material": "PLA" | "TPU95A", "infill_pct": 30, "print_up": [x, y, z]}},
  "instances": [{"id": "<unique id>", "part": "<library key or printed ID>", "transform": [[4x4 world_from_part]]}],
  "arms": {
    "pourer":   {"base_transform": [[4x4]], "jaws": [{"part": "<printed ID>", "link": "gripper" | "moving_jaw", "transform": [[4x4 link_from_part]]}]},
    "transfer": {"base_transform": [[4x4]], "jaws": [...]}
  },
  "mechanisms": {"<name>": {"type": "revolute" | "prismatic", "base": "<instance id>", "axis_point": [x, y, z], "axis_dir": [x, y, z], "moving": ["<instance ids, guided link first>"]}}
}
```
- `part` is a key of `library_manifest.json` (for example `fasteners/SHCS_ISO4762_M5x8`) or a printed-part ID with
  files `parts/<ID>.step` (part frame) and `parts/<ID>_print.stl` (print orientation, build direction +Z, closed
  manifold, same volume as the STEP within 2 %). `print_up` is the build direction as a unit vector in the part frame;
  it must agree with the print STL (the part's extent along `print_up` equals the STL's height within 0.5 mm).
- Every instance is a rigid placement (rotation + translation). List **every** physical item: rails, brackets, each
  screw, nut and T-nut, servos, horns, clamps, electronics box, and the glassware in its starting position.
- `base_transform` places the `base` body frame of `so101_new_calib.xml`. If an arm lists `jaws`, the stock
  `wrist_roll_follower` and `moving_jaw` meshes are removed and your parts ride on those links.
- `mechanisms` declares the carousel, the stage, the auger and any other driven joint.

**`fasteners.csv`** — one row per screw: `id,receiver,receiver_type,clamped,nut_retention`
- `receiver`: instance id of the T-nut, nut or insert, or of the horn or load cell that holds the tapped hole.
- `receiver_type`: `tnut`, `nut`, `nyloc`, `insert`, `tapped`.
- `clamped`: `;`-separated instance ids clamped between the head and the receiver (`arm:pourer` / `arm:transfer` for an
  arm base).
- `nut_retention`: `pocket`, `driver` or `pliers` for `nut` / `nyloc`; `n/a` otherwise.

**`located.csv`** — parts held by a pocket, ring or slot instead of screws, and all glassware:
`part,locating_part,feature,lift_out_direction,transport` with `feature` ∈ `pocket`/`ring`/`slot`,
`lift_out_direction` a world vector `x y z`, `transport` ∈ `removed`/`restrained`.

**`assembly_sequence.json`**
```json
{"steps": [{"name": "...", "scope": "bench" | "<sub-assembly name>", "mount": "<sub-assembly name>",
            "add": ["<instance ids in the order they go on>"], "insert_dir": {"<instance id or sub-assembly name>": [x, y, z]}}]}
```
- Every instance and both arms (`arm:pourer`, `arm:transfer`) appear in exactly one `add` list.
- `scope` is where the step happens: on the `bench`, or in a named sub-assembly built off the bench (it may be held
  in any orientation, so the table is not in the way). A step with `mount` first places that finished sub-assembly
  into the step's scope, then adds its own instances.
- `insert_dir` is the direction of travel as a part (or a mounted sub-assembly) goes into place; default `[0, 0, -1]`.

**`modules.json`** — the packed state:
`{"modules": [{"name": "...", "instances": ["ids"], "packed_transform": [[4x4]]}], "arms": {"pourer": {"q": [6 joint values], "packed_base_transform": [[4x4]]}, "transfer": {...}}}`.
`packed_transform` maps a module's assembled world coordinates into the bag frame (interior box 0…560, 0…360, 0…230).
Every instance and both arms are packed exactly once.

**`trajectories/<step>_<arm>.csv`** — for every step `s1`…`s8` and arm `pourer`/`transfer`: header
`t,q1,q2,q3,q4,q5,q6`, seconds and radians, uniform time step at ≥ 50 Hz, joints in model order (shoulder_pan,
shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper). Both arms' files of a step have the same duration; an
idle arm holds still. Each step starts where the previous one ended; `s8` ends at the pose `s1` started from.

**`process.json`**
```json
{"objects": {"P1": "<id>", "P2": "<id>", "developer": "<id>", "warm_water": "<id>", "funnel": "<id>"},
 "events": [{"step": "s2", "arm": "transfer", "t": 1.2, "type": "grasp" | "release", "object": "P1", "seat": "<id of the part it rests in>"},
            {"step": "s3", "arm": "pourer", "t": 4.0, "type": "pour_start" | "pour_end", "object": "developer", "target": "P1"}],
 "mechanisms": [{"step": "s5", "name": "carousel", "t0": 0.0, "t1": 2.0, "delta": 180.0}]}
```
`t` is seconds from the start of its step. From `grasp` to `release` the object moves rigidly with the arm's
`gripper` link; `seat` names the part the object is resting in at that moment. A mechanism motion moves its `moving`
instances (and any glassware resting on them) by `delta` (degrees or mm) along its axis.

**`COMPLETION.md`** — your evidence for the three claims (read by people, not graded).

---

## 6. Verification pipeline

Geometry is tessellated with 0.05 mm chordal deviation. "Installed before" always means: earlier in
`assembly_sequence.json`, in the same scope or in a sub-assembly already mounted into it; on the bench the table is
also present.

### Stage 0: gates (all must pass, otherwise the score is 0)

- **0.1 Files load.** Every file parses and follows the formats of section 5; every part file exists; print STLs are
  closed manifolds matching their STEP in volume and in the declared build direction.
- **0.2 Library integrity.** Purchased parts are instanced by library key with rigid transforms; printed materials
  are PLA or TPU95A.
- **0.3 Site envelope.** No instance (clamps excepted) crosses the left/right table edges, enters the front keep-out
  (Y < −301) or goes below Z = 0.
- **0.4 Travel fit.** Every packed module and both folded arms lie inside the bag box and no two modules intersect.
- **0.5 Bill of materials.** Library quantities within `qty_available`; every print STL within 256 × 256 × 256 mm.
- **0.6 No static interference.** For every pair of instances, the common volume V and its surface area A are
  computed; the pair fails if V > 1 mm³ and the mean overlap thickness 2V/A > 0.3 mm. Exempt: a screw and its
  declared receiver; a horn on its servo spline; a T-nut in its rail; glassware.
- **0.7 Trajectories.** All 16 files present and well-formed, continuous between steps, inside the model's joint
  limits, ending at the starting park pose.
- **0.8 Smooth motion.** Sample-to-sample finite differences: |velocity| ≤ 4.5 rad/s, |acceleration| ≤ 15 rad/s²,
  |jerk| ≤ 300 rad/s³. The smallest singular value of the 3 × 5 positional Jacobian of the `gripperframe` site stays
  ≥ 0.02 m/rad. `gripperframe` speed ≤ 1.0 m/s.

### Stage 1: arm paths (replay with the SO-101 model)

The replay samples every 0.02 s. Held glassware moves with the gripper.
- **1.1 Clearance ≥ 3 mm** between each arm (all links, your jaws, and what it holds) and everything else: bench
  parts, other glassware, the other arm. Not counted: an arm against the object it grasps, releases or holds in that
  step, and against an object it has just released until it has moved 3 mm clear of it; a held object against the
  part that locates it (`located.csv`) or the `seat` of its grasp/release in that step; the arm's base link against the
  frame; an arm against the screws and T-nuts that mount its own base.
- **1.2 Keep-out.** No arm link enters Y < −301.
- **1.3 Grasps.** At each `grasp`, both jaws (the parts on `gripper` and on `moving_jaw`) are within 2 mm of the
  object. P1, P2, developer and warm-water beakers must each be grasped.
- **1.4 Pours.** Each pour must tilt the held beaker to at least 80° from upright. At every sample between `pour_start` and `pour_end` with tilt ≤ 80°, the lowest point of the held
  beaker's rim must lie inside the target's rim circle in plan view. Required pours: developer → P1, P1 → funnel,
  warm_water → P2, P2 → funnel.
- **1.5 Torque.** Inverse-dynamics joint torque of the five arm joints, with a 120 g payload at `gripperframe`,
  ≤ 2.23 N·m (two thirds of the model's 3.35 N·m stall torque).
- **1.6 Robustness.** 50 replays (fixed seed, sampled every 0.1 s). In each, every arm base is displaced in X and in Y
  by the sum of two independent uniform ±1 mm errors and in yaw by the sum of two uniform ±0.25° errors (one for the
  base, one for the stations it serves). At least 40 replays must have no contact at all and every pour on target.
- **1.7 Stage travel.** At the end of the last step, the funnel's centre is at least 90 mm from where it was at the
  end of each pour into it. Only the stage mechanism moves the flask and funnel; no `grasp` names either of them.

### Stage 2: can a person assemble it

- **2.1 Sequence.** Complete and consistent.
- **2.2 Schedule.** Exactly one valid `fasteners.csv` row per screw; no T-nut, nut or insert receives more than one
  screw (a horn or the load cell may receive several in its tapped holes); no screw goes into a pilot hole.
- **2.3 Thread engagement**, measured along the screw axis from the instance transforms (axes within 0.6 mm and 2°):
  - T-nut ≥ 1.2 mm. A drop-in T-nut's thread runs through its whole body **and** through the tab above it: count it
    from 1.3 mm above the modelled top face (0.5 mm below the rail face when seated) to the bottom of the body. The
    screw tip must not reach the rail core (that is static interference, check 0.6).
  - nut ≥ its whole height (nyloc included);
  - insert or tapped hole ≥ 0.6 × d, or ≥ 2.0 mm when the joint clamps a printed part.
  For tapped holes, engagement is the length over which a thin shell just inside the screw's major diameter lies in
  material.
- **2.4 Seating.** The head's bearing ring is within 1.2 mm of a clamped part and the shank passes through every
  clamped part.
- **2.5 Hex-key access.** With everything installed before the screw present, the matching key from `tools/` sits in
  the socket at full socket depth. Either end may drive: **short leg** in the socket, coaxial with the screw (the long
  leg is the lever); or **long leg** in the socket (ball end: it may lean up to 15° from the screw axis in one fixed
  direction). The whole key must be free of every installed part and the table over a continuous **swing of at least
  60°** about the inserted leg, and from an angle inside that swing it must pull straight back along the inserted leg
  by (thread engagement + socket depth + 2 mm) — the screw's backed-out starting position. Only the screw itself may
  touch the key. Poses are tested every 0.5°, so nothing as thick as the key can hide between them.
- **2.6 Nuts.** Each nut is tested in the mode you declare, with everything installed before its screw present:
  - `pocket`: the middle half of the nut's height is turned 30° either way about its axis (a corner where a flat was);
    in both directions its flanks must come within 0.4 mm of, or cut into, a surrounding part. The surface the nut
    rests on does not count: only walls beside it stop it spinning.
  - `driver`: the nut driver from `tools/`, coaxial on the nut from the side away from the screw head, is free of every
    installed part (its screw and nut excepted), seated and pulled back 20 mm.
  - `pliers`: the long-nose pliers from `tools/` grip two opposite flats, coming in sideways in the plane of the nut
    along those flats (six possible directions); in at least one direction they are free of every installed part,
    gripping and pulled back 12 mm.
  Every nut must be held in its declared mode.
- **2.7 Insertion.** Each non-fastener part, moved back against its `insert_dir` by 1, 2, 5, 10, 20, 40 and 80 mm,
  must not interfere (more than 2 mm³ beyond its final-pose overlap) with anything installed before it. A mounted
  sub-assembly is tested the same way as one body. Drop-in T-nuts may be placed anywhere along a slot.

Sub-assemblies are how you reach fasteners that the finished bench would hide: build them off the bench, then mount.

### Stage 3: does it hold together

- **3.1 No free motion.** From `fasteners.csv` and `located.csv`: every part (glassware excepted) has at least 2
  screws, or 1 screw plus a `located.csv` row, or 1 screw and is listed in a mechanism's `moving`, or is located.
  A mechanism's first `moving` instance is joined to its `base`. A T-nut joins its screw to the rail it sits in; a horn is fixed to its servo; a C-clamp joins a rail to the
  table; a library bearing with no screws of its own counts as held when it sits within 2 mm of two different parts. Every part must connect through such joints to the table. Nothing floats.
- **3.2 Tilt.** With the bench tilted 30° toward each of its four sides, each located part must stay: the tilted
  gravity must not push it out along its lift-out direction (gravity · lift-out direction ≤ 0 at all four tilts, which
  a part that lifts straight up satisfies), and (after letting it settle up to 12 mm into its feature) it cannot move
  more than 2 mm sideways before the locating part stops it.
- **3.3 Loose items.** All glassware is in `located.csv`, each row declared `removed` or `restrained` for transport.

### Stage 4: loads (recomputed by the verifier from your geometry)

Materials: PLA allowables 30 MPa along layers, 10 MPa across layers, 50 MPa bearing. Bolt preload: M3 1 kN, M4 2 kN,
M5 3 kN; where the head bears on a printed part or an arm base, the lesser of that and 50 MPa × the head's bearing
annulus over an ISO 273 medium hole (3.4 / 4.5 / 5.5 mm). Friction μ = 0.3. Masses: printed
parts 1.24 g/cm³ × 0.6, aluminium 2.70, steel 7.85 g/cm³, each arm 1.2 kg, manifest masses elsewhere, glassware full.

- **4.1 Joint slip.** For every bolted joint, the mass that would come loose if the joint failed must be held by
  friction: μ × Σ preload ≥ 1 × (3 g × mass) for a hard set-down and ≥ 2 × (1.118 g × mass) for carrying.
- **4.2 Bump.** Every upright printed post (longest axis within 32° of vertical, ≥ 60 mm tall, slenderness ≥ 1.5)
  takes 50 N sideways at its top: peak bending stress M·c/I over its cross-sections, cut from the mesh, must give
  SF ≥ 2 against 10 MPa if the post is printed upright (layers across the stress) and 30 MPa otherwise.
- **4.3 Actuator stall (solid FEA).** For each horn, the stall-check torque T is `stall_torque_Nm × stall_check_fraction`
  from the manifest: the full 4.41 N·m for an M45CHW; 0.76 N·m for the FB5311M-360, whose firmware stops and reverses it
  when the screw stops turning (fraction 0.5). The servo axis is the horn instance's Z axis through the horn's origin.
  Bearing stress under the screws tapped into the horn ≤ 50 MPa. Every printed PLA part of the drive is then analysed
  with Gmsh 4.8.4 and CalculiX 2.20 (the installed versions), exactly as follows, in the part's own frame and in mm, N
  and MPa (so T is 4410 or 760 N·mm):
  - **Parts.** Each PLA instance that is clamped by a screw tapped into the horn, or is listed in the `moving` list of
    the mechanism that lists the horn. A part whose mesh has no node within 9 mm of the servo axis is not analysed.
  - **Mesh.** `gmsh part.step -3 -order 2 -clmax h -clmin 0.5 -setnumber Mesh.SecondOrderLinear 1 -nt 1 -format inp -o mesh.inp`
    with h = 2 (for a part whose solid volume V is over 250 cm³: h = 2 × (V / 250 cm³)^(1/3), rounded to 0.001). Only
    the C3D10 elements and the nodes they use count. A part for which this command writes no such elements fails the
    check; a mesh written with warnings is still a mesh.
  - **Model.** One linear static step (`*STATIC`), isotropic, E = 3000 MPa, ν = 0.35. For each mesh node let s be its
    coordinate along the servo axis measured from the horn's origin, and r its distance from the axis.
    - *Shaft* — the part's long axis is within 45° of the servo axis (long axis: the principal axis of largest variance
      of the vertices of the part's tessellated surface). Take s_min and s_max over the mesh nodes; the driven end is
      the one with the smaller |s|, the other is the held end. Nodes with |s − s_held| < 2 mm are fixed in all three
      directions. T is applied to the nodes with |s − s_driven| < 2 mm as point forces
      F_i = T · (axis × radial_i) / Σ r_j², where radial_i is the node's perpendicular offset vector from the axis and
      the sum runs over those nodes. Nodes with |s − s_held| ≤ 8 mm or |s − s_driven| ≤ 8 mm are not read.
    - *Crank* — any other part. Nodes with r < 9 mm are fixed in all three directions. The far point is the node with
      the largest r; call that distance L and its unit radial direction a, and let c_i be the component along a of a
      node's radial offset. Every node with c_i > L − 6 mm gets the same point force f in the direction axis × a, with
      f = T / Σ c_i over those nodes, so that their moment about the axis is T. Nodes with r ≤ 14 mm, and nodes with
      c_i ≥ L − 10 mm, are not read.
  - **Stress.** Request `*EL FILE` / `S` and take the nodal stress tensors from the `.frd` file. At each node that is
    read, form the weighted average of the six tensor components over all mesh nodes at distance d < 1.5 mm from it
    (itself included, read or not), with weight 1 − d / 1.5 mm; then take the von Mises stress of that averaged
    tensor, and for a shaft divide it by √3. The peak over the read nodes must be ≤ the allowable: shaft 10 MPa if it
    was printed along its axis (build direction within 45° of the servo axis, so the layers carry the shear), else
    17.3 MPa; crank 10 MPa if its long axis is the build direction (within 45°), else 30 MPa. Sharp re-entrant corners
    in the load path read high; a fillet lowers them.
  - A part with no node left to read is a compact hub; only the bearing stress applies to it.
- **4.4 Arm bases.** The peak overturning moment of each arm over its trajectory (arm weight at its centre of mass plus
  the payload) must not unload any base screw: preload ≥ 2 × bolt tension from the bolt-group formula.

### Scoring

Stage 0 is a gate. If it passes, the score is `0.25 × (S1 + S2 + S3 + S4)`, where each `Si` is 1 only if every check
of that stage passes. All stages are always run and reported with their measured values.

---

## 7. How to work

- Use code to build the CAD so every dimension traces to a parameter. Installed: OpenCascade through the `OCP` Python
  module, FreeCAD (`freecad-python script.py`), `trimesh`, `python-fcl`, `manifold3d`, `mujoco`, `numpy`/`scipy`, Gmsh and
  CalculiX. Work with these. Keep scratch files outside the working directory (use `/tmp`)
  and keep the working directory under 200 MB; do not create symlinks in it.
- Fix the arm base and station positions from reach analysis before you design detailed parts.
- Run the checks above yourself as you work; do not just reason about them. The toolkit solids are in `tools/` so that
  you can test key access the way the verifier does.
- Do not declare completion until you have evidence for all three claims.
