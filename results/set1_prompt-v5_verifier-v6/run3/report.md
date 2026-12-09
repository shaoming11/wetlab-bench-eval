# Verification report (verifier 1.0.0)

**Primary score: 0.0**  (Stage 0 gate FAILED; ungated stage score 0.75)

## Stage 0: gates: FAIL (7/8)

| Check | Result | Measured | Threshold | Detail |
|---|---|---|---|---|
| 0.1 Files load | pass | 0 problems | 0 |  |
| 0.2 Library integrity and materials | pass | 0 problems | 0 |  |
| 0.3 Site envelope (front keep-out, side edges, table plane; rear overhang allowed) | pass | 0.0 mm margin | 0.0 |  |
| 0.4 Travel fit (carry-on 560 x 360 x 230) | pass | 0.0 mm outside | 0.0 |  |
| 0.5 Bill of materials (library quantities, <= 8 uncut rails, print volume) | pass | 0 problems | 0 |  |
| 0.6 No static interference (mean overlap thickness 2V/A) | **FAIL** | 0.343 mm | 0.3 | box_slide x end_gate: overlap 82.0 mm3, mean thickness 0.34 mm |
| 0.7 Trajectories present, continuous, within URDF joint limits | pass | 0 problems | 0 |  |
| 0.8 Smooth motion (velocity, acceleration, jerk, singularity margin, tool speed) | pass | {'max_vel': 1.214, 'max_acc': 2.931, 'max_jerk': 22.1, 'min_sigma': 0.0577, 'max_tool_speed': 0.422} rad/s, rad/s2, rad/s3, m/rad, m/s | {'max_vel': 4.5, 'max_acc': 15.0, 'max_jerk': 300.0, 'min_sigma': 0.02, 'max_tool_speed': 1.0} |  |

## Stage 1: arm paths: PASS (7/7)

| Check | Result | Measured | Threshold | Detail |
|---|---|---|---|---|
| 1.1 Minimum clearance of arms and held glassware (to the bench and between the arms) | pass | 6.83 mm | 3.0 | tightest: pourer:shoulder x pourer_seat2 at ('s4', 13.96); contact samples: 0 |
| 1.2 No arm sweeps through the front keep-out | pass | None mm | 0.0 |  |
| 1.3 Grasps: both jaws on the beaker at every grasp | pass | 0 problems | 0 |  |
| 1.4 Pours: the lip stays over the target opening for the whole pour | pass | 10.7 mm min lip margin | 0.0 |  |
| 1.5 Joint torque with a full beaker (inverse dynamics) | pass | 1.723 N m | 2.23 |  |
| 1.6 Robustness: 50 replays with perturbed arm bases, no contact and pours on target | pass | 50 replays | 40 |  |
| 1.7 Stage travel: the funnel ends at least 90 mm from where it was at each pour into it, moved by the stage only | pass | 103.1 mm | 90.0 |  |

## Stage 2: can a person assemble it: PASS (7/7)

| Check | Result | Measured | Threshold | Detail |
|---|---|---|---|---|
| 2.1 Assembly sequence is complete and consistent | pass | 0 problems | 0 |  |
| 2.2 Fastener schedule: one valid row per screw | pass | 0 problems | 0 |  |
| 2.3 Thread engagement | pass | -0.0 mm min margin | 0.0 | 58 checked |
| 2.4 Screw heads seat on the clamped parts and shanks pass through them | pass | 0.0 mm max seat gap | 1.2 | 58 checked |
| 2.5 Hex-key access at the installation step (real L-key, swing and withdrawal) | pass | 212.0 deg min swing | 60.0 | 58 checked |
| 2.6 Nuts are captive in a pocket or reachable with the nut driver or the pliers | pass | 1.0 fraction of nuts held | 1.0 | 15 checked |
| 2.7 Every part reaches its place along its insertion direction | pass | 0 blocked parts | 0 |  |

## Stage 3: does it hold together: FAIL (1/3)

| Check | Result | Measured | Threshold | Detail |
|---|---|---|---|---|
| 3.1 No free motion: every part has 2 fasteners, or 1 fastener plus a locating feature, or is located; nothing floats | **FAIL** | 6 free parts | 0 | located.csv: unknown part 'transfer_seat0' or locating part 'arm:transfer'; located.csv: unknown part 'transfer_seat1' or locating part 'arm:transfer'; located.csv: unknown part 'transfer_seat2' or locating part 'arm:transfer'; located.csv: unknown part 'pourer_seat0' or locating part 'arm:pourer'; located.csv: unknown part 'pourer_seat1' or locating part 'arm:pourer'; pourer_seat0; pourer_seat1; pourer_seat2; transfer_seat0; transfer_seat1; transfer_seat2 |
| 3.2 Located parts stay put when the bench is tilted 30 deg toward each side | **FAIL** | 2 parts | 0 | auger_servo: not restrained sideways by the locating feature within 2 mm; electronics: tilted gravity has a component along the lift-out direction |
| 3.3 Loose items: all glassware is located and every located part is declared removed or restrained for transport | pass | 0 items | 0 |  |

## Stage 4: load checks: PASS (4/4)

| Check | Result | Measured | Threshold | Detail |
|---|---|---|---|---|
| 4.1 Bolted joints do not slip: 3 g set-down (SF >= 1) and 1 g + 0.5 g carry (SF >= 2) | pass | 6.23 min normalised SF | 1.0 |  |
| 4.2 Bump: 50 N sideways at the top of every upright printed post (SF >= 2) | pass | 4.95 min SF | 2.0 |  |
| 4.3 Actuator stall: stall torque through each horn into its printed parts (solid FEA, locally averaged stress) | pass | 9.55 min SF vs allowable | 1.0 |  |
| 4.4 Arm-base bolts: peak overturning moment does not unload a bolt (SF >= 2) | pass | 9.93 min SF | 2.0 |  |
