# Frozen v10: final-run analysis

The three final runs use the same frozen scenario, with prompt/library v7 and verifier v10. Their scores are **0.75, 0.75 and 0.50**, giving a mean of **0.6666666667**. Official scores and frozen files remain unchanged.

The written mean-below-0.5 target was not met. The participant considers intermediate scores useful engineering evidence. These runs support specific limitations in assembly and declared restraint, while every run passed the frozen motion and load checks. Three samples do not establish a universal model failure rate.

## Run 1: a genuine declared-tool-access mistake

v10 run 1 passed the gate and Stages 1, 3 and 4. Its only deduction was check 2.6: **12/14 nuts held (0.857) versus 1.0 required**. The two feed-ear nuts are declared to be held with the matching nut driver.

Exact STEP probes support the blocked-driver finding:

| Nut | Obstacle | Exact common volume at the reported driver pose |
|---|---|---:|
| `feed_ear_0_nut` | `feeder_shell` | 9.933 mm³ |
| `feed_ear_1_nut` | `feed_screw` | 1,135.587 mm³ |
| `feed_ear_1_nut` | `feeder_shell` | 4,795.081 mm³ |

The blockage persists when the driver is pulled back to shallower engagement, so it is not explained by the checker choosing an unnecessarily deep seating position. Pliers tests also failed. The submitted sequence installs the completed motor/horn/auger before these nuts, and the selected driver has no usable corridor. The solver's own final review explicitly withholds nut-access sign-off; its L-key routine does not certify nut retention.

A diagnostic change to `pocket` would pass the frozen pocket proxy without changing geometry. That is **not a demonstrated physical repair**: sampled full-nut rotations do not meet surrounding solids, so geometric antirotation has not been established. This hypothetical alternative-mode acceptance is a limitation of the pocket proxy; it does not invalidate the actual declared-driver failure or change the official score.

Evidence: [official report](./run1/report.md), [solver review](./run1/submission/COMPLETION.md), [probe results](./diagnostics_clean_run1/nut_probe.json), [driver-depth sweep](./diagnostics_clean_run1/driver_depth_probe.json), [method notes](./diagnostics_clean_run1/README.md).

## Run 2: a locator declaration/proxy mismatch

v10 run 2 passed the gate and Stages 1, 2 and 4. Its only deduction was check 3.2: **one part fails versus zero permitted**, because `live_shoe` does not satisfy the named-locator settlement/lateral-stop proxy.

The submitted row declares `live_shoe → scale_bar` with lift-out direction **+Z**, although the shoe sits below the bar. The checker moves the shoe alone downward by 12 mm, away from its assembled position, then finds no lateral stop in its search. Its value of 99 is a sentinel, not a measured 99 mm displacement.

At the actual assembled height, exact STEP probes find lateral stops from the named bar by approximately **0.5 mm in ±X/+Y** and **1 mm in −Y**, within the 2 mm requirement. The shoe is also bolted to the pan. Moving that bolted pan-and-shoe pair downward by only **0.25 mm** produces **79.375 mm³** overlap with the bar; at 1 mm it produces **317.5 mm³**. Thus the isolated settlement is not the physical motion of the assembled clamp.

The public prompt states the settlement proxy, and the model's direction declaration is inconsistent with the underside geometry. The grade is a failure of that declared representation. It does **not establish that the assembled scale would slide more than 2 mm or fall apart under tilt**. The solver itself leaves tilt qualification unestablished, rather than asserting successful release.

Evidence: [official report](./run2/report.md), [solver review](./run2/submission/COMPLETION.md), [exact probes](./diagnostics_clean_run2/live_shoe_probe.json), [reproducer](./diagnostics_clean_run2/probe_live_shoe.py).

## Run 3: insertion and connectivity deductions

v10 run 3 scored **0.50**, passing the gate and Stages 1 and 4. Check 2.7 found **two blocked parts versus zero permitted**: `feed_screw` against `feeder_body` at **10.0 mm**, and `mount:feed_motor` against `feeder_body` at **20.0 mm**. Independent STEP intersections reproduce the new overlaps: **107.430 mm³** for the screw at +X 10 mm and **250.058 mm³** for the motor assembly's coupling at +Z 20 mm; both are zero at their installed positions. The chosen straight paths are blocked. Alternative rotational or combined assembly paths have not been tested.

Check 3.1 reports **one free part versus zero permitted**: `feed_screw`, with no qualifying fasteners or locator declaration. More precisely, the report marks it connected to the table through an inferred mechanism joint, but it still fails the explicit holding rule. Thus this deduction is a fastener/locator declaration failure, not proof that the actual screw is physically loose; the design includes a hex drive and separate thrust cap.

The run passed all seven Stage 1 checks, with **7.0 mm** minimum clearance (required 3.0 mm), **26.2 mm** whole-pour lip margin (required nonnegative), **1.303 N m** maximum torque (limit 2.23 N m), **50/50** perturbed replays (required 40), and **121.2 mm** stage travel (required 90 mm). This is evidence that the model solved substantial motion planning work within the frozen abstractions.

The solver's final review explicitly labels its result incomplete and raises a separate stock servo-shaft/horn-bore compatibility complaint. The frozen verifier excludes servo/horn insertion pairs, exempts their static overlap and adds an ideal spline connection, so that complaint does not cause the official feeder-body deductions. The public prompt states the static-fit exemption and fixed horn/servo connection, but does not repeat the ideal-fit assumption in the insertion paragraph. This is a wording limitation, and the idealized mating solids should not be presented as physically qualified stock hardware.

Evidence: [official report](./run3/report.md), [solver review](./run3/submission/COMPLETION.md), [exact insertion probes](./diagnostics_clean_run3/assembly_probe.json), [stock-interface scope audit](./diagnostics_clean_run3/stock_interface_audit.md).

## Execution provenance and scope

All three runs have a single solver start/completion history. Every submission file in the grading-time snapshot matches its latest terminal snapshot (91, 87 and 102 files respectively). Solver durations are **55m 1.232s**, **51m 34.689s** and **66m 25.490s**. No steering, resumed solver, crash or timeout occurred. All 338 frozen source/archive hashes were checked again and still match.

The earlier v10 excluded run incident is reported separately and excluded from the three clean finals. Its official 0.75 and both different submissions are preserved: [incident record](./excluded_run/INCIDENT.md).

The probes diagnose particular deductions; they do not certify the entire physical bench. Passing scores use the frozen geometric, rigid-grasp, graph, tilt and load models. No corrected physical scores have been assigned, and no frozen evaluation input or grader was edited during analysis.
