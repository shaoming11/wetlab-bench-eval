# Frozen wet-lab bench final evaluation

Frozen on 2026-12-08 19:05:52 UTC. Three new independent final runs use Codex with gpt-6.2-astra at xhigh, with the pinned verifier attached. No solver steering or resumption.

The pre-freeze rollout calibration run C6 (xhigh) scored 0.50 and is calibration only. It is excluded from the final mean.

Validation: reference scores 1.0 twice with identical reports; 19 good/bad fixtures and six full negative cases pass build-time expectations.

Caveats: prompt v5 omits exact methods and some internal tolerances. Check 3.1 rejecting an arm locating reference does not alone establish physical looseness. Four-hour timeout and attached grader are retained from calibration; a timeout counts as a setup incident, not a model mistake.

| Final run | Rollout | Status | Score | Solver runtime |
| --- | --- | --- | --- | --- |
| 1 | [v6 run 1](./run1/report.md) | completed | 0.50 | 1h 6m 44s |
| 2 | [v6 run 2](./run2/report.md) | completed | 0.50 | 0h 58m 29s |
| 3 | [v6 run 3](./run3/report.md) | completed | 0.00 | 1h 6m 59s |

Mean score: **0.333333**, below 0.5. All three execution statuses and attached verifier statuses are completed. No crash, timeout, resumption or solver steering.

| Run | Gate | Stage 1 arm paths | Stage 2 assembly | Stage 3 retention | Stage 4 loads |
| --- | --- | --- | --- | --- | --- |
| 1 | PASS | FAIL | PASS | FAIL | PASS |
| 2 | PASS | FAIL | PASS | FAIL | PASS |
| 3 | FAIL | PASS | PASS | FAIL | PASS |

## Run 1: verifier findings

| Check | Measured | Threshold | Detail |
| --- | --- | --- | --- |
| 1.4 | -4.1 mm min lip margin | 0.0 | s4 P1->funnel: lip margin -4.1 mm, tilt 115.0 deg; s7 P2->funnel: lip margin -4.1 mm, tilt 115.0 deg |
| 1.6 | 0 replays | 40 |  |
| 3.1 | 1 free parts | 0 | neck_crown |
| 3.2 | 2 parts | 0 | feed_end: tilted gravity has a component along the lift-out direction; feed_screw: tilted gravity has a component along the lift-out direction |

## Run 2: verifier findings

| Check | Measured | Threshold | Detail |
| --- | --- | --- | --- |
| 1.1 | 0.0 mm | 3.0 | tightest: pourer:gripper x developer at ('s6', 2.64); contact samples: 288 |
| 1.4 | -11.8 mm min lip margin | 0.0 | s3 developer->P1: lip margin -11.8 mm, tilt 126.0 deg |
| 1.6 | 0 replays | 40 |  |
| 3.1 | 2 free parts | 0 | located.csv: unknown part 'pourer_load_pad' or locating part 'arm:pourer'; located.csv: unknown part 'transfer_load_pad' or locating part 'arm:transfer'; pourer_load_pad; transfer_load_pad |
| 3.2 | 2 parts | 0 | auger_flight: tilted gravity has a component along the lift-out direction; auger_motor: tilted gravity has a component along the lift-out direction |

## Run 3: verifier findings

| Check | Measured | Threshold | Detail |
| --- | --- | --- | --- |
| 0.6 | 0.343 mm | 0.3 | box_slide x end_gate: overlap 82.0 mm3, mean thickness 0.34 mm |
| 3.1 | 6 free parts | 0 | located.csv: unknown part 'transfer_seat0' or locating part 'arm:transfer'; located.csv: unknown part 'transfer_seat1' or locating part 'arm:transfer'; located.csv: unknown part 'transfer_seat2' or locating part 'arm:transfer'; located.csv: unknown part 'pourer_seat0' or locating part 'arm:pourer'; located.csv: unknown part 'pourer_seat1' or locating part 'arm:pourer'; pourer_seat0; pourer_seat1; pourer_seat2; transfer_seat0; transfer_seat1; transfer_seat2 |
| 3.2 | 2 parts | 0 | auger_servo: not restrained sideways by the locating feature within 2 mm; electronics: tilted gravity has a component along the lift-out direction |

These are the frozen verifier results. The arm locating-reference rejection in runs 2 and 3 remains an interface caveat. Each also has independent retention findings; run 3 scores zero because gate 0.6 measures 0.343 mm mean interference thickness against 0.3 mm, with 82 mm³ overlap. The three-run mean is descriptive and does not establish a universal model mistake rate.

Additional interpretation caveats: run 1 locates neck_crown on the glass flask, which the connection graph excludes. Runs 2 and 3 reject arm:* locating references. The tilt routine also checks the declared lift-out direction for located parts even when fasteners may constrain them. These are verifier findings requiring physical review before attributing them to engineering capability. Frozen scores and raw reports are preserved.

Post-run diagnosis: [ANALYSIS.md](./ANALYSIS.md) supersedes the preliminary physical interpretation above. It independently confirms pour-metric and retention-model artifacts plus supplied screw/tool inconsistencies, alongside real Run 2 collision and Run 3 final-edit interference. Evaluation validation has been reopened; final executions and official scores remain preserved.
