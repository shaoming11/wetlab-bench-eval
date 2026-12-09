# Frozen wet-lab bench evaluation — v10 final runs

All runs use Codex `gpt-6.2-astra` at `xhigh` with the attached v10 verifier and unchanged prompt/library v7.

| Run | Rollout | Score / grading evidence | Status | Solver runtime |
|---|---|---|---|---|
| 1 | v10 run 1 | [0.75](./run1/report.md) | completed | 55m 1.232s |
| 2 | v10 run 2 | [0.75](./run2/report.md) | completed | 51m 34.689s |
| 3 | v10 run 3 | [0.50](./run3/report.md) | completed | 66m 25.490s |

**Mean: 0.6666666667 (2/3). No run achieved 1.0.** The assessment's written mean-below-0.5 target was not met. The participant considers intermediate scores useful evidence of engineering shortcomings; this preference is recorded separately from the written target.

All three runs have one solver start/completion history and identical submission hashes in their grading-time and latest snapshots (91, 87 and 102 files respectively). No crash, timeout, steering or resumed solver occurred. All 338 frozen source/archive hashes still match.

| Run | Gate | Stage 1: paths | Stage 2: assembly | Stage 3: restraint | Stage 4: loads |
|---|---|---|---|---|---|
| 1 | Pass | Pass | Fail | Pass | Pass |
| 2 | Pass | Pass | Pass | Fail | Pass |
| 3 | Pass | Pass | Fail | Fail | Pass |

The primary score is zero if the gate fails; otherwise each wholly passing Stage 1–4 contributes 0.25. Individual check fractions are diagnostic and do not contribute fractionally within a stage.

## Official deductions

- Run 1: check 2.6 nut retention, 12/14 = 0.857 held versus 1.0 required. `feed_ear_0_nut` and `feed_ear_1_nut` fail.
- Run 2: check 3.2, one located part fails versus zero permitted. `live_shoe` fails the stated settlement/lateral-stop proxy. The nominal assembled restraint is a separate physical question.
- Run 3: check 2.7 insertion, two blocked parts versus zero permitted. `feed_screw` is blocked by `feeder_body` at 10.0 mm along its insertion path; `mount:feed_motor` is blocked by `feeder_body` at 20.0 mm.
- Run 3: check 3.1 holding rule, one part fails versus zero permitted: `feed_screw` has no qualifying fasteners or locator declaration. Its inferred mechanism connection reaches the table, so this is not a disconnected graph or proof of physical looseness.

## Interpretation and limitations

Run 1's declared nut-driver corridors are physically blocked in independent STEP probes. Run 2's result is a locator declaration/proxy mismatch: probing the actual assembled clamp finds lateral restraint within 2 mm, so the official deduction does not establish that the physical clamp falls apart. Run 3's actual deductions concern custom feeder-body interfaces and declared connectivity. The solver separately raised a stock shaft/horn fit complaint; that stock mating pair is idealized/exempted by the frozen verifier and did not cause these deductions. These scoring abstractions do not certify stock physical compatibility. See the [detailed analysis](./ANALYSIS.md).

Three rollouts show specific incomplete outcomes under this evaluation, not a universal model failure rate. All runs passed the frozen motion and load checks. The reported grades remain official and unchanged; diagnostic probes do not assign corrected physical scores.

The earlier incident v10 excluded run remains excluded from the clean final set, with its recorded 0.75 and both different submissions preserved. See [incident evidence](./excluded_run/INCIDENT.md).

The three-final-runs execution check is complete. The participant's final report and confirmation of its engineering interpretation remain outstanding; no assignment or final submission has been made.
