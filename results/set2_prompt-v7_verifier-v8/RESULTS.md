# Revised wet-lab bench final results

Frozen 2026-12-09 01:14:34 UTC: prompt/library v7 and verifier v8.

All three independent unassisted Codex Astra 6.2 xhigh solver+grader runs completed without a crash or timeout. **Official mean: 0.416667.** [Post-run diagnosis](./ANALYSIS.md) confirms a Run 1 pour-measurement coverage defect. Validation is reopened; the raw mean is not clean capability evidence. Official scores remain unchanged.

| Run | Rollout | Score | Gate | S1 | S2 | S3 | S4 | Solver runtime |
|---|---|---|---|---|---|---|---|---|
| 1 | v8 run 1 | 0.5 | pass | fail | fail | pass | pass | 38m 51.253s |
| 2 | v8 run 2 | 0.25 | pass | fail | fail | fail | pass | 37m 31.897s |
| 3 | v8 run 3 | 0.5 | pass | fail | fail | pass | pass | 33m 0.151s |

[Run 2/3 diagnosis](./ANALYSIS_RUN2_RUN3.md). All failures below are official verifier findings, separate from diagnosis.

## Run 1

[Full report](./run1/report.md)

| Check | Measurement | Threshold | Detail |
|---|---|---|---|
| 1.4 Pours: the lip stays over the target opening for the whole pour | None mm min lip margin | 0.0 | s3 developer->P1: lip margin None mm, tilt 112.0 deg; s4 P1->funnel: lip margin None mm, tilt 112.0 deg; s6 warm_water->P2: lip margin None mm, tilt 112.0 deg; s7 P2->funnel: lip margin None mm, tilt 112.0 deg |
| 1.6 Robustness: 50 replays with perturbed arm bases, no contact and pours on target | 0 replays | 40 |  |
| 2.7 Every part reaches its place along its insertion direction | 2 blocked parts | 0 | auger_screw (by auger_bed at 2.0 mm), mount:loaded_auger_coupler (by auger_bed at 10.0 mm) |

## Run 2

[Full report](./run2/report.md)

| Check | Measurement | Threshold | Detail |
|---|---|---|---|
| 1.1 Minimum clearance of arms and held glassware (to the bench and between the arms) | 0.27 mm | 3.0 | tightest: pourer:moving_jaw_so101_v1 x developer at ('s6', 5.3); contact samples: 0 |
| 1.6 Robustness: 50 replays with perturbed arm bases, no contact and pours on target | 29 replays | 40 |  |
| 2.7 Every part reaches its place along its insertion direction | 1 blocked parts | 0 | sense_strap (by scale_foot at 5.0 mm) |
| 3.1 No free motion: every part has 2 fasteners, or 1 fastener plus a locating feature, or is located; nothing floats | 2 free parts | 0 | pan; sense_strap |

## Run 3

[Full report](./run3/report.md)

| Check | Measurement | Threshold | Detail |
|---|---|---|---|
| 1.1 Minimum clearance of arms and held glassware (to the bench and between the arms) | 0.0 mm | 3.0 | tightest: pourer:gripper x developer_cup at ('s6', 3.98); contact samples: 142 |
| 1.6 Robustness: 50 replays with perturbed arm bases, no contact and pours on target | 0 replays | 40 |  |
| 2.3 Thread engagement | -0.1 mm min margin | 0.0 | 2 of 44 fail: pourer_foot0, pourer_foot1 |
| 2.5 Hex-key access at the installation step (real L-key, swing and withdrawal) | 0.0 deg min swing | 60.0 | 7 of 44 fail: auger_hub0, auger_hub1, auger_hub2, auger_hub3, scale1, scale2, stage2 |
| 2.7 Every part reaches its place along its insertion direction | 3 blocked parts | 0 | auger_rotor (by auger_head at 2.0 mm), auger_servo (by auger_head at 1.0 mm), mount:upright (by carousel_deck at 40.0 mm) |
