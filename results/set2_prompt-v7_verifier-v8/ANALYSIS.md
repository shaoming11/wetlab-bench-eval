# Revised evaluation acceptance status

**Not ready for submission.** Three final executions completed, but post-run audit found a verifier coverage defect in Run 1. The official scores remain 0.50, 0.25, 0.50, mean 0.416667; this raw mean is not clean capability evidence.

## Confirmed strengths

Reference scores 1.0 on repeated identical checks. Published build validation passed 19 fixtures and expected negative cases. Runs 2 and 3 have independently reproduced real motion and assembly mistakes; see [their audit](./ANALYSIS_RUN2_RUN3.md). Run 2's disconnected pan/strap graph is a missing connection declaration, with the physical-clamp limitation documented.

## Run 1 coverage defect

The submitted [motion.py](./run1/submission/design/motion.py#L44) aims the lip toward the target while tipping through 0, 25, 50, 75, 95 and 112 degrees, but declares pour_start only after reaching 95 degrees. All four declared windows therefore lie above 80 degrees.

Frozen verifier v8's lip_is_measured only accepts 1–80 degrees. Replay requires a nonempty measured minimum to pass a pour. Thus these windows get lip_margin_mm=None regardless of whether their actual lip is on target. The public process format and requirement1.4 do not prescribe a start angle or a mandatory sample in that band.

All 50 official robustness cases have **zero contacts** and **no measured lip margin**. Their 0/50 outcome cannot be described as a measured collision or spill. This differs from Runs2/3, whose failed robustness cases contain actual contacts.

The solver's own final review separately identifies a genuine grasp-tolerance gap, but that is not what the current 1.6 grade measures. It does not cure an unsupported pour rejection.

Independent probes reproduced the submitted state transforms and measured 90 samples in each declared window. All actual targets exist, tilts are 95–112 degrees, and minimum lip margins are **26.834, 49.920, 27.688 and 49.920 mm** for s3/s4/s6/s7. Every window is physically on target under this geometric lip test, yet every sample is excluded by the grader's angle band. See [probe results](./diagnostics_run1/pour_window_probe.json) and [script](./diagnostics_run1/pour_window_probe.py). This establishes a false rejection of these declared windows; it is not a full physical pour or robustness certification.

## Consequence

Evaluation validation is reopened. Final executions remain complete and their official grades unchanged. No frozen task, prompt, library, verifier, problem or scenario was edited. A verifier change would create a new evaluation version requiring validation, a new freeze, and three new independent final runs. No fix or new rollout has been launched.

The final participant report and submission remain pending.
