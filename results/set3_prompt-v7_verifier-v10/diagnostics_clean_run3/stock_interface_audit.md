# Clean v10 final run 3: stock interface and grading scope

Rollout: v10 run 3. This is a read-only audit. No source, submission, verifier, score or platform state was changed.

## Finding

The solver's stock shaft/horn complaint describes a literal CAD fit problem, but it is **not a graded insertion impossibility in the frozen verifier**. The verifier deliberately models the purchased servo/horn mating pair as an ideal library fit. This does not establish that the supplied solids physically mate or certify a real hardware interface.

The solver records a 3.00 mm output radius versus a 1.60 mm bore, with about 91.044 mm³ overlap at the seated pose. Its handoff correctly limits that claim to the furnished geometry, rather than real manufacturer compatibility: [COMPLETION.md](../run3/submission/COMPLETION.md#L39). Those measurements are solver evidence; this narrow audit did not repeat the shaft-section calculation.

## Exact grading behavior

- [stage0.py](../../../wetlab_verify/stage0.py#L23), lines 23–28, exempts the servo/horn category pair from static interference as a library fit.
- [stage2.py](../../../wetlab_verify/stage2.py#L324), lines 324–327, skips the same pair during insertion, before any overlap test. Therefore neither partial nor fully seated servo/horn overlap can create a 2.7 failure.
- For other pairs, [stage2.py](../../../wetlab_verify/stage2.py#L333), lines 333–339, subtracts the installed baseline common volume and grades only new insertion interference above 2 mm³.
- [stage3.py](../../../wetlab_verify/stage3.py#L84), lines 84–90, explicitly adds the ideal spline connection between touching horn and servo geometry.

These paths show an intentional scoring abstraction, not an accidental dependence on an impossible stock insertion.

## What the public contract says

The [public prompt](../../../task/PROMPT.md#L37) identifies purchased servos and a 25T aluminium horn. [Section 0.6](../../../task/PROMPT.md#L215) expressly exempts a horn on its servo spline from static overlap. [Section 3.1](../../../task/PROMPT.md#L262) states that the horn is fixed to its servo. The catalogue identifies the output spline axis, the horn category, and the horn's tapped bolt pattern: [library_manifest.json](../../../task/library/library_manifest.json#L5).

However, [section 2.7](../../../task/PROMPT.md#L255) says every part must reach its place without passing through earlier geometry; it does not explicitly repeat the ideal library-fit exemption. That wording leaves a clarity gap for an engineer seeking literal fabrication sign-off. It does **not** make the scoring check impossible, because the exemption is explicit in the actual insertion implementation. A report should disclose that the evaluation idealizes this mating interface rather than describing it as physically verified.

## Actual official deductions

The [official report](../run3/report.md) scores 0.50. Its insertion deductions name different pairs:

| Moving part or subassembly member | Blocker | Offset | Reported new interference |
| --- | --- | --- | --- |
| `feed_screw` | `feeder_body` | 10 mm | 106.9 mm³ |
| `mount:feed_motor`, member `feed_coupling` | `feeder_body` | 20 mm | 248.8 mm³ |

Neither pair is a stock servo/horn pair. The declared sequence first presents `feeder_body`, lowers the motor/hub assembly into it, then engages the feed screw along −X. See [assembly_sequence.json](../run3/submission/assembly_sequence.json). This narrow stock-interface audit has not independently recomputed these two common volumes; they are recorded grader findings.

The connectivity deduction names `feed_screw`: zero declared fasteners, no `located.csv` row, and membership in `moving`. The public rule requires at least two screws, one screw plus a locator/mechanism declaration, or a located-part declaration. Mechanism membership alone is insufficient under [stage3.py](../../../wetlab_verify/stage3.py#L130), lines 130–138. That is a declaration failure under the stated proxy; it does not by itself prove that no unmodeled physical retainer could hold the screw.

## Interpretation

The stock-fit allegation should be disclosed as a limitation of the supplied CAD and an incompletely explicit ideal mating assumption. It is not the source of this run's official insertion or connectivity deductions. Preserve the official score and distinguish those recorded findings from a physical build qualification. No claim is made that the completed physical design is safe, manufacturable or operational.
