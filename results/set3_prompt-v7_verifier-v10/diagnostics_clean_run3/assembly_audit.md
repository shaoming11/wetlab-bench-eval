# Clean final Run 3: assembly and retention audit

This is a targeted analysis of v10 run 3, using its terminal submission and official frozen-verifier report. No submission or evaluation source was changed, and no grade was recomputed. The separate stock shaft/horn interface finding is outside this audit.

## Two declared straight insertion paths are obstructed

The official check 2.7 reports two blockers, both against the submitted printed `feeder_body`. Exact OpenCascade Common calculations on the delivered STEP solids independently confirm them:

| Moving part | Declared insertion direction | Backoff from installed pose | Official new overlap | Exact STEP overlap |
| --- | --- | ---: | ---: | ---: |
| `feed_screw` | −X | +X, 10 mm | 106.9 mm³ | 107.43044 mm³ |
| `feed_coupling`, within `mount:feed_motor` | −Z, the default | +Z, 20 mm | 248.8 mm³ | 250.05836 mm³ |

Both exact installed overlaps are zero. The predecessor poses introduce new intersections far above the verifier's 2 mm³ allowance, so these are actual obstructions on the declared straight paths, rather than an intended final contact or a marginal tessellation result. Exact and meshed values differ slightly but agree on the outcome.

The sequence presents the empty body first, builds the motor/horn/coupling separately, lowers that sub-assembly into the body, then inserts the screw from the discharge end before adding the thrust cap. This ordering is visible in `submission/assembly_sequence.json` at lines 495, 562, 592 and 606, and in `source/feeder.py` lines 37–52. Its default downward motor-mount path is therefore checked against a body already present in the same `feeder` scope. The prompt explicitly requires every part and mounted sub-assembly to reach its place along its declared `insert_dir` without passing through earlier installed items (check 2.7).

The coupling is clear when seated but cannot pass vertically through the flared hopper overhang: the exact common solid at +Z 20 mm lies at body-local X ≈62.92–66.5 mm and Z ≈29.70–38 mm. The source fuses the widened hopper into the body at `source/feeder.py:22–28`; the coupling is formed at lines 40–44. Calling the saddle "open" does not establish clearance for the attached coupling above it.

The screw's axial predecessor position collides with the hopper throat region: exact common bounds at +X 10 mm are body-local X ≈73.96–118.08 mm, Y ≈−8.92–8.92 mm and Z ≈10–13.4 mm. The barrel bore is cut before the hopper is fused (`source/feeder.py:20–28`). A helical flight can occupy a clear final phase while intersecting that throat during a pure translation. A combined rotation/translation, different order or revised geometry might be possible; none is the submitted straight insertion path, and this audit does not test such alternatives.

The solver's own installation script screens L-key access, not every solid insertion path. Its handoff explicitly says "every insertion path [has] not been certified" (`COMPLETION.md:37`) and withholds release, so this is an unresolved verification item, not a false claim that all insertions passed.

## Check 3.1 is a missing hold declaration, not a disconnected graph

The official per-part row for `feed_screw` states:

- `fasteners: 0`
- `located: false`
- `mechanism_link: true`
- `connected_to_table: true`
- `passed: false`

The screw is the first moving instance of the auger mechanism. The checker consequently adds a joint edge from the feeder body to it (`wetlab_verify/stage3.py:110–115`). Thus the graph **does connect it to the table**.

It separately fails the explicit per-part holding rule: at least two screws; or one screw plus a locating row; or one screw plus membership in a mechanism's moving list; or a locating row. Zero screws and no `located.csv` row satisfy none of those alternatives (`stage3.py:130–138`; public prompt check 3.1). The submitted fastener schedule secures the coupling to the horn and the cap to the body, but never names the screw as clamped or received; `located.csv` has no screw row. Merely listing it as a moving mechanism link is insufficient under the stated rule.

The source describes a hex drive and a separately bolted thrust cap (`source/feeder.py:40–53`; `BUILD_NOTES.md:16`). These are potential physical restraints. This audit has not demonstrated that the installed screw is physically loose, nor that adding a declaration alone would establish adequate retention. The supported result is that the submission does not supply one of the required holding declarations, while its two declared insertion paths have independently reproduced physical obstructions.

Evidence: `assembly_probe.py` and `assembly_probe.json` in this directory; official `../run3/report.json`; terminal submission `../run3/submission/`.
