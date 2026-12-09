# wetlab-bench-eval

A long-horizon mechanical-design eval: an agent designs a complete, carry-on-portable two-arm wet-lab bench, and a
verifier re-derives every number from the agent's geometry. It was built to find where a frontier coding agent
(Astra 6.2 at `xhigh` effort) still fails at integrated engineering work.

The task is based on my HackHarvard 2026 project, [wet-lab-bench](https://github.com/shaoming11/wet-lab-bench): two
SO-101 arms, a load-cell scale and a printed yeast auger that run an elephant-toothpaste demo. That design is the
reference answer. The solver never sees it.

## The task

The solver gets [`task/PROMPT.md`](task/PROMPT.md) and a parts library ([`task/library/`](task/library)): purchased
parts as STEP/STL, the SO-101 arm model, and the assembly tools (hex keys, nut drivers, pliers) as solids. It
must deliver:

- the full assembly, every printed part (STEP and printable STL), and every fastener with its receiver;
- an ordered assembly plan with subassemblies and insertion directions;
- 16 timed joint trajectories (8 process steps × 2 arms) at 50 Hz or more.

The design must be true to three claims:

1. **The arm paths run without interference**: no collisions or singularities, and every pour lands.
2. **A person can assemble it with hex keys and a nut driver**: every screw is reachable with a real L-key at the
   step where it goes in, every nut is held or reachable, and every part has a clear insertion path.
3. **It survives handling**: carry, bump, drop and servo-stall loads, with the stall case checked by solid FEA
   (Gmsh + CalculiX).

The prompt states requirements, data and conventions but **not the grader's methods**. Earlier prompts
([v4](prompt_history/PROMPT_v4_published.md)) published every check's method. Under those, the xhigh solver
reimplemented each check, iterated until all of them passed, and reached 1.0 on one run. Adding stricter published
checks (more stage travel, no pilot holes, FEA for the stall case) didn't change that. The rule from then on: leave
out a method if a professional engineer could still do the job properly without it.

## Scoring

Stage 0 is a gate. If it passes, the score is 0.25 × (S1 + S2 + S3 + S4). Each stage counts 1 only if every check in
it passes. The full list of checks is in section 6 of the prompt.

| Stage | What it checks |
|---|---|
| 0. Gate | Files load, library parts used as-is, site envelope and keep-out, packs into the bag, bill of materials, no static interference, trajectories well-formed and smooth (velocity, acceleration, jerk, singularity) |
| 1. Arm paths | Replays the trajectories on the SO-101 model: 3 mm clearance, keep-out, grasps, the four pours, joint torque, robustness to an arm base mounted 2 mm / 0.5° off, ≥ 90 mm stage travel |
| 2. Assembly | Sequence, fastener schedule, thread engagement, screw seating, 60° hex-key swing at the install step, nuts held or reachable, insertion paths |
| 3. Restraint | Every part held by screws or a declared locator and connected to the table; located parts stay put at 30° tilt; glassware declared for transport |
| 4. Loads | Joint slip under a 3 g set-down and carrying, 50 N bump on printed posts, servo stall through every printed drive part (graded with solid FEA) |

The reference design scores 1.0 twice, with identical reports.

## Results

All runs used Codex with `gpt-6.2-astra` at `xhigh`, with no steering or resuming. Each set below was run on a frozen
version of the prompt and verifier. **Scores from different sets should not be pooled.** After each of the first two
sets, an audit found grader or task defects, which led to a new version.

| Set | Prompt / verifier | Run scores | Mean | Notes |
|---|---|---|---:|---|
| [set 1](results/set1_prompt-v5_verifier-v6/RESULTS.md) | v5 / v6 | 0.50, 0.50, 0.00 | 0.333 | Later audit found library screw sockets that were too large, a pour-check fault and two conventions the prompt never stated |
| [set 2](results/set2_prompt-v7_verifier-v8/RESULTS.md) | v7 / v8 | 0.50, 0.25, 0.50 | 0.417 | Audit found a pour-measurement gap; run 1 regrades to 0.75 with the fix |
| [**set 3 (final)**](results/set3_prompt-v7_verifier-v10/RESULTS.md) | v7 / v10 | **0.75, 0.75, 0.50** | **0.667** | Clean frozen set; [full analysis](results/set3_prompt-v7_verifier-v10/ANALYSIS.md) |

On the final version, no run reached 1.0, and all three passed the motion and load stages. What failed was
assembly integration:

- **Run 1 (0.75):** two nuts can be neither held nor reached. Independent STEP probes confirm the nut-driver
  corridors are blocked.
- **Run 2 (0.75):** one part fails the restraint check, a locator declaration/proxy mismatch. Probing the actual
  clamp finds lateral restraint within 2 mm, so this does not prove the part falls out.
- **Run 3 (0.50):** two parts can't be inserted along their declared paths (confirmed by probe), and the feed screw
  has no qualifying fasteners or locator.

The assessment's target was a mean below 0.5. The final set did not meet it.

Earlier exploratory runs on development versions: medium effort scored 0, 0 and 1.0; xhigh scored 0.5, 1.0, 0.5 and
0.25. The full history and the draft report are in
[`results/set3_prompt-v7_verifier-v10/REPORT.md`](results/set3_prompt-v7_verifier-v10/REPORT.md).

## Layout

| Path | What it is |
|---|---|
| `task/PROMPT.md`, `task/library/` | What the solver gets (prompt v7 and its library) |
| `wetlab_verify/` | The verifier, byte-identical to the frozen v10 used for the final set |
| `tests/` | 19 known-good/known-bad miniature fixtures, perturbed-reference tests, and the reference self-test |
| `adapter/` | Converts the reference CAD into a submission and logs every gap it fills |
| `library_build/` | Builds `task/library/` from the reference bundle |
| `docker/solver/` | The solver's runtime image (FreeCAD, OCP, MuJoCo, Gmsh, CalculiX) |
| `docker/verifier/` | The verifier image |
| `CALIBRATION.md`, `calibration/` | What was measured on the reference, and every rule change with its reason |
| `HARDENING_PROPOSAL.md` | Hardening options weighed after the first medium-effort runs |
| `prompt_history/` | Earlier prompt versions: v4, which published every method, and the first outcome-only draft |
| `results/` | Per-set results, analyses, verifier reports, and the three graded final submissions |

## Running it

Python 3.11:

```bash
python3.11 -m venv .venv && .venv/bin/pip install -r requirements.txt
```

```bash
.venv/bin/python -m tests.fixtures
```

Grade a submission (here, final run 2):

```bash
.venv/bin/python -m wetlab_verify results/set3_prompt-v7_verifier-v10/run2/submission --library task/library --out work/run2 --cache work/meshcache
```

Check 4.3 needs Gmsh 4.8.4 and CalculiX 2.20. If they aren't installed, build `docker/solver` and point the grader
at it. Only those two tools then run in Docker:

```bash
docker build -t wetlab-runtime:dev docker/solver
```

```bash
export WETLAB_FEA_DOCKER=wetlab-runtime:dev WETLAB_FEA_TMP=/private/tmp/wetlab_fea
```

Or build and run the whole verifier in Docker:

```bash
docker build -f docker/verifier/Dockerfile -t wetlab-verify .
```

### Reference answer (not included)

`run_reference.sh`, `tests.selftest` and `tests.perturb_reference` need the reference design, which this repo
leaves out because it is the answer key. Put the reference bundle in `private/` (or set `WETLAB_REF_ROOT`) with
this layout:

```
private/reference/source/wetlab_cad_eval_reference/{library,reference_solution}/
private/private_reference/{snapshot.json,fastener_geometry.json}
```

Then `./run_reference.sh` fits the arm model, converts the reference and grades it. The reference scores 1.0.
It also rebuilds `task/library/`. The only change is the timestamps in the STEP headers, which `git checkout task/library` undoes.
