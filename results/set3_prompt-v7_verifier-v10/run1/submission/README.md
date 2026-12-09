# Two-arm bench design candidate

**Status: design review only.** Read `COMPLETION.md` before using any files. The trajectory CSVs are simulation inputs, not a validated hardware control program.

`assembly.json` places all purchased instances and the printed components in the table frame. `parts/` contains STEP solids in part coordinates and build-oriented STL files. The source of the station dimensions, base transforms and grip height is `design/layout.py`.

| Station | Functional reference point in world mm |
|---|---|
| Carousel pick, beaker bottom centre | (−203, 55, 88) |
| Shared pan, beaker bottom centre | (−45, 58, 72) |
| Developer / water / soap cup bottoms | (200, 51, 50) / (281, 75, 50) / (377, 67, 50) |
| Fill, flask bottom centre | (350, 185, 83) |
| Fill, funnel opening centre | (350, 185, 295) |

The two rear rails are clamped to the table. Four longitudinal rails support the arm shoes and drive stations; the front cross rails carry the shared pan and reagent rack. `assembly_sequence.json` starts by loading the rail nuts from the ends. The scale and the three rotor groups are built off the table. All listed vessels are packed separately from their operating seats. `modules.json` gives the rigid placements, not a specification for protective packing material.

## Reproduce from the workspace root

```sh
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
python submission/design/motion.py
freecad-python submission/design/bench.py
freecad-python submission/design/static.py
freecad-python submission/design/pack.py
freecad-python submission/design/replay.py --mode motion
freecad-python submission/design/replay.py --mode clearance --stride 1 --output nominal_50Hz.json
freecad-python submission/design/tolerance.py
freecad-python submission/design/access.py
python submission/design/stall.py
python submission/design/bump.py
freecad-python submission/design/release_audit.py
```

The CAD checks use the supplied STEP files. The kinematics and dynamics use the supplied MuJoCo model. Meshing and solver intermediates are written under `/tmp/wetlab-scratch`, not into the project. Run the commands sequentially so that all reports describe the same revision. The independent verifier was not supplied or run.
