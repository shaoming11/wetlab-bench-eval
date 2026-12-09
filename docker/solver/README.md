# Solver runtime image

Tools only: no prompt, no library, no grading assets. Debian bookworm (digest and package snapshot pinned), Node.js 18,
FreeCAD (use `freecad-python script.py`), CalculiX, Gmsh, and a Python venv on PATH (`python`) with numpy, scipy,
mujoco, trimesh, OpenCascade (`OCP`), python-fcl, manifold3d and networkx at the versions the grader uses.
`wetlab-env-check --smoke` runs the installation checks as a non-root user. The final runs had 8 shared CPUs and 16 GiB.

```bash
docker build -t wetlab-runtime:dev docker/solver
```
