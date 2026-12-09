#!/usr/bin/env python3
"""Runtime primitives only: this neither grades nor supplies an wetlab design."""
import argparse
import importlib.metadata
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile


def run(args, cwd=None):
    result = subprocess.run(args, cwd=cwd, text=True, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, check=True, timeout=180)
    return result.stdout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    tools = ["node", "python", "freecad-python", "freecadcmd", "FreeCADCmd", "ccx", "gmsh", "getdp", "pdftotext", "useradd"]
    locations = {name: shutil.which(name) for name in tools}
    # useradd is a root administrative binary; validate its installed absolute path.
    locations["useradd"] = locations["useradd"] or ("/usr/sbin/useradd" if Path("/usr/sbin/useradd").is_file() else None)
    assert all(locations.values()), locations
    node = run(["node", "--version"]).strip()
    assert int(node.lstrip("v").split(".")[0]) >= 18, node
    distributions = ["numpy", "scipy", "sympy", "matplotlib", "mujoco", "trimesh", "meshio", "jsonschema"]
    for name in distributions:
        __import__(name)
    # geometry stack the grader also uses: OpenCascade (OCP), FCL collision, manifold booleans
    import OCP, fcl, manifold3d, networkx  # noqa: F401
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
    assert not BRepPrimAPI_MakeBox(1.0, 2.0, 3.0).Shape().IsNull()
    result = {"uid": os.getuid(), "node": node, "tools": locations,
              "python_packages": {name: importlib.metadata.version(name) for name in distributions},
              "smoke": {}}
    if args.smoke:
        assert os.getuid() != 0, "Run smoke as a non-root user"
        with tempfile.TemporaryDirectory(prefix="wetlab-tools-") as tmp:
            root = Path(tmp)
            script = root / "cad.py"
            script.write_text('''import json, math
from pathlib import Path
import FreeCAD as App
import Part
doc = App.newDocument("Primitive")
obj = doc.addObject("PartDesign::Body", "Body")
box = doc.addObject("PartDesign::AdditiveBox", "Box")
obj.addObject(box)
box.Length = 10
box.Width = 20
box.Height = 30
doc.recompute()
assert abs(box.Shape.Volume - 6000) < 1e-7
assert box.Shape.isValid() and box.Shape.isClosed()
doc.saveAs("primitive.FCStd")
App.closeDocument(doc.Name)
doc = App.openDocument("primitive.FCStd")
doc.recompute()
shape = doc.getObject("Box").Shape
assert abs(shape.Volume - 6000) < 1e-7
Part.export([doc.getObject("Box")], "primitive.step")
reloaded = Part.Shape()
reloaded.read("primitive.step")
assert reloaded.isValid() and abs(reloaded.Volume - 6000) < 1e-5
Path("cad-result.json").write_text(json.dumps({"FreeCAD": App.Version(), "OCC": Part.OCC_VERSION, "volume_mm3": shape.Volume}))
''')
            run(["freecad-python", str(script)], cwd=root)
            result["smoke"]["cad"] = json.loads((root / "cad-result.json").read_text())
            # A supported C3D8 cube exercises actual structural solving and output generation.
            (root / "cube.inp").write_text('''*HEADING
runtime cube
*NODE,NSET=NALL
1,0,0,0
2,1,0,0
3,1,1,0
4,0,1,0
5,0,0,1
6,1,0,1
7,1,1,1
8,0,1,1
*ELEMENT,TYPE=C3D8,ELSET=EALL
1,1,2,3,4,5,6,7,8
*NSET,NSET=FIX
1,4,5,8
*NSET,NSET=PULL
2,3,6,7
*MATERIAL,NAME=ELASTIC
*ELASTIC
1000,0.3
*SOLID SECTION,ELSET=EALL,MATERIAL=ELASTIC
*BOUNDARY
FIX,1,3
*STEP
*STATIC
*CLOAD
PULL,1,0.25
*NODE FILE
U
*NODE PRINT,NSET=PULL
U
*END STEP
''')
            ccx = run(["ccx", "-i", "cube"], cwd=root)
            assert "Job finished" in ccx, ccx[-3000:]
            data = (root / "cube.dat").read_text()
            rows = [line.split() for line in data.splitlines() if line.strip() and line.split()[0] in {"2", "3", "6", "7"}]
            assert len(rows) == 4 and all(0 < float(row[1]) < 0.01 for row in rows), data
            result["smoke"]["calculix"] = {"status": "PASS", "mean_displacement_mm": sum(float(row[1]) for row in rows) / 4}
            (root / "cube.geo").write_text('SetFactory("OpenCASCADE"); Box(1)={0,0,0,1,1,1}; Mesh.MeshSizeMax=0.5; Mesh.MeshSizeMin=0.5;')
            run(["gmsh", "-3", "cube.geo", "-format", "msh2", "-o", "cube.msh", "-nt", "2"], cwd=root)
            import meshio
            mesh = meshio.read(root / "cube.msh")
            assert any(c.type == "tetra" and len(c.data) > 0 for c in mesh.cells)
            result["smoke"]["gmsh"] = {"status": "PASS", "nodes": len(mesh.points)}
            result["smoke"]["getdp"] = {"status": "PASS", "version": run(["getdp", "-version"]).strip()}
            import mujoco
            model = mujoco.MjModel.from_xml_string('<mujoco><worldbody><body pos="0 0 1"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body></worldbody></mujoco>')
            state = mujoco.MjData(model)
            before = float(state.qpos[2])
            for _ in range(100):
                mujoco.mj_step(model, state)
            assert math.isfinite(float(state.qpos[2])) and state.qpos[2] < before
            result["smoke"]["mujoco"] = {"status": "PASS", "steps": 100, "z_m": float(state.qpos[2])}
    encoded = json.dumps(result, indent=2, sort_keys=True) + "\n"
    if args.output:
        args.output.write_text(encoded)
    print(encoded, end="")


if __name__ == "__main__":
    main()
