"""Read-only reproduction of run 3's drawer/stop static interference."""
from pathlib import Path
import json, sys, os, tempfile
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
PIPE = ROOT / "resources/pipeline"
SUB = PIPE / "work/rollouts/run3/workspace/submission"
OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(PIPE))
from wetlab_verify import geom
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.gp import gp_Trsf
from OCP.TopAbs import TopAbs_SOLID, TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Compound

asm = json.loads((SUB / "assembly.json").read_text())
instances = {i["id"]: i for i in asm["instances"]}
shapes = {}
meshes = {}
for name in ("box_slide", "end_gate"):
    inst = instances[name]
    path = SUB / "parts" / (inst["part"] + ".step")
    shape = geom.read_step(path)
    matrix = np.asarray(inst["transform"])
    tr = gp_Trsf()
    tr.SetValues(*matrix[:3].ravel())
    shapes[name] = BRepBuilderAPI_Transform(shape, tr, True).Shape()
    meshes[name] = geom.transformed(geom.load_mesh_cached(path), matrix)

common = BRepAlgoAPI_Common(shapes["box_slide"], shapes["end_gate"]).Shape()
def props(shape):
    vol, area = GProp_GProps(), GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, vol)
    BRepGProp.SurfaceProperties_s(shape, area)
    return {"volume_mm3": vol.Mass(), "area_mm2": area.Mass(),
            "thickness_mm": 2 * vol.Mass() / area.Mass() if area.Mass() else 0}

solids = []
ex = TopExp_Explorer(common, TopAbs_SOLID)
while ex.More():
    solids.append(props(ex.Current()))
    ex.Next()
v, a = geom.intersection(meshes["box_slide"], meshes["end_gate"])
report = {
    "whole_OCP_common_including_lower_dimensional_contacts": props(common),
    "OCP_solid_components_only": solids,
    "verifier_mesh_boolean": {"volume_mm3": v, "area_mm2": a, "thickness_mm": 2*v/a},
    "world_part_bounds_mm": {k: m.bounds.tolist() for k,m in meshes.items()},
    "analytic_solid_overlap": {"dimensions_mm": [2.5, 82, 0.4], "volume_mm3": 82,
                                "area_mm2": 477.6, "thickness_mm": 164/477.6},
}
# Invoke the solver's exact helper against the same final geometry without
# calling its report-writing run(). Keep its name-based mesh cache here.
(OUT / "tmp").mkdir(exist_ok=True)
os.environ["TMPDIR"] = str(OUT / "tmp")
tempfile.tempdir = str(OUT / "tmp")
sys.path.insert(0, str(SUB / "source"))
import static_audit as own
own_bounds = {k: own.world_mesh(k).bounds for k in ("box_slide", "end_gate")}
overlap = np.minimum(own_bounds["box_slide"][1], own_bounds["end_gate"][1]) - np.maximum(own_bounds["box_slide"][0], own_bounds["end_gate"][0])
ov, oa = own.common(*[own.placed(own.brep(own.parts[k]), own.matrix[k]) for k in ("box_slide", "end_gate")])
skip = {frozenset([r["id"], r["receiver"]]) for r in own.screws}
types = {own.manifest.get(own.parts[k], {}).get("category") for k in ("box_slide", "end_gate")}
report["solver_exact_helper_current_final_geometry"] = {
    "volume_mm3": ov, "area_mm2": oa, "thickness_mm": 2*ov/oa,
    "aabb_overlap_mm": overlap.tolist(),
    "aabb_prefilter_skips": bool(min(overlap)<.001 or np.prod(overlap)<1),
    "category_exempt": bool("labware" in types or types in [{"servo","horn"},{"rail","t-nut"},{"rail","tnut"}]),
    "fastener_receiver_exempt": frozenset(("box_slide", "end_gate")) in skip,
    "would_flag": bool(ov > 1 and 2*ov/oa > .3),
}
(OUT / "overlap_probe.json").write_text(json.dumps(report, indent=2))
print(json.dumps(report, indent=2))
