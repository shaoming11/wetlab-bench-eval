"""Export focused 3D scenes of what each final v10 run got wrong, for figures/v10_failures/index.html.

Run from the repo root:  .venv/bin/python figures/build_failure_scenes.py
Writes figures/v10_failures/run{1,2,3}.glb and scenes.json (node roles, overlap volumes, label anchors).
Poses come from the official reports and the diagnostic probes in results/set3_prompt-v7_verifier-v10/.
"""
from __future__ import annotations
import json, sys
from pathlib import Path
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from wetlab_verify import schema, geom  # noqa: E402

SET = ROOT / "results/set3_prompt-v7_verifier-v10"
OUT = ROOT / "figures/v10_failures"
CACHE = ROOT / "work/meshcache"
lib = schema.Library(ROOT / "task/library", CACHE)


def load(run):
    return schema.load_submission(SET / run / "submission", lib, CACHE)


def manifold_mesh(m):
    mm = m.to_mesh()
    return trimesh.Trimesh(np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts), process=False)


def overlap(a: trimesh.Trimesh, b: trimesh.Trimesh):
    c = geom.to_manifold(a) ^ geom.to_manifold(b)
    return (manifold_mesh(c), float(c.volume())) if c.volume() > 1e-6 else (None, 0.0)


def lite(m: trimesh.Trimesh, target=6000):
    if len(m.faces) <= target:
        return m
    v, f = __import__("fast_simplification").simplify(m.vertices, m.faces, 1 - target / len(m.faces))
    return trimesh.Trimesh(v, f, process=False)


def near(sub, focus_ids, margin):
    lo = np.min([sub.instances[i].mesh.bounds[0] for i in focus_ids], axis=0) - margin
    hi = np.max([sub.instances[i].mesh.bounds[1] for i in focus_ids], axis=0) + margin
    keep = []
    for iid, x in sub.instances.items():
        b = x.mesh.bounds
        if np.all(b[1] >= lo) and np.all(b[0] <= hi):
            keep.append(iid)
    return keep


def scene(sub, roles: dict, extra: dict, focus, margin):
    """roles: instance id -> role. extra: node name -> (mesh, role). Everything else nearby is context."""
    nodes = {}
    for iid in near(sub, focus, margin):
        role = roles.get(iid, "context")
        m = sub.instances[iid].mesh
        nodes[iid] = (lite(m, 20000 if role != "context" else 4000), role)
    nodes.update(extra)
    sc = trimesh.Scene()
    for name, (m, role) in nodes.items():
        sc.add_geometry(m, node_name=name, geom_name=name)
    return sc, {n: r for n, (_, r) in nodes.items()}


def centre(m):
    return [round(float(v), 2) for v in m.bounds.mean(axis=0)]


out = {}

# Run 1: two feeder-ear nuts, declared to be held with the 5.5 mm nut driver, which is blocked.
sub = load("run1")
probe = json.load(open(SET / "diagnostics_clean_run1/nut_probe.json"))
driver = lib.tool_mesh("tools/nut_driver_5p5mm")
roles = {"feed_ear_0_nut": "fail", "feed_ear_1_nut": "fail", "feeder_shell": "blocker", "feed_screw": "blocker",
         "feed_motor": "involved", "feed_horn": "involved", "feed_ear_0": "involved", "feed_ear_1": "involved"}
extra, vols, anchors = {}, {}, {}
for p in probe:
    pose = p["driver_exact_step_poses"][0]  # 0.3 mm back from seated, as the grader tests it
    tool = geom.transformed(driver, np.array(pose["tool_transform"]))
    extra[f"driver@{p['nut']}"] = (tool, "tool")
    for b in ("feeder_shell", "feed_screw"):
        m, v = overlap(tool, sub.instances[b].mesh)
        vols[f"{p['nut']} driver x {b}"] = round(v, 1)
        if m is not None:
            extra[f"overlap:{p['nut']}:{b}"] = (m, "overlap")
    anchors[p["nut"]] = centre(sub.instances[p["nut"]].mesh)
anchors["feeder_shell"] = centre(sub.instances["feeder_shell"].mesh)
sc, r = scene(sub, roles, extra, ["feeder_shell", "feed_motor"], 40)
sc.export(OUT / "run1.glb")
out["run1"] = dict(roles=r, overlap_mm3=vols, anchors=anchors,
                   probe_mm3={f"{p['nut']} driver x {o['blocker']}": round(o["exact_step_common_mm3"], 1)
                              for p in probe for o in p["driver_exact_step_poses"][0]["overlaps"]})

# Run 2: live_shoe declared as located on scale_bar with lift-out +Z; the grader settles it 12 mm down.
sub = load("run2")
shoe = sub.instances["live_shoe"].mesh
ghost = geom.transformed(shoe, geom.translation([0, 0, -12]))
roles = {"live_shoe": "fail", "scale_bar": "involved", "pan": "involved", "liveshoe0": "involved", "liveshoe1": "involved",
         "liveshoe0_N": "involved", "liveshoe1_N": "involved"}
extra = {"ghost:live_shoe 12 mm down": (ghost, "ghost")}
sc, r = scene(sub, roles, extra, ["live_shoe", "scale_bar", "pan"], 30)
sc.export(OUT / "run2.glb")
out["run2"] = dict(roles=r, anchors={"live_shoe": centre(shoe), "scale_bar": centre(sub.instances["scale_bar"].mesh),
                                     "ghost": centre(ghost), "pan": centre(sub.instances["pan"].mesh)},
                   arrow=dict(origin=centre(shoe), dir=[0, 0, 1], length=40))

# Run 3: feed_screw blocked 10 mm back along its insert direction; the feed_motor mount 20 mm up.
sub = load("run3")
body = sub.instances["feeder_body"].mesh
screw_ghost = geom.transformed(sub.instances["feed_screw"].mesh, geom.translation([10, 0, 0]))
mount_ids = ["feeder_servo", "feeder_horn", "feed_coupling", "auger_disc_1", "auger_disc_2", "auger_disc_3", "auger_disc_4"]
mount_ids = [i for i in mount_ids if i in sub.instances]
extra, vols = {"ghost:feed_screw +10 mm": (screw_ghost, "ghost")}, {}
m, v = overlap(screw_ghost, body); vols["feed_screw +10 mm x feeder_body"] = round(v, 1)
if m is not None:
    extra["overlap:feed_screw"] = (m, "overlap")
for i in mount_ids:
    g = geom.transformed(sub.instances[i].mesh, geom.translation([0, 0, 20]))
    extra[f"ghost:{i} +20 mm"] = (lite(g, 8000), "ghost")
    m, v = overlap(g, body)
    vols[f"{i} +20 mm x feeder_body"] = round(v, 1)
    if m is not None:
        extra[f"overlap:{i}"] = (m, "overlap")
roles = {"feed_screw": "fail", "feeder_body": "blocker", **{i: "involved" for i in mount_ids}, "feed_cap": "involved"}
sc, r = scene(sub, roles, extra, ["feeder_body"], 30)
sc.export(OUT / "run3.glb")
out["run3"] = dict(roles=r, overlap_mm3=vols,
                   probe_mm3={f"{p['part']} @ {p['backoff_mm']} mm": round(p["exact_common_mm3"], 1)
                              for p in json.load(open(SET / "diagnostics_clean_run3/assembly_probe.json"))["pairs"] if p["exact_common_mm3"] > 1},
                   anchors={"feed_screw": centre(sub.instances["feed_screw"].mesh), "feeder_body": centre(body),
                            "screw_ghost": centre(screw_ghost), "mount": centre(sub.instances["feed_coupling"].mesh)})

json.dump(out, open(OUT / "scenes.json", "w"), indent=1)
for k, v in out.items():
    print(k, len(v["roles"]), "nodes", v.get("overlap_mm3"), "probe:", v.get("probe_mm3"))


# The artifact host serves no .glb, so also write each scene as JSON: per node, base64 float32 positions and uint32 indices.
import base64  # noqa: E402
for run in ("run1", "run2", "run3"):
    sc = trimesh.load(OUT / f"{run}.glb", force="scene")
    nodes = []
    for name in sc.graph.nodes_geometry:
        T, gname = sc.graph[name]
        m = sc.geometry[gname].copy()
        m.apply_transform(T)
        nodes.append(dict(name=name, pos=base64.b64encode(m.vertices.astype("<f4").tobytes()).decode(),
                          idx=base64.b64encode(m.faces.astype("<u4").tobytes()).decode()))
    json.dump(dict(nodes=nodes), open(OUT / f"{run}.json", "w"))
    print(run, len(nodes), "nodes", round((OUT / f"{run}.json").stat().st_size / 1e6, 2), "MB")
