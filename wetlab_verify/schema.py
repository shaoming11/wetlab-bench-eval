"""Submission loading.  A malformed submission raises SubmissionError (graded as a failed gate);
a broken verifier asset raises anything else (a verifier error, never a grade)."""
from __future__ import annotations
import csv, json
from dataclasses import dataclass, field
from pathlib import Path
import numpy as np
import trimesh
from . import geom

TABLE_X = (-914.5, 914.5)
TABLE_Y = (-381.0, 381.0)
TABLE_THICK = 45.0
KEEPOUT_FRONT = 80.0          # mm from the front edge (Y = -381)
ARM_NAMES = ("pourer", "transfer")
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
STEPS = tuple(f"s{i}" for i in range(1, 9))


class SubmissionError(Exception):
    """The submission violates the published format."""


@dataclass
class Instance:
    id: str
    part: str                     # library key or printed-part id
    T: np.ndarray                 # world_from_part
    category: str                 # manifest category, or 'printed', or 'arm'
    info: dict                    # manifest entry or printed-part record
    mesh: trimesh.Trimesh         # in WORLD coordinates
    local_mesh: trimesh.Trimesh   # in part coordinates
    _bvh: object = None
    _obj: object = None

    @property
    def bounds(self):
        return self.mesh.bounds

    @property
    def obj(self):
        if self._obj is None:
            self._bvh = geom.fcl_bvh(self.mesh)
            self._obj = geom.fcl_obj(self._bvh)
        return self._obj

    @property
    def is_fastener(self):
        return self.category in ("screw", "nut", "tnut", "insert")


class Library:
    def __init__(self, root: Path, cache: Path | None = None):
        self.root = Path(root)
        self.cache = Path(cache) if cache else None
        man = json.load(open(self.root / "library_manifest.json"))
        self.parts = man["parts"]
        self.tools = json.load(open(self.root / "tools/tools.json"))["tools"]

    def mesh(self, key) -> trimesh.Trimesh:
        e = self.parts[key]
        f = [x for x in e["files"] if x.endswith(".step")] or e["files"]
        return geom.load_mesh_cached(self.root / f[0], self.cache)

    def tool_mesh(self, key) -> trimesh.Trimesh:
        return geom.load_mesh_cached(self.root / self.tools[key]["files"][0], self.cache)


@dataclass
class Submission:
    root: Path
    lib: Library
    assembly: dict
    instances: dict = field(default_factory=dict)       # id -> Instance (bench parts only)
    printed: dict = field(default_factory=dict)         # part id -> record
    fasteners: list = field(default_factory=list)       # rows of fasteners.csv
    located: list = field(default_factory=list)
    sequence: dict | None = None
    modules: dict | None = None
    process: dict | None = None
    problems: list = field(default_factory=list)        # format problems found while loading


def _read_json(path: Path, problems, required=True):
    if not path.exists():
        if required:
            problems.append(f"missing file {path.name}")
        return None
    try:
        return json.load(open(path))
    except Exception as e:
        problems.append(f"{path.name} is not valid JSON: {e}")
        return None


def _read_csv(path: Path, columns, problems, required=True):
    if not path.exists():
        if required:
            problems.append(f"missing file {path.name}")
        return []
    with open(path, newline="") as f:
        rd = csv.DictReader(f)
        if rd.fieldnames is None or [c for c in columns if c not in rd.fieldnames]:
            problems.append(f"{path.name} must have columns {','.join(columns)}")
            return []
        return [{k: (v or "").strip() for k, v in r.items()} for r in rd]


def load_submission(root, lib: Library, cache: Path | None = None) -> Submission:
    root = Path(root)
    problems: list = []
    asm = _read_json(root / "assembly.json", problems)
    if asm is None:
        raise SubmissionError("; ".join(problems))
    sub = Submission(root=root, lib=lib, assembly=asm, problems=problems)
    sub.printed = asm.get("printed_parts", {}) or {}
    if not isinstance(asm.get("instances"), list):
        raise SubmissionError("assembly.json has no 'instances' list")
    for rec in asm["instances"]:
        try:
            iid, part = str(rec["id"]), str(rec["part"])
            T = geom.check_rigid(rec["transform"])
        except Exception as e:
            problems.append(f"bad instance record {str(rec)[:80]}: {e}")
            continue
        if iid in sub.instances:
            problems.append(f"duplicate instance id {iid}")
            continue
        if part in lib.parts:
            info = lib.parts[part]
            cat = info["category"]
            local = lib.mesh(part)
        elif part in sub.printed:
            info = dict(sub.printed[part], part=part)
            cat = "printed"
            p = root / "parts" / f"{part}.step"
            if not p.exists():
                problems.append(f"missing file parts/{part}.step")
                continue
            try:
                local = geom.load_mesh_cached(p, cache)
            except geom.GeometryError as e:
                problems.append(str(e))
                continue
        else:
            problems.append(f"instance {iid}: part '{part}' is neither a library key nor a declared printed part")
            continue
        sub.instances[iid] = Instance(iid, part, T, cat, info, geom.transformed(local, T), local)
    sub.fasteners = _read_csv(root / "fasteners.csv", ["id", "receiver", "receiver_type", "clamped", "nut_retention"], problems)
    sub.located = _read_csv(root / "located.csv", ["part", "locating_part", "feature", "lift_out_direction", "transport"], problems)
    sub.sequence = _read_json(root / "assembly_sequence.json", problems)
    sub.modules = _read_json(root / "modules.json", problems)
    sub.process = _read_json(root / "process.json", problems)
    _validate_motion(sub, problems)
    return sub


def _num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and np.isfinite(x)


def _vec3(x):
    return isinstance(x, list) and len(x) == 3 and all(_num(v) for v in x) and float(np.linalg.norm(x)) > 0


def _validate_motion(sub, problems):
    """Keep only well-formed mechanisms; drop process.json entirely if it is malformed."""
    mech = sub.assembly.get("mechanisms")
    good = {}
    if mech is not None and not isinstance(mech, dict):
        problems.append("assembly.json 'mechanisms' must be an object")
        mech = {}
    for name, m in (mech or {}).items():
        ok = (isinstance(m, dict) and m.get("type") in ("revolute", "prismatic") and isinstance(m.get("moving"), list)
              and all(isinstance(x, str) for x in m.get("moving", [])) and _vec3(m.get("axis_dir"))
              and (m.get("type") != "revolute" or (isinstance(m.get("axis_point"), list) and len(m["axis_point"]) == 3 and all(_num(v) for v in m["axis_point"])))
              and (m.get("base") is None or isinstance(m.get("base"), str)))
        if ok:
            good[name] = m
        else:
            problems.append(f"assembly.json mechanism '{name}' is malformed")
    sub.assembly["mechanisms"] = good
    arms = sub.assembly.get("arms")
    if arms is not None and not isinstance(arms, dict):
        problems.append("assembly.json 'arms' must be an object")
        sub.assembly["arms"] = None
    p = sub.process
    if p is None:
        return
    bad = []
    if not isinstance(p, dict) or not isinstance(p.get("objects"), dict) or not isinstance(p.get("events"), list) \
            or not isinstance(p.get("mechanisms", []), list):
        bad.append("process.json must hold 'objects' (object), 'events' (list) and 'mechanisms' (list)")
    else:
        for k in ("P1", "P2", "developer", "warm_water", "funnel"):
            if p["objects"].get(k) not in sub.instances:
                bad.append(f"process.json objects.{k} is not an instance id")
        for i, e in enumerate(p["events"]):
            ok = (isinstance(e, dict) and e.get("step") in STEPS and e.get("arm") in ARM_NAMES and _num(e.get("t"))
                  and e.get("type") in ("grasp", "release", "pour_start", "pour_end") and isinstance(e.get("object"), str)
                  and (e.get("type") in ("grasp", "release") or isinstance(e.get("target"), str))
                  and (e.get("seat") is None or isinstance(e.get("seat"), str)))
            if not ok:
                bad.append(f"process.json event {i} is malformed")
        for i, m in enumerate(p.get("mechanisms", [])):
            ok = (isinstance(m, dict) and m.get("step") in STEPS and m.get("name") in good and _num(m.get("t0")) and _num(m.get("t1"))
                  and _num(m.get("delta")))
            if not ok:
                bad.append(f"process.json mechanism move {i} is malformed or names an undeclared mechanism")
    if bad:
        problems.extend(bad[:10])
        sub.process = None


def table_mesh() -> trimesh.Trimesh:
    b = trimesh.creation.box(extents=[TABLE_X[1] - TABLE_X[0], TABLE_Y[1] - TABLE_Y[0], TABLE_THICK])
    b.apply_translation([0, 0, -TABLE_THICK / 2])
    return b
