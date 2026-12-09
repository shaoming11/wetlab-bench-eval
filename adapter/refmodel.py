"""Load the PRIVATE reference snapshot (world-frame BRep per CAD occurrence) and classify it."""
from __future__ import annotations
import csv, json, os, re
from pathlib import Path
import numpy as np
from wetlab_verify import geom

PIPE = Path(__file__).resolve().parents[1]
RES = Path(os.environ.get("WETLAB_REF_ROOT", Path(__file__).resolve().parents[1] / "private")).resolve()  # holds reference/ and private_reference/ (see README)
REF = RES / "reference/source/wetlab_cad_eval_reference/reference_solution"
SNAP = RES / "private_reference"
CACHE = PIPE / "work/meshcache"

SCREW_RE = re.compile(r"^(SHCS|BHCS) ISO (\d+) M(\d+)x(\d+)")


def classify(component: str, path: str) -> str:
    c = component
    if "SO101" in path or "SO-101" in path:
        return "arm"
    if SCREW_RE.match(c):
        return "screw"
    if c.startswith("T-nut"):
        return "tnut"
    if c.startswith("Hex nut") or c.startswith("Nyloc nut"):
        return "nut"
    if c.startswith("FRAME-2020"):
        return "rail"
    if c.startswith("2020 inside corner bracket"):
        return "bracket"
    if "disc horn" in c and ("FlashHobby" in c or "Feetech" in c):
        return "servo"
    if c.startswith("25T Al disc horn"):
        return "horn"
    if c.startswith("F625ZZ"):
        return "bearing"
    if c.startswith("BESSEY"):
        return "clamp"
    if c.startswith("Load cell"):
        return "loadcell"
    if c.startswith("REF-TABLE"):
        return "table"
    if c.startswith("REF-LAZY-SUSAN"):
        return "lazysusan"
    if c.startswith("EL-02"):
        return "ebox"
    if c.startswith("ANIM-beaker") or c.startswith("REF-FLASK") or c.startswith("REF-FUNNEL") or c.startswith("REF-ROD") or c.startswith("REF-GRAD"):
        return "labware"
    if re.match(r"^(CAL|DH|GR|PS|RK|ST|TT|WS)-\d+", c) or c.startswith("REF-WELL"):
        return "printed"
    return "other"


def load():
    snap = json.load(open(SNAP / "snapshot.json"))
    rows = {r["path"]: r for r in csv.DictReader(open(REF / "assembly/components.csv"))}
    out = []
    for inst in snap["instances"]:
        r = rows[inst["source_path"]]
        T = np.eye(4)
        T[:3, :3] = [[float(r[f"r{i}{j}"]) for j in (1, 2, 3)] for i in (1, 2, 3)]
        T[:3, 3] = [float(r["tx"]), float(r["ty"]), float(r["tz"])]
        out.append(dict(id=inst["id"], path=inst["source_path"], component=r["component"],
                        kind=classify(r["component"], inst["source_path"]),
                        brep=SNAP / inst["file"], T_occ=T, bounds=np.array(inst["bounds_mm"]).reshape(2, 3)))
    return out


def mesh(inst):
    return geom.load_mesh_cached(inst["brep"], CACHE)


def cylinders(shape):
    """[(radius, axis_point, axis_dir, area)] for every cylindrical face."""
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopoDS import TopoDS
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Cylinder
    from OCP.GProp import GProp_GProps
    from OCP.BRepGProp import BRepGProp
    out = []
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        f = TopoDS.Face_s(ex.Current())
        s = BRepAdaptor_Surface(f)
        if s.GetType() == GeomAbs_Cylinder:
            c = s.Cylinder()
            ax = c.Axis()
            p, d = ax.Location(), ax.Direction()
            g = GProp_GProps()
            BRepGProp.SurfaceProperties_s(f, g)
            out.append((c.Radius(), np.array([p.X(), p.Y(), p.Z()]), np.array([d.X(), d.Y(), d.Z()]), g.Mass()))
        ex.Next()
    return out


def main_axis(inst, prefer_radius=None):
    """Axis (point, unit dir) of the dominant cylinder of a fastener-like solid."""
    cyl = cylinders(geom.read_brep(inst["brep"]))
    if not cyl:
        raise RuntimeError(f"no cylinder in {inst['path']}")
    if prefer_radius is not None:
        cand = [c for c in cyl if abs(c[0] - prefer_radius) < 0.35]
        if cand:
            cyl = cand
    # group by axis; choose largest total area
    best = max(cyl, key=lambda c: c[3])
    return best[1], best[2] / np.linalg.norm(best[2]), best[0]


def screw_frame(inst):
    """World frame of a screw: origin = centre of under-head seat, -Z along the shank toward the tip."""
    m = SCREW_RE.match(inst["component"])
    d, L = float(m.group(3)), float(m.group(4))
    p, a, r = main_axis(inst, prefer_radius=d / 2)
    v = mesh(inst).vertices
    s = (v - p) @ a
    rad = np.linalg.norm((v - p) - np.outer(s, a), axis=1)
    head = rad > d / 2 + 0.4
    s_head = s[head]
    lo, hi = s.min(), s.max()
    # head is on the side where the wide vertices live
    if s_head.mean() > (lo + hi) / 2:      # head at +a end: shank toward -a
        seat = s_head.min(); tip = lo; z = a
    else:
        seat = s_head.max(); tip = hi; z = -a
    origin = p + seat * a
    T = geom.frame_from_z(origin, z)
    return dict(T=T, d=d, L_nominal=L, L_meas=abs(seat - tip), head_h=abs((hi if z is a else lo) - seat) if True else None,
                head_d=2 * rad.max(), kind=m.group(1))
