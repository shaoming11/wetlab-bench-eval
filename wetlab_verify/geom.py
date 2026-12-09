"""Geometry kernel helpers: OpenCascade loading/tessellation, trimesh + FCL queries.

All lengths are millimetres. Tessellation chordal deviation is LIN_DEFLECTION
(public constant); every mesh-based clearance reported by the verifier is
conservative to within 2 * LIN_DEFLECTION.
"""
from __future__ import annotations

import hashlib
import math
from pathlib import Path

import numpy as np
import trimesh

LIN_DEFLECTION = 0.05   # mm, chordal deviation of every tessellation
ANG_DEFLECTION = 0.35   # rad


class GeometryError(RuntimeError):
    """Raised when a file cannot be read into valid geometry."""


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


# ----------------------------------------------------------------------------
# OpenCascade
# ----------------------------------------------------------------------------
import contextlib, os


@contextlib.contextmanager
def _quiet():
    """Silence OpenCascade's C++ stdout chatter."""
    import sys
    sys.stdout.flush()
    fd = os.dup(1)
    devnull = os.open(os.devnull, os.O_WRONLY)
    os.dup2(devnull, 1)
    try:
        yield
    finally:
        os.dup2(fd, 1)
        os.close(fd)
        os.close(devnull)


def read_step(path) -> "TopoDS_Shape":
    from OCP.STEPControl import STEPControl_Reader
    from OCP.IFSelect import IFSelect_RetDone
    with _quiet():
        r = STEPControl_Reader()
        ok = r.ReadFile(str(path)) == IFSelect_RetDone
        if ok:
            r.TransferRoots()
    if not ok:
        raise GeometryError(f"STEP file does not open: {path}")
    shape = r.OneShape()
    if shape.IsNull():
        raise GeometryError(f"STEP file has no shape: {path}")
    return shape


def read_brep(path):
    from OCP.BRep import BRep_Builder
    from OCP.BRepTools import BRepTools
    from OCP.TopoDS import TopoDS_Shape
    s = TopoDS_Shape()
    if not BRepTools.Read_s(s, str(path), BRep_Builder()):
        raise GeometryError(f"BRep file does not open: {path}")
    return s


def write_step(shape, path):
    from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
    from OCP.Interface import Interface_Static
    Interface_Static.SetCVal_s("write.step.unit", "MM")
    with _quiet():
        w = STEPControl_Writer()
        w.Transfer(shape, STEPControl_AsIs)
        ok = w.Write(str(path)) == 1
    if not ok:
        raise GeometryError(f"cannot write STEP {path}")


def write_brep(shape, path):
    from OCP.BRepTools import BRepTools
    BRepTools.Write_s(shape, str(path))


def shape_solids(shape):
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopAbs import TopAbs_SOLID
    from OCP.TopoDS import TopoDS
    out = []
    ex = TopExp_Explorer(shape, TopAbs_SOLID)
    while ex.More():
        out.append(TopoDS.Solid_s(ex.Current()))
        ex.Next()
    return out


def shape_volume(shape) -> float:
    from OCP.GProp import GProp_GProps
    from OCP.BRepGProp import BRepGProp
    p = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, p)
    return p.Mass()


def shape_transformed(shape, T):
    """Rigid transform (4x4, mm) of a shape; geometry is copied."""
    from OCP.gp import gp_Trsf
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    T = np.asarray(T, float)
    t = gp_Trsf()
    t.SetValues(*[float(x) for x in T[:3].ravel()])
    return BRepBuilderAPI_Transform(shape, t, True).Shape()


def _tessellate_one(shape) -> trimesh.Trimesh | None:
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopoDS import TopoDS
    from OCP.BRep import BRep_Tool
    from OCP.TopLoc import TopLoc_Location
    verts, faces, off = [], [], 0
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        f = TopoDS.Face_s(ex.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is not None:
            trsf = loc.Transformation()
            n = tri.NbNodes()
            v = np.empty((n, 3))
            for i in range(1, n + 1):
                p = tri.Node(i).Transformed(trsf)
                v[i - 1] = (p.X(), p.Y(), p.Z())
            m = tri.NbTriangles()
            t = np.empty((m, 3), dtype=np.int64)
            rev = f.Orientation() == TopAbs_REVERSED
            for i in range(1, m + 1):
                a, b, c = tri.Triangle(i).Get()
                t[i - 1] = (a - 1, c - 1, b - 1) if rev else (a - 1, b - 1, c - 1)
            verts.append(v)
            faces.append(t + off)
            off += n
        ex.Next()
    if not verts:
        return None
    mesh = trimesh.Trimesh(np.vstack(verts), np.vstack(faces), process=False)
    mesh.merge_vertices(digits_vertex=5)
    mesh.update_faces(mesh.nondegenerate_faces())
    mesh.remove_unreferenced_vertices()
    return mesh


def tessellate_solids(shape, lin=LIN_DEFLECTION, ang=ANG_DEFLECTION) -> list:
    """One mesh per solid (vertices are merged only within a solid, so touching solids stay closed)."""
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    BRepMesh_IncrementalMesh(shape, lin, False, ang, True)
    solids = shape_solids(shape)
    out = [m for m in (_tessellate_one(s) for s in (solids or [shape])) if m is not None and len(m.faces)]
    if not out:
        raise GeometryError("shape produced no triangles")
    return out


def tessellate(shape, lin=LIN_DEFLECTION, ang=ANG_DEFLECTION) -> trimesh.Trimesh:
    parts = tessellate_solids(shape, lin, ang)
    if len(parts) == 1:
        return parts[0]
    off, vs, fs = 0, [], []
    for m in parts:
        vs.append(m.vertices)
        fs.append(m.faces + off)
        off += len(m.vertices)
    return trimesh.Trimesh(np.vstack(vs), np.vstack(fs), process=False)


def load_mesh(path) -> trimesh.Trimesh:
    """Load STEP / BREP (tessellated) or STL as a single mesh in file coordinates."""
    path = Path(path)
    suf = path.suffix.lower()
    if suf in (".step", ".stp"):
        return tessellate(read_step(path))
    if suf == ".brep":
        return tessellate(read_brep(path))
    if suf == ".stl":
        try:
            m = trimesh.load(path, force="mesh", process=False)
        except Exception as e:
            raise GeometryError(f"STL does not load: {path}: {e}")
        if not isinstance(m, trimesh.Trimesh) or len(m.faces) == 0:
            raise GeometryError(f"STL has no triangles: {path}")
        m.merge_vertices(digits_vertex=5)
        return m
    raise GeometryError(f"unsupported geometry file type: {path}")


_MESH_CACHE: dict = {}


def load_mesh_cached(path, cache_dir: Path | None = None) -> trimesh.Trimesh:
    path = Path(path).resolve()
    key = (str(path), path.stat().st_mtime_ns, path.stat().st_size)
    if key in _MESH_CACHE:
        return _MESH_CACHE[key]
    mesh = None
    npz = None
    if cache_dir is not None:
        cache_dir.mkdir(parents=True, exist_ok=True)
        npz = cache_dir / (sha256_file(path)[:24] + f"_{LIN_DEFLECTION}.npz")
        if npz.exists():
            d = np.load(npz)
            mesh = trimesh.Trimesh(d["v"], d["f"], process=False)
    if mesh is None:
        mesh = load_mesh(path)
        if npz is not None:
            np.savez_compressed(npz, v=mesh.vertices, f=mesh.faces)
    _MESH_CACHE[key] = mesh
    return mesh


# ----------------------------------------------------------------------------
# transforms
# ----------------------------------------------------------------------------
def check_rigid(T, tol=1e-5) -> np.ndarray:
    T = np.asarray(T, float)
    if T.shape != (4, 4) or not np.all(np.isfinite(T)):
        raise ValueError("transform must be a finite 4x4 matrix")
    R = T[:3, :3]
    if (np.abs(R @ R.T - np.eye(3)).max() > tol or abs(np.linalg.det(R) - 1) > tol
            or np.abs(T[3] - [0, 0, 0, 1]).max() > tol):
        raise ValueError("transform is not rigid (rotation + translation only)")
    return T


def rot_axis(axis, angle) -> np.ndarray:
    return trimesh.transformations.rotation_matrix(angle, axis)


def translation(v) -> np.ndarray:
    T = np.eye(4)
    T[:3, 3] = v
    return T


def frame_from_z(origin, z, x_hint=None) -> np.ndarray:
    """Right-handed frame with given origin and +Z direction."""
    z = np.asarray(z, float)
    z = z / np.linalg.norm(z)
    if x_hint is None:
        x_hint = np.array([1.0, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1.0, 0])
    x = np.asarray(x_hint, float) - np.dot(x_hint, z) * z
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, z, origin
    return T


def transformed(mesh: trimesh.Trimesh, T) -> trimesh.Trimesh:
    m = mesh.copy()
    m.apply_transform(np.asarray(T, float))
    return m


# ----------------------------------------------------------------------------
# FCL
# ----------------------------------------------------------------------------
def fcl_bvh(mesh: trimesh.Trimesh):
    import fcl
    b = fcl.BVHModel()
    b.beginModel(len(mesh.vertices), len(mesh.faces))
    b.addSubModel(np.ascontiguousarray(mesh.vertices, dtype=np.float64),
                  np.ascontiguousarray(mesh.faces, dtype=np.int64))
    b.endModel()
    return b


def fcl_obj(bvh, T=None):
    import fcl
    if T is None:
        return fcl.CollisionObject(bvh, fcl.Transform())
    T = np.asarray(T, float)
    return fcl.CollisionObject(bvh, fcl.Transform(np.ascontiguousarray(T[:3, :3]), np.ascontiguousarray(T[:3, 3])))


def fcl_set(obj, T):
    import fcl
    T = np.asarray(T, float)
    obj.setTransform(fcl.Transform(np.ascontiguousarray(T[:3, :3]), np.ascontiguousarray(T[:3, 3])))


def fcl_distance(o1, o2):
    """Surface-to-surface distance (mm) and nearest points; 0 or negative when touching/intersecting."""
    import fcl
    req = fcl.DistanceRequest(enable_nearest_points=True)
    res = fcl.DistanceResult()
    d = fcl.distance(o1, o2, req, res)
    return d, np.array(res.nearest_points[0]), np.array(res.nearest_points[1])


def fcl_collide(o1, o2) -> bool:
    import fcl
    req = fcl.CollisionRequest(num_max_contacts=1, enable_contact=False)
    res = fcl.CollisionResult()
    return fcl.collide(o1, o2, req, res) > 0


def aabb(mesh) -> np.ndarray:
    return np.asarray(mesh.bounds, float)


def aabb_gap(b1, b2) -> float:
    """Distance between two AABBs (0 if overlapping)."""
    d = np.maximum(0, np.maximum(b1[0] - b2[1], b2[0] - b1[1]))
    return float(np.linalg.norm(d))


def is_closed_manifold(mesh: trimesh.Trimesh) -> bool:
    return bool(mesh.is_watertight and mesh.is_winding_consistent)


def to_manifold(mesh: trimesh.Trimesh):
    """manifold3d solid of a mesh made of one or more closed components (their union)."""
    import manifold3d as m3
    out = None
    comps = mesh.split(only_watertight=False) if mesh.body_count > 1 else [mesh]
    for c in comps:
        m = m3.Manifold(m3.Mesh(np.asarray(c.vertices, np.float32), np.asarray(c.faces, np.uint32)))
        if m.is_empty():
            raise GeometryError("mesh is not a closed manifold solid")
        out = m if out is None else out + m
    return out


def intersection(m1: trimesh.Trimesh, m2: trimesh.Trimesh):
    """(common volume mm^3, surface area mm^2 of the common solid) of two closed meshes."""
    c = to_manifold(m1) ^ to_manifold(m2)
    return float(c.volume()), float(c.surface_area())
