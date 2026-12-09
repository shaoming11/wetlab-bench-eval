"""Fastener geometry derived from library frames and instance transforms (never from declared numbers)."""
from __future__ import annotations
import numpy as np
import trimesh
from . import geom

COAXIAL_OFFSET_MM = 0.6     # max lateral offset between screw axis and receiver thread axis
COAXIAL_ANGLE_DEG = 2.0


def screw_geo(inst):
    """World geometry of a screw instance: seat point (under head), unit direction head->tip, sizes."""
    T, e = inst.T, inst.info
    seat = T[:3, 3].copy()
    d = -T[:3, 2] / np.linalg.norm(T[:3, 2])
    return dict(seat=seat, dir=d, d=float(e["d"]), L=float(e["length"]), head_h=float(e["head_h"]), head_d=float(e["head_dia"]),
                key=float(e["hex_key"]), socket_depth=float(e["socket_depth"]), pitch=float(e["thread_pitch"]),
                tip=seat + d * float(e["length"]), head_top=seat - d * float(e["head_h"]))


def receiver_axis(inst):
    """World thread axis (point, unit dir) and axial interval [lo, hi] (mm along dir from point) of a nut / T-nut / insert."""
    T, e, cat = inst.T, inst.info, inst.category
    z = T[:3, 2] / np.linalg.norm(T[:3, 2])
    p = T[:3, 3].copy()
    lo, hi = float(inst.local_mesh.bounds[0][2]), float(inst.local_mesh.bounds[1][2])
    return p, z, lo, hi


def axial_overlap(sg, p, z, lo, hi):
    """Overlap (mm) of the screw shank [seat, tip] with the receiver interval, plus lateral offset and angle."""
    ang = np.degrees(np.arccos(np.clip(abs(sg["dir"] @ z), 0, 1)))
    a = p + lo * z
    b = p + hi * z
    sa, sb = sorted(((a - sg["seat"]) @ sg["dir"], (b - sg["seat"]) @ sg["dir"]))
    mid = (a + b) / 2
    lateral = np.linalg.norm((mid - sg["seat"]) - ((mid - sg["seat"]) @ sg["dir"]) * sg["dir"])
    ov = max(0.0, min(sb, sg["L"]) - max(sa, 0.0))
    return dict(overlap=ov, interval=(sa, sb), lateral=lateral, angle=ang, protrusion=sg["L"] - sb)


def shank_probe(sg, radius_factor=0.5, t0=0.0, t1=None) -> trimesh.Trimesh:
    """Thin cylinder on the screw axis from t0 to t1 (mm below the seat)."""
    t1 = sg["L"] if t1 is None else t1
    c = trimesh.creation.cylinder(radius=sg["d"] / 2 * radius_factor, height=max(t1 - t0, 1e-3), sections=12)
    T = geom.frame_from_z(sg["seat"] + sg["dir"] * (t0 + t1) / 2, sg["dir"])
    c.apply_transform(T)
    return c


def pierced_by(sg, inst, t0=0.0, t1=None):
    """Distance (mm) from the shank core to the instance surface: small when the shank runs through a hole in it."""
    probe = geom.fcl_obj(geom.fcl_bvh(shank_probe(sg, 0.5, t0, t1)))
    d, _, _ = geom.fcl_distance(probe, inst.obj)
    return d
