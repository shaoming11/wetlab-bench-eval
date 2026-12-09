"""Shared helpers for the SO-101 adapter: MuJoCo FK in the reference frame (mm), surface-distance queries,
planner <-> URDF joint map.  Used by adapter.arm_fit and adapter.ref_trajectories.

Units: every length handled here is millimetres (MuJoCo's metres are converted on the way out), angles are radians.
"""
from __future__ import annotations
import json, os
from pathlib import Path
import numpy as np
import trimesh
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

PIPE = Path(__file__).resolve().parents[1]
RES = Path(os.environ.get("WETLAB_REF_ROOT", Path(__file__).resolve().parents[1] / "private")).resolve()  # holds reference/ and private_reference/ (see README)
ARM_DIR = PIPE / "task/library/so101_arm"
XML = ARM_DIR / "so101_new_calib.xml"
URDF = ARM_DIR / "so101_new_calib.urdf"
REF = RES / "reference/source/wetlab_cad_eval_reference/reference_solution"
WORK = PIPE / "work/arm"
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
BODIES = ["base", "shoulder", "upper_arm", "lower_arm", "wrist", "gripper", "moving_jaw_so101_v1"]
TASK_FROM_REF = np.array([-450.0, -321.0, 0.0])      # task frame = reference frame + this (mm)


def T_from(rotvec, t):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix()
    T[:3, 3] = t
    return T


def inv(T):
    R, t = T[:3, :3], T[:3, 3]
    Ti = np.eye(4)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ t
    return Ti


def apply(T, P):
    P = np.asarray(P, float)
    return P @ T[:3, :3].T + T[:3, 3]


class Arm:
    """MuJoCo SO-101 with forward kinematics expressed in mm relative to the model's base body frame."""

    def __init__(self):
        import mujoco
        self.mj = mujoco
        self.m = mujoco.MjModel.from_xml_path(str(XML))
        self.d = mujoco.MjData(self.m)
        self.jid = [self.m.joint(n).id for n in JOINTS]
        self.qadr = [int(self.m.jnt_qposadr[j]) for j in self.jid]
        self.bid = {n: self.m.body(n).id for n in BODIES}
        self.limits = np.array([self.m.jnt_range[j] for j in self.jid])     # rad, (6, 2)
        # visual mesh geoms (group 2): (geom id, body name, mesh name)
        self.geoms = []
        for g in range(self.m.ngeom):
            if self.m.geom_group[g] != 2:
                continue
            mid = int(self.m.geom_dataid[g])
            self.geoms.append((g, self.m.body(int(self.m.geom_bodyid[g])).name, self.m.mesh(mid).name))

    def geom_mesh(self, g) -> trimesh.Trimesh:
        """Mesh of geom g in the geom's own frame, mm."""
        m = self.m
        mid = int(m.geom_dataid[g])
        v0, nv = int(m.mesh_vertadr[mid]), int(m.mesh_vertnum[mid])
        f0, nf = int(m.mesh_faceadr[mid]), int(m.mesh_facenum[mid])
        return trimesh.Trimesh(m.mesh_vert[v0:v0 + nv] * 1000.0, m.mesh_face[f0:f0 + nf].copy(), process=False)

    def fk(self, q):
        """q: 6 URDF joint angles (rad). Returns dict(body -> 4x4 base_from_body, mm), dict(geom id -> 4x4),
        joint anchors (6,3) mm and joint axes (6,3) in the base frame."""
        d = self.d
        d.qpos[:] = 0
        for a, v in zip(self.qadr, q):
            d.qpos[a] = v
        self.mj.mj_kinematics(self.m, d)
        bodies = {}
        for n, b in self.bid.items():
            T = np.eye(4)
            T[:3, :3] = d.xmat[b].reshape(3, 3)
            T[:3, 3] = d.xpos[b] * 1000.0
            bodies[n] = T
        geoms = {}
        for g, _, _ in self.geoms:
            T = np.eye(4)
            T[:3, :3] = d.geom_xmat[g].reshape(3, 3)
            T[:3, 3] = d.geom_xpos[g] * 1000.0
            geoms[g] = T
        anchors = np.array([d.xanchor[j] * 1000.0 for j in self.jid])
        axes = np.array([d.xaxis[j].copy() for j in self.jid])
        return bodies, geoms, anchors, axes

    def body_pose(self, q, name):
        return self.fk(q)[0][name].copy()

    def jacobian_point(self, q, body, p_local_mm):
        """3x5 positional + 3x5 rotational Jacobian (base frame, mm/rad and rad/rad) of a point fixed in `body`
        w.r.t. the five arm joints."""
        d = self.d
        d.qpos[:] = 0
        for a, v in zip(self.qadr, q):
            d.qpos[a] = v
        self.mj.mj_kinematics(self.m, d)
        self.mj.mj_comPos(self.m, d)
        b = self.bid[body]
        pw = d.xpos[b] + d.xmat[b].reshape(3, 3) @ (np.asarray(p_local_mm) / 1000.0)
        jp = np.zeros((3, self.m.nv))
        jr = np.zeros((3, self.m.nv))
        self.mj.mj_jac(self.m, d, jp, jr, pw, b)
        dof = [int(self.m.jnt_dofadr[j]) for j in self.jid[:5]]
        return jp[:, dof] * 1000.0, jr[:, dof]


class SurfDist:
    """Unsigned point-to-surface distance to a triangle mesh without rtree: KD-tree over dense surface samples,
    refined by the exact point-to-triangle distance on the faces of the k nearest samples."""

    def __init__(self, mesh: trimesh.Trimesh, spacing=0.5, seed=0, max_pts=600_000):
        n = int(min(max_pts, max(2000, mesh.area / spacing ** 2)))
        pts, fid = trimesh.sample.sample_surface(mesh, n, seed=seed)
        # add the vertices so that small features are always represented
        vf = np.full(len(mesh.vertices), -1, dtype=np.int64)
        vf[mesh.faces.ravel()] = np.repeat(np.arange(len(mesh.faces)), 3)
        ok = vf >= 0
        self.pts = np.vstack([np.asarray(pts), np.asarray(mesh.vertices)[ok]])
        self.fid = np.concatenate([np.asarray(fid), vf[ok]])
        self.tri = np.asarray(mesh.triangles)
        self.tree = cKDTree(self.pts)

    def query(self, P, k=4):
        P = np.asarray(P, float)
        _, ii = self.tree.query(P, k=k)
        ii = ii.reshape(len(P), -1)
        k = ii.shape[1]
        tri = self.tri[self.fid[ii].ravel()]
        rep = np.repeat(P, k, axis=0)
        cp = trimesh.triangles.closest_point(tri, rep)
        return np.linalg.norm(cp - rep, axis=1).reshape(len(P), k).min(axis=1)


def sample_mesh(mesh, n, seed):
    pts, _ = trimesh.sample.sample_surface(mesh, n, seed=seed)
    return np.asarray(pts)


# ----------------------------------------------------------------------------------------------------------------
# planner <-> URDF map (written by arm_fit, read by ref_trajectories)
# ----------------------------------------------------------------------------------------------------------------
def load_fit():
    return json.load(open(WORK / "arm_fit.json"))


def planner_to_urdf(fit_arm, q5, q6):
    """q_urdf = q_asbuilt + sign * q_planner for the 5 arm joints and the gripper."""
    q0 = np.array(fit_arm["q_asbuilt_rad"])
    s = np.array(fit_arm["planner_to_urdf"]["sign"], float)
    qp = np.concatenate([np.asarray(q5, float), [float(q6)]])
    return q0 + s * qp


# ----------------------------------------------------------------------------------------------------------------
# planner kinematics (reconstruction) and position IK
# ----------------------------------------------------------------------------------------------------------------
class Planner:
    """Reconstruction of the planner's arm kinematics: product of rotations about the six as-built joint axes that
    assembly/_source/arm_axes.py quotes from software/tools/planner/kin_model.py (AXES_A), shifted with the arm
    base.  kin_model.py itself is NOT in the reference bundle; the rotation sense of every axis was fixed by the
    station test in adapter.arm_fit (see work/arm/REPORT.md)."""

    def __init__(self, axes):
        # axes: list of dict(point_mm, dir, sense) in the reference frame at the as-built pose
        self.p = [np.array(a["point_mm"], float) for a in axes]
        self.d = [np.array(a["dir"], float) / np.linalg.norm(a["dir"]) for a in axes]
        self.s = [float(a["sense"]) for a in axes]

    def T(self, q5):
        """4x4 that moves anything rigid with the gripper body from its as-built place to its place at q5."""
        T = np.eye(4)
        for p, d, s, q in zip(self.p[:5], self.d[:5], self.s[:5], q5):
            E = np.eye(4)
            E[:3, :3] = Rotation.from_rotvec(d * s * q).as_matrix()
            E[:3, 3] = p - E[:3, :3] @ p
            T = T @ E
        return T

    def T_link(self, q5, n):
        """Same for anything rigid with the n-th moving link (n = 1 shoulder ... 5 gripper body)."""
        T = np.eye(4)
        for p, d, s, q in zip(self.p[:n], self.d[:n], self.s[:n], q5[:n]):
            E = np.eye(4)
            E[:3, :3] = Rotation.from_rotvec(d * s * q).as_matrix()
            E[:3, 3] = p - E[:3, :3] @ p
            T = T @ E
        return T


def ik_position(arm: Arm, T_wb, p_local, q_seed, target, q6=0.0, lam=1.0, iters=50, tol=1e-9):
    """Minimum-norm joint correction from q_seed (5 arm joints, rad) that puts the gripper-link point p_local (mm)
    on `target` (reference frame, mm).  Damped (lam in mm/rad) Gauss-Newton on the constraint manifold; stateless."""
    q_seed = np.asarray(q_seed, float)
    q = q_seed.copy()
    R = T_wb[:3, :3]
    for _ in range(iters):
        Tg = T_wb @ arm.body_pose(list(q) + [q6], "gripper")
        e = np.asarray(target, float) - apply(Tg, p_local)
        if np.linalg.norm(e) < tol:
            break
        Jp, _ = arm.jacobian_point(list(q) + [q6], "gripper", p_local)
        J = R @ Jp
        rhs = e + J @ (q - q_seed)
        q = q_seed + J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(3), rhs)
    Tg = T_wb @ arm.body_pose(list(q) + [q6], "gripper")
    return q, float(np.linalg.norm(np.asarray(target, float) - apply(Tg, p_local)))
