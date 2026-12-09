"""SO-101 arm model: forward kinematics, link meshes and replacement jaws, from the library's MuJoCo model.

assembly.json:
  "arms": {"pourer":   {"base_transform": 4x4 world_from_base (the `base` body frame of so101_new_calib.xml, mm),
                        "jaws": [{"part": "<printed part id>", "link": "gripper" | "moving_jaw", "transform": 4x4 link_from_part}]},
           "transfer": {...}}
If an arm declares jaws, the stock jaw meshes (wrist_roll_follower on `gripper`, moving_jaw on `moving_jaw`) are removed
from that arm and the declared printed parts ride on those links instead.
"""
from __future__ import annotations
from pathlib import Path
import numpy as np
import trimesh
from . import geom, schema

LINK_BODY = {"gripper": "gripper", "moving_jaw": "moving_jaw_so101_v1"}
STOCK_JAW_MESHES = ("wrist_roll_follower_so101_v1", "moving_jaw_so101_v1")


class ArmObstacle:
    is_fastener = False

    def __init__(self, iid, mesh, category="arm"):
        self.id, self.mesh, self.category, self.part = iid, mesh, category, "so101_arm"
        self.bounds = mesh.bounds
        self.info = {}
        self._obj = None

    @property
    def obj(self):
        if self._obj is None:
            self._bvh = geom.fcl_bvh(self.mesh)
            self._obj = geom.fcl_obj(self._bvh)
        return self._obj


class Arms:
    def __init__(self, sub):
        import mujoco
        self.mj = mujoco
        a = sub.assembly.get("arms")
        if not isinstance(a, dict) or set(a) != set(schema.ARM_NAMES):
            raise schema.SubmissionError("assembly.json 'arms' must define exactly 'pourer' and 'transfer'")
        self.names = list(schema.ARM_NAMES)
        self.model = mujoco.MjModel.from_xml_path(str(sub.lib.root / "so101_arm/so101_new_calib.xml"))
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.jnt_range = m.jnt_range.copy()
        # visual mesh geoms per body, in body-local mm
        self.geoms = []       # (body name, mesh name, local 4x4, trimesh in geom frame mm)
        for g in range(m.ngeom):
            if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or m.geom_group[g] == 3:
                continue
            mid = m.geom_dataid[g]
            v0, nv = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
            f0, nf = m.mesh_faceadr[mid], m.mesh_facenum[mid]
            tm = trimesh.Trimesh(m.mesh_vert[v0:v0 + nv] * 1000.0, m.mesh_face[f0:f0 + nf], process=False)
            self.geoms.append((g, m.body(m.geom_bodyid[g]).name, m.mesh(mid).name, tm))
        self.base_T, self.jaws = {}, {}
        for n in self.names:
            try:
                self.base_T[n] = geom.check_rigid(a[n]["base_transform"])
            except Exception as e:
                raise schema.SubmissionError(f"arm {n}: bad base_transform ({e})")
            js = []
            for j in a[n].get("jaws", []) or []:
                part, link = j.get("part"), j.get("link")
                if link not in LINK_BODY or part not in sub.printed:
                    raise schema.SubmissionError(f"arm {n}: jaw must name a printed part and link 'gripper' or 'moving_jaw'")
                p = sub.root / "parts" / f"{part}.step"
                if not p.exists():
                    raise schema.SubmissionError(f"missing file parts/{part}.step")
                try:
                    js.append((part, LINK_BODY[link], geom.check_rigid(j["transform"]), geom.load_mesh_cached(p, sub.lib.cache)))
                except geom.GeometryError as e:
                    raise schema.SubmissionError(str(e))
            self.jaws[n] = js
        self._bvh = {}

    # -- kinematics
    def fk(self, q):
        """Body and geom world poses (mm) in the arm's base frame for joint vector q (6)."""
        d, m = self.data, self.model
        d.qpos[:] = q
        self.mj.mj_kinematics(m, d)
        body = {}
        for b in range(m.nbody):
            T = np.eye(4)
            T[:3, :3] = d.xmat[b].reshape(3, 3)
            T[:3, 3] = d.xpos[b] * 1000.0
            body[m.body(b).name] = T
        gT = {}
        for g, bname, mname, tm in self.geoms:
            T = np.eye(4)
            T[:3, :3] = d.geom_xmat[g].reshape(3, 3)
            T[:3, 3] = d.geom_xpos[g] * 1000.0
            gT[g] = T
        return body, gT

    def pieces(self, name):
        """Rigid collision pieces of an arm: [(key, link body name, mesh in piece frame)], excluding replaced stock jaws."""
        out = []
        replaced = bool(self.jaws[name])
        for g, bname, mname, tm in self.geoms:
            if replaced and mname in STOCK_JAW_MESHES:
                continue
            out.append((("g", g), bname, tm))
        for k, (part, bname, T, tm) in enumerate(self.jaws[name]):
            out.append((("j", k), bname, tm))
        return out

    def piece_poses(self, name, q, base_T=None):
        """{key: world 4x4} for every piece at joint vector q."""
        base = self.base_T[name] if base_T is None else base_T
        body, gT = self.fk(q)
        poses = {}
        for key, bname, tm in self.pieces(name):
            if key[0] == "g":
                poses[key] = base @ gT[key[1]]
            else:
                poses[key] = base @ body[bname] @ self.jaws[name][key[1]][2]
        return poses

    def link_meshes_world(self, name, q, base_T=None):
        poses = self.piece_poses(name, q, base_T)
        return [geom.transformed(tm, poses[key]) for key, bname, tm in self.pieces(name)]

    def base_obstacle(self, name):
        poses = self.piece_poses(name, np.zeros(6))
        ms = [geom.transformed(tm, poses[key]) for key, bname, tm in self.pieces(name) if bname == "base"]
        return ArmObstacle("arm:" + name, trimesh.util.concatenate(ms))

    def gripper_frame(self, name, q):
        """World pose of the model's `gripperframe` site."""
        d, m = self.data, self.model
        d.qpos[:] = q
        self.mj.mj_kinematics(m, d)
        sid = self.mj.mj_name2id(m, self.mj.mjtObj.mjOBJ_SITE, "gripperframe")
        T = np.eye(4)
        T[:3, :3] = d.site_xmat[sid].reshape(3, 3)
        T[:3, 3] = d.site_xpos[sid] * 1000.0
        return self.base_T[name] @ T
