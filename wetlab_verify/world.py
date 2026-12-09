"""Assembly-order bookkeeping shared by the stages."""
from __future__ import annotations
import numpy as np
from . import geom, schema


class TableObstacle:
    id = "table"
    category = "table"
    part = "table"

    def __init__(self):
        self.mesh = schema.table_mesh()
        self.bounds = self.mesh.bounds
        self.obj = geom.fcl_obj(geom.fcl_bvh(self.mesh))


class Order:
    """Parses assembly_sequence.json.

    steps: [{"name": str, "scope": "bench" | "<sub-assembly name>", "mount": "<sub-assembly>" (optional),
             "add": [instance ids...], "insert_dir": {id or sub-assembly name: [x, y, z]} (optional)}]
    A step first mounts its sub-assembly (if any) into its scope, then adds its instances in list order.
    An instance sees as obstacles everything added earlier in its own scope and every sub-assembly mounted into that
    scope before it; on the bench it also sees the table.  Sub-assemblies are built off the bench, in any orientation.
    """

    def __init__(self, sub, extra_ids=()):
        self.problems = []
        self.pos, self.scope, self.mounted, self.insert_dir, self.steps = {}, {}, {}, {}, []
        seq = sub.sequence
        valid = set(sub.instances) | set(extra_ids)
        if not seq or not isinstance(seq.get("steps"), list):
            self.problems.append("assembly_sequence.json has no 'steps' list")
            return
        self.steps = seq["steps"]
        for si, st in enumerate(self.steps):
            scope = st.get("scope", "bench")
            if st.get("mount"):
                if st["mount"] in self.mounted:
                    self.problems.append(f"sub-assembly '{st['mount']}' is mounted twice")
                self.mounted[st["mount"]] = (scope, si)
            for k, iid in enumerate(st.get("add", [])):
                if iid not in valid:
                    self.problems.append(f"step {si + 1}: unknown instance '{iid}'")
                elif iid in self.pos:
                    self.problems.append(f"instance '{iid}' is added twice")
                else:
                    self.pos[iid] = (si, k)
                    self.scope[iid] = scope
            for iid, d in (st.get("insert_dir") or {}).items():
                try:
                    v = np.asarray(d, float)
                    assert v.shape == (3,) and np.linalg.norm(v) > 0
                    self.insert_dir[iid] = v / np.linalg.norm(v)
                except Exception:
                    self.problems.append(f"step {si + 1}: bad insert_dir for '{iid}'")
        for iid in sorted(valid):
            if iid not in self.pos:
                self.problems.append(f"instance '{iid}' is never added by the assembly sequence")
        for sc in sorted(set(self.scope.values())):
            if sc != "bench" and sc not in self.mounted:
                self.problems.append(f"sub-assembly '{sc}' is never mounted")
        for sc, (target, si) in self.mounted.items():
            if sc not in set(self.scope.values()):
                self.problems.append(f"step {si + 1} mounts '{sc}', which has no parts")

    def _present(self, scope_j, scope_i, si):
        """Is a member of scope_j physically inside scope_i at step si (through mounts done at or before si)?"""
        y, guard = scope_j, 0
        while y != scope_i and guard < 50:
            if y not in self.mounted:
                return False
            y, sm = self.mounted[y]
            if sm > si:
                return False
            guard += 1
        return y == scope_i

    def before(self, iid):
        """(ids physically present when iid is installed, on_bench)."""
        if iid not in self.pos:
            return [], False
        si, k = self.pos[iid]
        sc = self.scope[iid]
        out = []
        for j, (sj, kj) in self.pos.items():
            if j == iid:
                continue
            if self.scope[j] == sc:
                if (sj, kj) < (si, k):
                    out.append(j)
            elif self._present(self.scope[j], sc, si):
                out.append(j)
        return out, sc == "bench"

    def members(self, sub_name, si):
        """ids that belong to a sub-assembly (including sub-assemblies mounted into it up to step si)."""
        return [j for j, (sj, kj) in self.pos.items() if self.scope[j] == sub_name or self._present(self.scope[j], sub_name, si)]

    def mount_events(self):
        """[(sub-assembly, target scope, step index, insertion direction)]"""
        out = []
        for sc, (target, si) in self.mounted.items():
            out.append((sc, target, si, self.insert_dir.get(sc, np.array([0.0, 0.0, -1.0]))))
        return out

    def present_at_mount(self, target, si):
        """ids present in the target scope just before step si mounts something into it."""
        out = []
        for j, (sj, kj) in self.pos.items():
            if self.scope[j] == target:
                if sj < si:
                    out.append(j)
            elif self._present(self.scope[j], target, si - 1):
                out.append(j)
        return out, target == "bench"
