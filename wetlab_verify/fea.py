"""Solid FEA for the actuator-stall check (4.3).  Gmsh 4.8.4 meshes the part's STEP, CalculiX 2.20 solves one linear
static step, and the peak of the locally averaged stress is returned.  The recipe is the one stated in the task prompt;
change RECIPE whenever any constant or step below changes.

Tools run natively when `gmsh` and `ccx` are on PATH (the verifier image).  For development on a machine without
them, set WETLAB_FEA_DOCKER to an image that has both and they are run through `docker run`.
"""
from __future__ import annotations
import hashlib, json, os, shutil, subprocess, tempfile
from pathlib import Path
import numpy as np

H_MM = 2.0                    # target element size for parts up to BIG_PART_CM3
BIG_PART_CM3 = 250.0          # larger parts are meshed coarser, h = H_MM (V / BIG_PART_CM3)^(1/3), so the model size stays bounded
H_MIN_MM = 0.5                # smallest element size the mesher may use
E_MPA, NU = 3000.0, 0.35      # isotropic PLA
AVG_R_MM = 1.5                # stress tensors are averaged over this radius with weight 1 - d / AVG_R_MM (about 1 mm effective)
HUB_R_MM = 9.0                # crank: nodes this close to the servo axis are held
HUB_EXCL_MM = 14.0            # crank: nodes this close to the servo axis are not read
FAR_LOAD_MM = 6.0             # crank: equal point forces on this band at the far end, their moment about the axis = T
FAR_EXCL_MM = 10.0            # crank: this band at the far end is not read
END_BAND_MM = 2.0             # shaft: band at each end that is held / loaded
END_EXCL_MM = 8.0             # shaft: band at each end that is not read (the end loads disturb the stress for about 7 mm)
GMSH_VERSION, CCX_VERSION = "4.8.4", "2.20"
RECIPE = "stall-fea-3|h2|big250|hmin0.5|E3000|nu0.35|cone1.5|hub9-14|far6-10|end2-8|fullT|gmsh4.8.4|ccx2.20|nt1"


class MeshFailure(Exception):
    """Gmsh could not turn the part's STEP into second-order tetrahedra with the stated command: the part fails."""


class FeaToolError(RuntimeError):
    """The FEA tools themselves failed (missing, crashed, wrong version): a verifier error, never a grade."""


def _run(cmd, wd, timeout):
    env = dict(os.environ, OMP_NUM_THREADS="1", CCX_NPROC_EQUATION_SOLVER="1", CCX_NPROC_STIFFNESS="1", CCX_NPROC_RESULTS="1")
    image = os.environ.get("WETLAB_FEA_DOCKER")
    if image:
        cmd = ["docker", "run", "--rm", "-e", "OMP_NUM_THREADS=1", "-e", "CCX_NPROC_EQUATION_SOLVER=1", "-e", "CCX_NPROC_STIFFNESS=1",
               "-e", "CCX_NPROC_RESULTS=1", "-v", f"{wd}:/w", "-w", "/w", image] + cmd
    try:
        return subprocess.run(cmd, cwd=None if image else wd, capture_output=True, text=True, env=env, timeout=timeout)
    except FileNotFoundError as e:
        raise FeaToolError(f"FEA tool not found: {cmd[0]} ({e})")
    except subprocess.TimeoutExpired:
        raise FeaToolError(f"{cmd[0]} did not finish within {timeout} s")


def tool_versions():
    wd = tempfile.mkdtemp(prefix="wetlab_fea_")
    try:
        g = _run(["gmsh", "--version"], wd, 120)
        c = _run(["ccx", "-v"], wd, 120)
    finally:
        shutil.rmtree(wd, ignore_errors=True)
    gv = (g.stdout + g.stderr).strip().splitlines()[-1].strip() if (g.stdout + g.stderr).strip() else ""
    cv = next((ln.split("Version")[-1].strip() for ln in (c.stdout + c.stderr).splitlines() if "Version" in ln), "")
    return gv, cv


def check_versions():
    gv, cv = tool_versions()
    if gv != GMSH_VERSION or not cv.startswith(CCX_VERSION):
        raise FeaToolError(f"FEA tool versions are gmsh '{gv}', ccx '{cv}'; the recipe needs gmsh {GMSH_VERSION} and ccx {CCX_VERSION}")
    return gv, cv


def _read_mesh(inp):
    nodes, els, mode, buf = {}, [], None, []
    for line in open(inp):
        if line.startswith("*"):
            u = line.upper()
            mode = "node" if u.startswith("*NODE") else ("c3d10" if (u.startswith("*ELEMENT") and "C3D10" in u) else None)
            buf = []
            continue
        if mode == "node":
            q = line.split(",")
            nodes[int(q[0])] = [float(x) for x in q[1:4]]
        elif mode == "c3d10":
            buf += [x for x in line.replace("\n", "").split(",") if x.strip()]
            if len(buf) >= 11:
                els.append([int(x) for x in buf[:11]])
                buf = buf[11:]
    return nodes, els


def _von_mises(t):
    return np.sqrt(0.5 * ((t[:, 0] - t[:, 1]) ** 2 + (t[:, 1] - t[:, 2]) ** 2 + (t[:, 2] - t[:, 0]) ** 2)
                   + 3 * (t[:, 3] ** 2 + t[:, 4] ** 2 + t[:, 5] ** 2))


_field_hook = None             # development only: called with (X, stress tensors, read mask, mode) after each solve


def reduce_peak(X, sg, read, mode, radius=None, kernel="cone"):
    """Peak over the read nodes of the von Mises stress (shear for a shaft) of the locally averaged stress tensor."""
    from scipy.spatial import cKDTree
    R = AVG_R_MM if radius is None else radius
    tree = cKDTree(X)
    Xr = X[read]
    nb = tree.query_ball_point(Xr, R)
    if kernel == "uniform":
        avg = np.array([sg[i].mean(0) for i in nb])
    else:                          # cone: weight 1 - d / R, so a node at exactly R counts for nothing
        avg = np.empty((len(Xr), 6))
        for k, i in enumerate(nb):
            w = np.clip(1.0 - np.linalg.norm(X[i] - Xr[k], axis=1) / R, 0.0, None)
            avg[k] = (sg[i] * w[:, None]).sum(0) / w.sum()
    vm = _von_mises(avg) / (np.sqrt(3.0) if mode == "shaft" else 1.0)
    k = int(np.argmax(vm))
    return float(vm[k]), Xr[k]


def element_size(volume_mm3):
    """Element size (mm) for a part of this volume."""
    return round(H_MM * max(1.0, (abs(volume_mm3) / 1000.0 / BIG_PART_CM3) ** (1.0 / 3.0)), 3)


def stall_fea(step_path, axis_p, axis_d, torque_nmm, mode, volume_mm3, cache_dir=None, _h_override=None):
    """Peak 1 mm-averaged stress (MPa) in one printed part under the stall torque.

    step_path : the part's STEP (part frame, mm);  axis_p, axis_d : servo axis in the part frame (point = horn origin)
    volume_mm3: the part's volume, which sets the element size (element_size)
    mode      : 'shaft' (torsion; returns shear = von Mises / sqrt 3) or 'crank' (bending; returns von Mises)
    Returns dict(status='ok', peak_MPa, at, nodes, ...); dict(status='off_axis', ...) when the part has no node within
    HUB_R_MM of the servo axis (it is not analysed); dict(status='compact', ...) when no node lies outside the zones
    that are not read.  Raises MeshFailure / FeaToolError.
    """
    step_path = Path(step_path)
    p0 = np.asarray(axis_p, float)
    d = np.asarray(axis_d, float)
    d = d / np.linalg.norm(d)
    key = None
    if cache_dir is not None:
        hsh = hashlib.sha256(step_path.read_bytes())
        hsh.update(json.dumps([RECIPE, element_size(volume_mm3), mode, [round(float(x), 6) for x in p0], [round(float(x), 6) for x in d], round(float(torque_nmm), 6)]).encode())
        key = Path(cache_dir) / f"fea_{hsh.hexdigest()[:32]}.json"
        if key.exists():
            return json.load(open(key))
    wd = tempfile.mkdtemp(prefix="wetlab_fea_", dir=os.environ.get("WETLAB_FEA_TMP"))
    try:
        shutil.copy(step_path, Path(wd) / "part.step")
        g = _run(["gmsh", "part.step", "-3", "-order", "2", "-clmax", str(_h_override or element_size(volume_mm3)), "-clmin", str(H_MIN_MM), "-setnumber", "Mesh.SecondOrderLinear", "1",
                  "-nt", "1", "-format", "inp", "-o", "mesh.inp", "-v", "2"], wd, 1800)
        inp = Path(wd) / "mesh.inp"
        if not inp.exists():
            raise MeshFailure("Gmsh wrote no mesh for this STEP: " + (g.stdout + g.stderr).strip()[-200:])
        nodes, els = _read_mesh(inp)
        if not els:
            raise MeshFailure("Gmsh produced no second-order tetrahedra for this STEP")
        used = sorted({n for e in els for n in e[1:]})
        X = np.array([nodes[n] for n in used])
        rel = X - p0
        s = rel @ d
        radial = rel - np.outer(s, d)
        rad = np.linalg.norm(radial, axis=1)
        F = np.zeros_like(X)
        if mode == "shaft":
            near, far = (s.min(), s.max()) if abs(s.min()) < abs(s.max()) else (s.max(), s.min())
            fix = np.abs(s - far) < END_BAND_MM
            ld = (np.abs(s - near) < END_BAND_MM) & (rad > 1e-9)
            read = (np.abs(s - far) > END_EXCL_MM) & (np.abs(s - near) > END_EXCL_MM)
            lever = abs(far - near)
            if ld.any():
                F[ld] = np.cross(d, radial[ld]) * (torque_nmm / (rad[ld] ** 2).sum())
        elif mode == "crank":
            i_far = int(np.argmax(rad))
            lever = float(rad[i_far])
            arm = radial[i_far] / lever
            along = radial @ arm
            fix = rad < HUB_R_MM
            ld = along > lever - FAR_LOAD_MM
            read = (rad > HUB_EXCL_MM) & (along < lever - FAR_EXCL_MM)
            if ld.any():
                F[ld] = np.cross(d, arm) * (torque_nmm / along[ld].sum())      # equal forces whose moment about the axis is T
        else:
            raise ValueError(mode)
        base = dict(mode=mode, element_mm=element_size(volume_mm3), nodes=len(used), n_fixed=int(fix.sum()), n_loaded=int(ld.sum()), n_read=int(read.sum()), lever_mm=round(float(lever), 2))
        if not (rad < HUB_R_MM).any():
            out = dict(status="off_axis", **base)          # the servo axis does not pass through or near this part
        elif not read.any():
            out = dict(status="compact", **base)
        elif not fix.any() or not ld.any():
            raise FeaToolError(f"no nodes to hold ({int(fix.sum())}) or to load ({int(ld.sum())}) in a part that has nodes to read")
        else:
            with open(Path(wd) / "job.inp", "w") as f:
                f.write("*NODE, NSET=NALL\n" + "".join(f"{n},{x[0]:.6f},{x[1]:.6f},{x[2]:.6f}\n" for n, x in zip(used, X)))
                f.write("*ELEMENT, TYPE=C3D10, ELSET=EALL\n" + "".join(",".join(map(str, e)) + "\n" for e in els))
                f.write("*NSET, NSET=FIX\n" + "".join(f"{n},\n" for n, m in zip(used, fix) if m))
                f.write(f"*BOUNDARY\nFIX,1,3\n*MATERIAL, NAME=PLA\n*ELASTIC\n{E_MPA:g},{NU:g}\n*SOLID SECTION, ELSET=EALL, MATERIAL=PLA\n*STEP\n*STATIC\n*CLOAD\n")
                for n, fv, m in zip(used, F, ld):
                    if m:
                        for c in range(3):
                            if fv[c] != 0.0:
                                f.write(f"{n},{c + 1},{fv[c]:.10e}\n")
                f.write("*EL FILE\nS\n*END STEP\n")
            cres = _run(["ccx", "-i", "job"], wd, 3600)
            S, blk = {}, None
            frd = Path(wd) / "job.frd"
            if frd.exists():
                for line in open(frd):
                    if line.startswith(" -4"):
                        blk = "S" if "STRESS" in line else None
                    elif line.startswith(" -1") and blk:
                        S[int(line[3:13])] = [float(line[13 + 12 * i:25 + 12 * i]) for i in range(6)]
                    elif line.startswith(" -3"):
                        blk = None
            if len(S) < len(used):
                raise FeaToolError("CalculiX returned no nodal stresses: " + (cres.stdout + cres.stderr).strip()[-300:].replace("\n", " "))
            sg = np.array([S[n] for n in used])
            if _field_hook is not None:
                _field_hook(X, sg, read, mode)
            pk, at = reduce_peak(X, sg, read, mode)
            out = dict(status="ok", peak_MPa=round(pk, 3), at=[round(float(v), 2) for v in at], **base)
    finally:
        shutil.rmtree(wd, ignore_errors=True)
    if key is not None:
        key.parent.mkdir(parents=True, exist_ok=True)
        json.dump(out, open(key, "w"))
    return out
