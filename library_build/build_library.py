"""Build the PUBLIC task library and the PRIVATE reference-instance mapping.

Purchased parts that appear in the reference CAD are extracted from it in a documented
local frame (no reference placements are published).  Types that exist only in the
supplied library are copied unchanged.  The manual toolkit solids are generated from
manufacturer dimensions (see tools/tools.json for the source of each dimension).

Outputs
  task/library/                     public library (shipped to the solver)
  work/ref_instances.json  PRIVATE: every reference bench instance -> asset/part + transform
  work/ref_parts/          PRIVATE: printed-part STEP/STL in part-local frames
"""
from __future__ import annotations
import json, math, os, re, shutil, sys
from collections import defaultdict
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wetlab_verify import geom
from adapter import refmodel as R

PIPE = Path(__file__).resolve().parents[1]
RES = Path(os.environ.get("WETLAB_REF_ROOT", Path(__file__).resolve().parents[1] / "private")).resolve()  # holds reference/ and private_reference/ (see README)
SUPPLIED = RES / "reference/source/wetlab_cad_eval_reference/library"
LIB = PIPE / "task/library"
WORK = PIPE / "work"

PITCH = {3: 0.5, 4: 0.7, 5: 0.8}
SHCS = {3: dict(head_dia=5.5, head_h=3.0, hex_key=2.5, socket_depth=1.3),
        4: dict(head_dia=7.0, head_h=4.0, hex_key=3.0, socket_depth=2.0),
        5: dict(head_dia=8.5, head_h=5.0, hex_key=4.0, socket_depth=2.5)}
BHCS = {4: dict(head_dia=7.6, head_h=2.2, hex_key=2.5, socket_depth=1.3)}
NUT_AF = {3: 5.5, 5: 8.0}

# component name -> (asset key, category, normalisation)
def asset_key(inst):
    c, k = inst["component"], inst["kind"]
    m = R.SCREW_RE.match(c)
    if m:
        return f"fasteners/{m.group(1)}_ISO{m.group(2)}_M{m.group(3)}x{m.group(4)}"
    if k == "tnut":
        return "fasteners/T-nut_2020_drop-in_M" + c.split("M")[-1].strip()
    if k == "nut":
        d = c.split("M")[-1].strip()
        return ("fasteners/hex_nut_ISO4032_M" if c.startswith("Hex") else "fasteners/nyloc_nut_DIN985_M") + d
    return {
        "rail": "frame/2020_extrusion_400mm",
        "bracket": "frame/2020_inside_corner_bracket",
        "horn": "actuators/disc_horn_25T_aluminium",
        "bearing": "hardware/bearing_F625ZZ_5x16x5",
        "clamp": "hardware/BESSEY_CM34DR_C-clamp",
        "loadcell": "hardware/load_cell_1kg_bar",
        "lazysusan": "hardware/lazy_susan_4in",
        "ebox": "hardware/EL-02_electronics_box_ABS",
        "table": "environment/folding_table_6ft_top",
    }.get(k) or (
        ("actuators/Feetech_FB5311M-360" if "Feetech" in c else "actuators/FlashHobby_M45CHW") if k == "servo" else
        {"ANIM-beaker100": "labware/beaker_100mL_PP_EISCO", "REF-FLASK-250": "labware/erlenmeyer_250mL_glass",
         "REF-FUNNEL-EISCO4": "labware/funnel_EISCO_4in_PP", "REF-ROD": "labware/stir_rod_glass_6x150",
         "REF-GRAD-CYL-100 (glass)": "labware/graduated_cylinder_100mL_glass"}.get(c))


def part_id(component):
    if component.startswith("REF-WELL"):
        return "ST-07"
    return re.match(r"^([A-Z]+-\d+)", component).group(1)


def base_centre_norm(mesh_local, top=False):
    b = mesh_local.bounds
    c = (b[0] + b[1]) / 2
    return geom.translation([c[0], c[1], b[1][2] if top else b[0][2]])


def rail_frame(solid):
    """World frame of one rail solid: origin at an end-face centre, +X along the length."""
    m = geom.tessellate(solid)
    v = m.vertices - m.vertices.mean(0)
    w, vec = np.linalg.eigh(np.cov(v.T))
    ax = vec[:, np.argmax(w)]
    if ax[np.argmax(np.abs(ax))] < 0:
        ax = -ax
    s = m.vertices @ ax
    c = m.vertices.mean(0)
    origin = c + (s.min() - c @ ax) * ax
    # section axes: use the largest planar face normal perpendicular to the axis -> world-aligned if possible
    cand = [np.array(e, float) for e in ([0, 0, 1], [0, 1, 0], [1, 0, 0])]
    z = max(cand, key=lambda e: 1 - abs(e @ ax))
    z = z - (z @ ax) * ax
    z /= np.linalg.norm(z)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = ax, np.cross(z, ax), z, origin
    return T, m


def export(shape_local, key, root):
    p = root / (key + ".step")
    p.parent.mkdir(parents=True, exist_ok=True)
    geom.write_step(shape_local, p)
    mesh = geom.tessellate(shape_local)
    mesh.export(root / (key + ".stl"))
    return mesh


def shank_gap_mm(mesh, d, L):
    """Length (mm) of the nominal shank z in (-L, 0) over which the screw model has no material (0.5 mm slices)."""
    from trimesh.intersections import mesh_plane
    miss = 0.0
    for z in np.arange(-0.25, -L, -0.5):
        seg = mesh_plane(mesh, [0, 0, 1], [0, 0, z])
        r = float(np.linalg.norm(seg.reshape(-1, 3)[:, :2], axis=1).max()) if len(seg) else 0.0
        if r < 0.3 * d:
            miss += 0.5
    return miss


def screw_with_full_shank(shape, d, L):
    """The screw's head solid (everything at z >= 0) fused with a plain cylinder shank of diameter 0.98 d from z = 0 to -L.
    Used where the source CAD models only the head and the threaded end."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
    from OCP.BRepBndLib import BRepBndLib
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
    from OCP.Bnd import Bnd_Box
    from OCP.TopAbs import TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
    head = None
    ex = TopExp_Explorer(shape, TopAbs_SOLID)
    while ex.More():
        b = Bnd_Box()
        BRepBndLib.Add_s(ex.Current(), b)
        if b.Get()[2] > -0.05:
            head = ex.Current()
        ex.Next()
    if head is None:
        raise RuntimeError("screw model has no separate head solid to rebuild the shank from")
    cyl = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -L), gp_Dir(0, 0, 1)), 0.49 * d, L).Shape()
    return BRepAlgoAPI_Fuse(head, cyl).Shape()


def hex_prism(af, length):
    """Hex prism, axis +Z from z=0 to z=length, a flat facing +X/-X (across flats = af along X)."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace
    from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
    from OCP.gp import gp_Pnt, gp_Vec
    r = af / math.sqrt(3)  # circumradius
    poly = BRepBuilderAPI_MakePolygon()
    for k in range(6):
        a = math.radians(30 + 60 * k)
        poly.Add(gp_Pnt(r * math.cos(a), r * math.sin(a), 0))
    poly.Close()
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(poly.Wire()).Face(), gp_Vec(0, 0, length)).Shape()


def _volume_common(a, b):
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    return max(0.0, geom.shape_volume(BRepAlgoAPI_Common(a, b).Shape()))


def _ztop(shape):
    from OCP.BRepBndLib import BRepBndLib
    from OCP.Bnd import Bnd_Box
    b = Bnd_Box()
    b.SetGap(0.0)
    BRepBndLib.AddOptimal_s(shape, b, False, False)
    return b.Get()[5]


def key_socket_fit(shape, af, depth):
    """How the `af` hex key sits in a screw's socket, with the key coaxial and inserted `depth` from the head top.
    Returns (overlap, grip, grip_exact) in mm3:
      overlap     volume a key 0.04 mm under size shares with the screw at the best of 60 angles (0 = the key goes in);
      grip        screw material inside the key's turning circle (0 = the key spins without touching a flank);
      grip_exact  the same for a regular hex socket of exactly `af`."""
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
    zt = _ztop(shape)
    R = af / math.sqrt(3)
    turning = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, zt - depth), gp_Dir(0, 0, 1)), R, depth).Shape()
    grip = _volume_common(shape, turning)
    key = hex_prism(af - 0.04, depth)
    overlap = math.inf
    for deg in range(60):
        T = geom.translation([0, 0, zt - depth]) @ geom.rot_axis([0, 0, 1], math.radians(deg))
        overlap = min(overlap, _volume_common(shape, geom.shape_transformed(key, T)))
        if overlap < 1e-3:
            break
    return overlap, grip, (math.pi - 1.5 * math.sqrt(3)) * R * R * depth


def key_socket_ok(shape, af, depth):
    overlap, grip, exact = key_socket_fit(shape, af, depth)
    return bool(overlap < 5e-3 and grip > 0.7 * exact), overlap, grip, exact


def _section_loops(mesh, z):
    """Closed loops of the mesh's cross-section at height z, each as the largest distance of its points from the Z axis."""
    from trimesh.intersections import mesh_plane
    seg = mesh_plane(mesh, [0, 0, 1], [0, 0, z])
    if not len(seg):
        return []
    ids, keys = [], {}
    for p in np.round(seg.reshape(-1, 3)[:, :2], 4):
        ids.append(keys.setdefault(tuple(p), len(keys)))
    parent = list(range(len(keys)))

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x
    for i in range(0, len(ids), 2):
        parent[find(ids[i])] = find(ids[i + 1])
    rmax = defaultdict(float)
    for i in range(0, len(ids), 2):
        rmax[find(ids[i])] = max(rmax[find(ids[i])], float(np.linalg.norm(seg[i // 2][:, :2], axis=1).max()))
    return sorted(rmax.values())


def socket_void(mesh):
    """The open space around the axis inside a screw head whose underside is at z = 0:
    (z of its floor, 0 if it runs right through the head; its largest radius; radius of the flat head top).
    Measured on cross-sections from 0.3 mm under the head top down to the underside."""
    zt = float(mesh.bounds[1][2])
    top = mesh.vertices[np.abs(mesh.vertices[:, 2] - zt) < 1e-3]
    r_flat = float(np.linalg.norm(top[:, :2], axis=1).max())
    floor, r_void = None, 0.0
    for z in np.arange(zt - 0.3, 0.02, -0.05):
        loops = _section_loops(mesh, float(z))
        if len(loops) < 2:        # only the outside of the head: solid on the axis from here down
            break
        r_void = max(r_void, max(loops[:-1]))
        floor = float(z)
    if floor is None:
        return zt, 0.0, r_flat
    return (0.0 if floor < 0.06 else floor - 0.05), r_void, r_flat


def screw_with_key_socket(shape, af, depth):
    """The screw with its socket replaced by a regular hex socket for the `af` key, `depth` deep from the head top.
    The old socket is filled first.  Only the head solid changes; the outside of the screw is untouched."""
    from OCP.BRep import BRep_Builder
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
    from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
    from OCP.TopoDS import TopoDS_Compound
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
    solids = geom.shape_solids(shape)
    head = max(solids, key=_ztop)
    zt = _ztop(head)
    floor, r_void, r_flat = socket_void(geom.tessellate(head))
    body = head
    if r_void > 0:
        # 0.05 mm of overlap into the head where its flat top allows it; otherwise the plug wall coincides with the old socket wall
        pad = 0.05 if r_flat >= r_void + 0.06 else 0.0
        z0 = floor - 0.05 if floor > 0 else 0.0     # a through hole is filled down to the head underside, not past it
        plug = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, z0), gp_Dir(0, 0, 1)), r_void + pad, zt - z0).Shape()
        body = BRepAlgoAPI_Fuse(head, plug).Shape()
    cutter = geom.shape_transformed(hex_prism(af, depth + 1.0), geom.translation([0, 0, zt - depth]))
    body = BRepAlgoAPI_Cut(body, cutter).Shape()
    uni = ShapeUpgrade_UnifySameDomain(body, True, True, True)
    uni.Build()
    body = uni.Shape()
    if len(geom.shape_solids(body)) != 1:
        raise RuntimeError("socket rebuild did not leave one head solid")
    if len(solids) == 1:
        return body
    comp, bb = TopoDS_Compound(), BRep_Builder()
    bb.MakeCompound(comp)
    for s in solids:
        bb.Add(comp, body if s.IsSame(head) else s)
    return comp


def fix_screw_sockets(lib, manifest):
    """Every screw model must take the hex key its manifest entry names: the key goes in to the socket depth and cannot
    spin there.  A model that does not (the source CAD has round or over-size sockets on some screws) gets a regular hex
    socket of that key size and depth; its manifest bounds and volume are updated.  Raises if a model still fails."""
    fixed = []
    for key in sorted(manifest):
        e = manifest[key]
        if e.get("category") != "screw":
            continue
        p = lib / (key + ".step")
        ok, overlap, grip, exact = key_socket_ok(geom.read_step(p), e["hex_key"], e["socket_depth"])
        if not ok:
            before = geom.load_mesh(p)
            mesh = export(screw_with_key_socket(geom.read_step(p), e["hex_key"], e["socket_depth"]), key, lib)
            if np.abs(mesh.bounds - before.bounds).max() > 1e-3:
                raise RuntimeError(f"{key}: socket rebuild changed the outside of the screw")
            ok2, overlap2, grip2, _ = key_socket_ok(geom.read_step(p), e["hex_key"], e["socket_depth"])
            if not ok2:
                raise RuntimeError(f"{key}: socket still does not take the {e['hex_key']} mm key (overlap {overlap2:.3f}, grip {grip2:.3f} of {exact:.3f} mm3)")
            e.update(bbox_min_mm=np.round(mesh.bounds[0], 3).tolist(), bbox_max_mm=np.round(mesh.bounds[1], 3).tolist(),
                     volume_mm3=round(float(abs(mesh.volume)), 1))
            fixed.append(dict(key=key, hex_key=e["hex_key"], socket_depth=e["socket_depth"], overlap_before=round(overlap, 3),
                              grip_before=round(grip, 3), grip_after=round(grip2, 3), grip_exact=round(exact, 3)))
            print(f"rebuilt socket of {key}: {e['hex_key']} mm key, grip {grip:.3f} -> {grip2:.3f} mm3 (exact hex {exact:.3f})")
    return fixed


def make_hex_key(af, long_len, short_len):
    """L key. Short leg on the Z axis, tip at the origin, up to z=short_len (outer face of the long leg).
    Long leg centreline at z = short_len - af/2, from x = -af/2 (outer corner) to x = long_len - af/2.
    Sharp (mitre-free) outer corner: an outer envelope of the real bent key."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
    short = hex_prism(af, short_len)
    long_ = hex_prism(af, long_len)
    T = geom.translation([-af / 2, 0, short_len - af / 2]) @ geom.rot_axis([0, 1, 0], math.pi / 2)
    long_ = geom.shape_transformed(long_, T)
    return BRepAlgoAPI_Fuse(short, long_).Shape()


def make_nut_driver(nose_d, blade_len, handle_d, total_len):
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
    blade = BRepPrimAPI_MakeCylinder(nose_d / 2, blade_len).Shape()
    handle = geom.shape_transformed(BRepPrimAPI_MakeCylinder(handle_d / 2, total_len - blade_len).Shape(),
                                    geom.translation([0, 0, blade_len]))
    return BRepAlgoAPI_Fuse(blade, handle).Shape()


def main():
    if LIB.exists():
        shutil.rmtree(LIB)
    LIB.mkdir(parents=True)
    refparts = WORK / "ref_parts"
    if refparts.exists():
        shutil.rmtree(refparts)
    refparts.mkdir(parents=True)
    supplied = json.load(open(SUPPLIED / "library_manifest.json"))["parts"]
    manifest = {}
    insts = [i for i in R.load() if i["kind"] != "arm"]
    mapping, assets, counts = [], {}, defaultdict(int)
    printed = {}          # part id -> list of (local mesh signature)

    for inst in insts:
        shape_w = geom.read_brep(inst["brep"])
        if inst["kind"] == "rail":
            for n, solid in enumerate(geom.shape_solids(shape_w)):
                T, _ = rail_frame(solid)
                key = "frame/2020_extrusion_400mm"
                if key not in assets:
                    assets[key] = export(geom.shape_transformed(solid, np.linalg.inv(T)), key, LIB)
                mapping.append(dict(ref_path=inst["path"] + f"#{n}", kind="rail", asset=key, T=T.tolist()))
                counts[key] += 1
            continue
        T_occ = inst["T_occ"]
        local = geom.shape_transformed(shape_w, np.linalg.inv(T_occ))
        if inst["kind"] == "printed":
            pid = part_id(inst["component"])
            mesh_l = geom.tessellate(local)
            sig = (np.round(mesh_l.bounds.ravel(), 2).tolist(), round(geom.shape_volume(local), 0))
            variants = printed.setdefault(pid, [])
            for vi, (s, _) in enumerate(variants):
                if s == sig:
                    break
            else:
                vi = len(variants)
                variants.append((sig, inst["component"]))
            mapping.append(dict(ref_path=inst["path"], kind="printed", part=pid, variant=vi,
                                component=inst["component"], T=T_occ.tolist(), _local=None))
            if vi == len(variants) - 1 and not (refparts / f"{pid}__v{vi}.step").exists():
                geom.write_step(local, refparts / f"{pid}__v{vi}.step")
            continue
        key = asset_key(inst)
        if key is None:
            raise RuntimeError(f"unmapped component {inst['component']}")
        N = np.eye(4)
        if inst["kind"] in ("loadcell", "lazysusan", "horn", "labware"):
            N = base_centre_norm(geom.tessellate(local))
        elif inst["kind"] == "table":
            N = base_centre_norm(geom.tessellate(local), top=True)
        T = T_occ @ N
        if key not in assets:
            assets[key] = export(geom.shape_transformed(local, np.linalg.inv(N)), key, LIB)
        # reconstruction check against this instance
        rec = geom.transformed(assets[key], T)
        err = np.abs(rec.bounds - inst["bounds"]).max()
        if err > 0.11:   # 2 x tessellation deflection
            raise RuntimeError(f"asset {key} does not reproduce {inst['path']}: bound error {err:.3f} mm")
        mapping.append(dict(ref_path=inst["path"], kind=inst["kind"], asset=key, T=T.tolist()))
        counts[key] += 1

    # ---- screw models whose shank is incomplete in the source CAD: rebuild as head + plain shank
    repaired = []
    for key in sorted(assets):
        m = re.search(r"fasteners/[SB]HCS_\w+_M(\d+)x(\d+)$", key)
        if not m:
            continue
        d, L = int(m.group(1)), int(m.group(2))
        gap = shank_gap_mm(assets[key], d, L)
        if gap > 0:
            assets[key] = export(screw_with_full_shank(geom.read_step(LIB / (key + ".step")), d, L), key, LIB)
            if shank_gap_mm(assets[key], d, L) > 0:
                raise RuntimeError(f"{key}: shank still incomplete after rebuild")
            repaired.append((key, gap))
            print(f"rebuilt shank of {key}: {gap} mm of {L} mm had no material in the source CAD")

    # ---- manifest entries for CAD-derived assets
    def entry(key, **kw):
        m = assets[key]
        e = dict(files=[key + ".step", key + ".stl"], bbox_min_mm=np.round(m.bounds[0], 3).tolist(),
                 bbox_max_mm=np.round(m.bounds[1], 3).tolist(), volume_mm3=round(float(abs(m.volume)), 1))
        e.update(kw)
        manifest[key] = e

    for key in sorted(assets):
        cat = key.split("/")[0]
        name = key.split("/")[1]
        n_ref = counts[key]
        if cat == "fasteners" and ("SHCS" in name or "BHCS" in name):
            m = re.search(r"M(\d+)x(\d+)", name)
            d, L = int(m.group(1)), int(m.group(2))
            dims = (SHCS if "SHCS" in name else BHCS)[d]
            entry(key, category="screw", qty_available=n_ref + 1, d=d, length=L, thread_pitch=PITCH[d], **dims,
                  frame="origin = centre of the head underside (bearing face); shank along -Z; head along +Z; hex socket in the head top")
        elif "T-nut" in name:
            d = int(name.split("M")[-1])
            entry(key, category="tnut", qty_available=n_ref + 1, thread=f"M{d}x{PITCH[d]}", thread_d=d, thread_pitch=PITCH[d],
                  frame="origin = centre of the top face (the face toward the slot opening and the screw head); body along -Z; thread axis = Z through the full height",
                  insertion="drop-in: may be inserted through the slot opening anywhere along the rail, or slid in from an open rail end")
        elif "nut" in name:
            d = int(name.split("M")[-1])
            nyloc = "nyloc" in name
            h = float(assets[key].bounds[1][2] - assets[key].bounds[0][2])
            entry(key, category="nut", qty_available=n_ref + 1, thread_d=d, thread_pitch=PITCH[d], across_flats=NUT_AF[d],
                  height=round(h, 2), nyloc=nyloc,
                  frame="origin = centre of the face at Z=0; body along +Z to Z=height; thread axis = Z"
                        + ("; the nylon locking ring is the last 1/4 of the height at the +Z end" if nyloc else ""))
        elif key == "frame/2020_extrusion_400mm":
            entry(key, category="rail", qty_available=8, length=400, section=[20, 20], material="Al 6063-T5",
                  slot=supplied["frame/2020_extrusion_400mm"]["slot"],
                  frame="origin = centre of one end face; length along +X to x=400; section centred on Y=0, Z=0; one T-slot per side")
        elif key == "frame/2020_inside_corner_bracket":
            entry(key, category="bracket", qty_available=max(n_ref + 1, supplied["frame/2020_inside_corner_bracket"]["qty_available"]),
                  fastener="one M5 screw per leg into an M5 T-nut", frame="as modelled: legs along +X and -Y from the inner corner, width along Z (1..19)")
        elif key.startswith("actuators/FlashHobby"):
            entry(key, category="servo", qty_available=2, stall_torque_Nm=4.41, supply="2S LiPo 7.4-8.4 V", mass_g=75,
                  frame="case with mounting ears; output spline axis = Z through the origin; case base at Z=0")
        elif key.startswith("actuators/Feetech"):
            entry(key, category="servo", qty_available=1, stall_torque_Nm=1.52, supply="6 V", continuous_rotation=True, mass_g=75,
                  stall_check_fraction=0.5, stall_protection="firmware stall cut-off (stops and reverses when the screw stops turning)",
                  frame="same body as the M45CHW: output spline axis = Z through the origin; case base at Z=0")
        elif key.startswith("actuators/disc_horn"):
            entry(key, category="horn", qty_available=3, bolt_circle_mm=14, holes="4 x M3 tapped", thickness=4.5,
                  frame="origin = centre of the bottom face; axis = Z")
        elif key == "environment/folding_table_6ft_top":
            entry(key, category="environment", top_mm=[1829, 762], top_thickness=45,
                  frame="origin = centre of the top surface (Z=0); this IS the task world frame; do not instance it")
        else:
            extra = dict(category={"hardware/BESSEY_CM34DR_C-clamp": "clamp", "hardware/bearing_F625ZZ_5x16x5": "bearing",
                                   "hardware/load_cell_1kg_bar": "loadcell", "hardware/lazy_susan_4in": "lazysusan",
                                   "hardware/EL-02_electronics_box_ABS": "ebox"}.get(key, cat))
            if key in ("hardware/BESSEY_CM34DR_C-clamp",):
                extra.update(qty_available=3, note="clamps the frame to the back edge of the table")
            elif key == "hardware/bearing_F625ZZ_5x16x5":
                extra.update(qty_available=n_ref + 1, id=5, od=16, w=5, flange_od=18)
            elif key == "labware/beaker_100mL_PP_EISCO":
                extra.update(qty_available=7, od=56, h=74, mass_empty_g=20, fill_mL=100)
            elif key == "labware/erlenmeyer_250mL_glass":
                extra.update(qty_available=1, mass_empty_g=150, fill_mL=250)
            elif key == "hardware/load_cell_1kg_bar":
                extra.update(qty_available=1, capacity_g=1000, holes=supplied["hardware/load_cell_1kg_bar.stl"]["holes"], mass_g=30)
            elif key == "hardware/EL-02_electronics_box_ABS":
                extra.update(qty_available=1, mass_g=450)
            else:
                extra.update(qty_available=1)
            entry(key, frame="origin = centre of the bottom of the bounding box; Z up" if key.split("/")[0] in ("labware",) or "load_cell" in key or "lazy" in key else "as modelled", **extra)

    # ---- supplied-only assets (not present in the reference CAD)
    for key in ("fasteners/SHCS_ISO4762_M3x12", "fasteners/SHCS_ISO4762_M4x12", "fasteners/SHCS_ISO4762_M5x20",
                "fasteners/heat-set_insert_M5_ruthex_RX-M5x9.5"):
        for ext in (".step", ".stl"):
            (LIB / key).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(SUPPLIED / (key + ext), LIB / (key + ext))
        s = supplied[key]
        m = geom.load_mesh(LIB / (key + ".step"))
        e = dict(files=[key + ".step", key + ".stl"], bbox_min_mm=np.round(m.bounds[0], 3).tolist(),
                 bbox_max_mm=np.round(m.bounds[1], 3).tolist(), volume_mm3=round(float(abs(m.volume)), 1),
                 qty_available=s["qty_available"])
        if "SHCS" in key:
            d = s["d"]
            e.update(category="screw", d=d, length=s["length"], thread_pitch=PITCH[d], **SHCS[d],
                     frame="origin = centre of the head underside (bearing face); shank along -Z; head along +Z; hex socket in the head top")
        else:
            e.update(category="insert", thread_d=5, thread_pitch=0.8, od=s["od"], length=s["length"], hole_in_print=s["hole_in_print"],
                     min_wall_around=s["min_wall_around"], frame="origin = centre of the top face; body along -Z",
                     installation="supplied pre-installed in a printed hole you design (soldering iron, done before assembly)")
        manifest[key] = e
    # SHCS M4x8: same head as the CAD's M4x20, with an 8 mm shank
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
    from OCP.gp import gp_Pnt
    key = "fasteners/SHCS_ISO4762_M4x8"
    long_ = geom.read_step(LIB / "fasteners/SHCS_ISO4762_M4x20.step")
    short = BRepAlgoAPI_Cut(long_, BRepPrimAPI_MakeBox(gp_Pnt(-10, -10, -30), gp_Pnt(10, 10, -8)).Shape()).Shape()
    assets[key] = export(short, key, LIB)
    m = assets[key]
    if shank_gap_mm(m, 4, 8) > 0 or abs(m.bounds[0][2] + 8.0) > 0.05:
        raise RuntimeError(f"{key}: shank incomplete (bounds {m.bounds.tolist()})")
    manifest[key] = dict(files=[key + ".step", key + ".stl"], bbox_min_mm=np.round(m.bounds[0], 3).tolist(), bbox_max_mm=np.round(m.bounds[1], 3).tolist(),
                         volume_mm3=round(float(abs(m.volume)), 1), category="screw", qty_available=1, d=4, length=8, thread_pitch=PITCH[4], **SHCS[4],
                         frame="origin = centre of the head underside (bearing face); shank along -Z; head along +Z; hex socket in the head top")
    for k2, e2 in manifest.items():
        if e2.get("category") == "screw":
            g = shank_gap_mm(geom.load_mesh(LIB / (k2 + ".stl")), e2["d"], e2["length"])
            if g > 0:
                raise RuntimeError(f"{k2}: {g} mm of the shank has no material")
    # ---- every screw's socket must take the hex key named in its manifest entry
    fix_screw_sockets(LIB, manifest)
    for key in ("hardware/bearing_625ZZ_5x16x5.stl", "labware/beaker_50mL_PP_EISCO.stl", "labware/yeast_hopper_bin_PP.stl"):
        (LIB / key).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(SUPPLIED / key, LIB / key)
        m = geom.load_mesh(LIB / key)
        k2 = key[:-4]
        manifest[k2] = dict(files=[key], category="bearing" if "bearing" in key else key.split("/")[0], bbox_min_mm=np.round(m.bounds[0], 3).tolist(),
                            bbox_max_mm=np.round(m.bounds[1], 3).tolist(), volume_mm3=round(float(abs(m.volume)), 1),
                            qty_available=supplied[key].get("qty_available", 1), frame="as modelled")
    shutil.copytree(SUPPLIED / "so101_arm", LIB / "so101_arm")

    # ---- toolkit
    tools = {}
    for af, long_len, short_len, pn in ((2.5, 112, 18, "05021610001"), (3.0, 126, 20, "05021615001"), (4.0, 140, 25, "05021620001")):
        key = f"tools/hex_key_{str(af).rstrip('0').rstrip('.').replace('.', 'p')}mm"
        mesh = export(make_hex_key(af, long_len, short_len), key, LIB)
        tools[key] = dict(type="hex_key", across_flats=af, long_leg=long_len, short_leg=short_len,
                          files=[key + ".step", key + ".stl"],
                          source=f"Wera 950 L, part {pn}: across flats, long-leg and short-leg lengths from the manufacturer datasheet",
                          nominal="straight ends; the bend is modelled as a sharp outer corner (outer envelope of the real bend); regular hex section",
                          frame="short leg on the Z axis with its tip at the origin, up to z = short_leg; long leg along +X, centreline at z = short_leg - AF/2, from x = -AF/2 to x = long_leg - AF/2")
    for af, nose_d, total in ((5.5, 8.4, 225), (8.0, 12.0, 235)):
        key = f"tools/nut_driver_{str(af).rstrip('0').rstrip('.').replace('.', 'p')}mm"
        export(make_nut_driver(nose_d, 125, 30.0, total), key, LIB)
        tools[key] = dict(type="nut_driver", across_flats=af, nose_diameter=nose_d, blade_length=125, total_length=total,
                          handle_diameter=30.0, files=[key + ".step", key + ".stl"],
                          source="Ko-ken 167M socket driver: nose diameter D, blade length H3 and overall length L from the manufacturer catalogue",
                          nominal="blade modelled at the full nose diameter over its whole length; handle diameter 30 mm is a nominal envelope",
                          frame="tool axis = Z; socket opening at the origin; blade to z = blade_length; handle to z = total_length")
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox as _Box
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse as _Fuse
    from OCP.gp import gp_Pnt as _P
    for af, jaw_h in ((5.5, 2.2), (8.0, 3.5)):
        key = f"tools/long_nose_pliers_{str(af).rstrip('0').rstrip('.').replace('.', 'p')}mm_grip"
        j1 = _Box(_P(-40.0, af / 2, -jaw_h / 2), _P(1.5, af / 2 + 1.5, jaw_h / 2)).Shape()
        j2 = _Box(_P(-40.0, -af / 2 - 1.5, -jaw_h / 2), _P(1.5, -af / 2, jaw_h / 2)).Shape()
        body = _Box(_P(-110.0, -7.0, -4.0), _P(-40.0, 7.0, 4.0)).Shape()
        export(_Fuse(_Fuse(j1, j2).Shape(), body).Shape(), key, LIB)
        tools[key] = dict(type="pliers", across_flats=af, jaw_thickness=1.5, jaw_height=jaw_h, jaw_length=40.0, tip_past_axis=1.5,
                          files=[key + ".step", key + ".stl"],
                          source="nominal envelope of long-nose pliers gripping a nut on two opposite flats (not a manufacturer model)",
                          nominal="all dimensions nominal: two 1.5 mm jaws, 40 mm long, closed on the flats; body 14 x 8 x 70 mm behind them",
                          frame="nut axis = Z through the origin, jaws in the Z=0 plane gripping the flats at Y = +-AF/2, tips at X = +1.5, "
                                "jaws and body extending toward -X (the direction the pliers come from)")
    json.dump(dict(units="mm", tools=tools), open(LIB / "tools/tools.json", "w"), indent=1)

    json.dump(dict(units="mm", axes="Z up", world_frame="origin at the centre of the table top surface; +X along the long edge (operator's right), +Y toward the back edge, +Z up",
                   parts=manifest), open(LIB / "library_manifest.json", "w"), indent=1)
    for m in mapping:
        m.pop("_local", None)
    json.dump(dict(instances=mapping, printed_variants={k: [c for _, c in v] for k, v in printed.items()},
                   cad_counts=dict(counts)), open(WORK / "ref_instances.json", "w"), indent=1)
    print("assets", len(assets), "manifest", len(manifest), "instances", len(mapping))
    print("printed", {k: len(v) for k, v in printed.items() if len(v) > 1}, len(printed))
    print(dict(counts))


if __name__ == "__main__":
    main()
