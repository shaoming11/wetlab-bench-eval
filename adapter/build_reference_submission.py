"""Reference adapter: convert the private reference CAD into the public submission format.

Every gap that had to be filled is appended to GAPS and written to work/reference_submission/ADAPTER_GAPS.md.
Nothing here edits the reference; it only re-expresses it.
"""
from __future__ import annotations
import csv, json, math, os, re, shutil, sys
from collections import defaultdict
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wetlab_verify import geom

PIPE = Path(__file__).resolve().parents[1]
RES = Path(os.environ.get("WETLAB_REF_ROOT", Path(__file__).resolve().parents[1] / "private")).resolve()  # holds reference/ and private_reference/ (see README)
REF = RES / "reference/source/wetlab_cad_eval_reference/reference_solution"
LIB = PIPE / "task/library"
WORK = PIPE / "work"
OUT = WORK / "reference_submission"
REF_TO_TASK = geom.translation([-450.0, -321.0, 0.0])
CAROUSEL_AXIS = np.array([807.9, 523.5, 0.0])
GAPS: list[str] = []


def rotz_about(p, deg):
    return geom.translation(p) @ geom.rot_axis([0, 0, 1], math.radians(deg)) @ geom.translation(-np.asarray(p))


def short(asset):
    n = asset.split("/")[1]
    m = re.search(r"(SHCS|BHCS)_ISO\d+_(M\d+x\d+)", n)
    if m:
        return f"scr_{m.group(2)}" + ("b" if m.group(1) == "BHCS" else "")
    for a, b in (("T-nut_2020_drop-in_", "tnut_"), ("hex_nut_ISO4032_", "nut_"), ("nyloc_nut_DIN985_", "nyloc_"),
                 ("2020_extrusion_400mm", "rail"), ("2020_inside_corner_bracket", "bracket"),
                 ("FlashHobby_M45CHW", "servo_m45"), ("Feetech_FB5311M-360", "servo_fb"), ("disc_horn_25T_aluminium", "horn"),
                 ("bearing_F625ZZ_5x16x5", "bearing"), ("BESSEY_CM34DR_C-clamp", "clamp"), ("load_cell_1kg_bar", "loadcell"),
                 ("lazy_susan_4in", "lazysusan"), ("EL-02_electronics_box_ABS", "ebox"), ("beaker_100mL_PP_EISCO", "beaker"),
                 ("erlenmeyer_250mL_glass", "flask"), ("funnel_EISCO_4in_PP", "funnel"), ("stir_rod_glass_6x150", "stir_rod")):
        if n.startswith(a):
            return b + n[len(a):]
    return n


def main():
    ref = json.load(open(WORK / "ref_instances.json"))
    if OUT.exists():
        shutil.rmtree(OUT)
    (OUT / "parts").mkdir(parents=True)
    instances, printed, counters = [], {}, defaultdict(int)
    by_path = {}

    def add(iid, part, T_ref, src):
        rec = dict(id=iid, part=part, transform=np.round(REF_TO_TASK @ np.asarray(T_ref), 10).tolist())
        instances.append(rec)
        by_path[src] = rec
        return rec

    variant_names = {}
    for m in ref["instances"]:
        p = m["ref_path"]
        T = np.array(m["T"])
        top = p.split("+")[0]
        if m["kind"] == "table":
            continue
        if m["kind"] == "printed":
            pid, v = m["part"], m["variant"]
            if pid == "CAL-02":
                GAPS.append("CAL-02 calibration probe stands loose on the table in the CAD; it is a calibration aid, not part of the bench: left out.")
                continue
            nvar = len(ref["printed_variants"][pid])
            name = pid if nvar == 1 else pid + "ABCD"[v]
            if name not in printed:
                shutil.copy(WORK / "ref_parts" / f"{pid}__v{v}.step", OUT / "parts" / f"{name}.step")
                printed[name] = dict(material="TPU95A" if pid == "GR-03" else "PLA", infill_pct=30, source_component=m["component"])
            # carousel index normalisation (REFERENCE.md): deck, TT-03, TT-04 rotate -22.5 deg
            if pid in ("TT-02", "TT-03", "TT-04"):
                T = rotz_about(CAROUSEL_AXIS, -22.5) @ T
            counters[name] += 1
            n_total = sum(1 for x in ref["instances"] if x["kind"] == "printed" and x["part"] == pid and x["variant"] == v)
            iid = name if n_total == 1 else f"{name}_{counters[name]}"
            add(iid, name, T, p)
            continue
        asset = m["asset"]
        if asset == "hardware/EL-02_electronics_box_ABS":
            GAPS.append("EL-02 electronics box stands loose on the west end of the table in the CAD, with no restraint modelled: left out. "
                        "(The task asks for it to be restrained; the reference does not show how.)")
            continue
        if asset == "labware/graduated_cylinder_100mL_glass":
            GAPS.append("REF-GRAD-CYL-100 stands loose on the table in the CAD (calibration aid): left out.")
            continue
        s = short(asset)
        counters[s] += 1
        add(f"{s}_{counters[s]:02d}", asset, T, p)
    GAPS.append("Carousel deck TT-02, TT-03 and TT-04 rotated -22.5 deg about Z through (807.9, 523.5) to index the pockets, as REFERENCE.md prescribes.")

    # ---- hidden hardware restored from assembly_manifest.json (transforms are Fusion's, not guessed)
    man = json.load(open(REF / "assembly/assembly_manifest.json"))
    n4 = 0
    for o in man["occurrences"]:
        if o["visible"]:
            continue
        p = o["path"]
        T = np.array(o["transform_assembly_mm"], float).reshape(4, 4)
        if p.startswith("TT-04 beaker locator ring:1+SHCS ISO 4762 M4x12"):
            n4 += 1          # hidden in the CAD and without any modelled receiving thread: not restored (TT-04 is located on TT-02)
        elif p.startswith("REF-BEAKERS-TT (100 mL x4):2+ANIM-beaker100"):
            counters["beaker"] += 1
            add(f"beaker_{counters['beaker']:02d}", "labware/beaker_100mL_PP_EISCO", rotz_about(CAROUSEL_AXIS, -22.5) @ T, p)
    GAPS.append(f"The {n4} SHCS M4x12 that hold TT-04 are hidden in the CAD and pass through 5 mm holes in TT-02 with no nut, insert or pilot modelled. "
                "They are NOT restored; TT-04 is declared located on TT-02 (its register measures 0.25 mm of play).")
    GAPS.append("Restored the 4 hidden carousel beakers from assembly_manifest.json transforms, rotated with the carousel index.")

    asm = dict(units="mm", printed_parts=printed, instances=instances)
    json.dump(asm, open(OUT / "assembly.json", "w"), indent=1)
    json.dump({r["id"]: p for p, r in by_path.items()}, open(WORK / "ref_id_to_path.json", "w"), indent=1)
    (OUT / "ADAPTER_GAPS.md").write_text("# Reference adapter: gaps filled\n\n" + "\n".join(f"- {g}" for g in GAPS) + "\n")
    print(len(instances), "instances;", len(printed), "printed parts")


if __name__ == "__main__":
    main()
