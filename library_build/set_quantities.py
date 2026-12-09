"""Set library quantities from the converted reference: what it uses plus one spare (never below the current value)."""
import json, sys
from collections import Counter
from pathlib import Path
PIPE = Path(__file__).resolve().parents[1]
man_p = PIPE / "task/library/library_manifest.json"
man = json.load(open(man_p))
asm = json.load(open(PIPE / "work/reference_submission/assembly.json"))
used = Counter(i["part"] for i in asm["instances"])
# hard task limits (PROMPT section 2): never raised by the "one spare" rule
HARD = {"frame/2020_extrusion_400mm": 8, "actuators/FlashHobby_M45CHW": 2, "actuators/Feetech_FB5311M-360": 1,
        "actuators/disc_horn_25T_aluminium": 3}
for key, cap in HARD.items():
    if used.get(key, 0) > cap:
        raise SystemExit(f"the reference uses {used[key]} x {key}, more than the task allows ({cap})")
    man["parts"][key]["qty_available"] = cap
for key, n in sorted(used.items()):
    e = man["parts"].get(key)
    if e is None or "qty_available" not in e or key in HARD:
        continue
    if e["qty_available"] < n + 1:
        print(f"{key}: qty_available {e['qty_available']} -> {n + 1}")
        e["qty_available"] = n + 1
json.dump(man, open(man_p, "w"), indent=1)
