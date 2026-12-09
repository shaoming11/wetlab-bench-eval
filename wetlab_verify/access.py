"""Stage 2 tool access: the actual L-shaped hex key (and nut driver) against everything already installed.

Public rule implemented here (see PROMPT section 6, Stage 2):
  * the key's driving end sits coaxially in the screw socket at full socket depth;
  * either end may be used: SHORT leg in the socket (long leg is the lever) or LONG leg in the socket (short leg is the lever);
  * the whole key solid must be collision-free against installed geometry over a continuous swing of at least
    MIN_SWING_DEG about its inserted leg (one 60 deg hex index), and from an angle in that window it must pull straight
    back along the inserted leg by (thread engagement + socket depth + WITHDRAW_EXTRA_MM): the backed-out start position;
  * the SHORT leg is straight and must be coaxial with the screw.  The LONG leg has a ball end: it may lean up to
    MAX_TILT_DEG from the screw axis in a fixed direction while it turns;
  * the screw itself is the only part the key may touch.
Angular step is chosen so consecutive key poses overlap (arc step < key across-flats): nothing thinner than the key can be skipped.
"""
from __future__ import annotations
import math
import numpy as np
from . import geom

MIN_SWING_DEG = 60.0
ANG_STEP_DEG = 0.5
WITHDRAW_STEP_MM = 1.0
WITHDRAW_EXTRA_MM = 2.0
MAX_TILT_DEG = 15.0
TILT_SET_DEG = (7.5, 15.0)
TILT_AZIMUTH_STEP_DEG = 30.0


def key_for(lib, drive_af):
    for k, t in lib.tools.items():
        if t["type"] == "hex_key" and abs(t["across_flats"] - drive_af) < 1e-6:
            return k, t
    return None, None


def driver_for(lib, af):
    for k, t in lib.tools.items():
        if t["type"] == "nut_driver" and abs(t["across_flats"] - af) < 1e-6:
            return k, t
    return None, None


def key_pose(sg, tool, end, theta, pull=0.0):
    """world_from_tool for the key at swing angle theta (rad), pulled out `pull` mm along the screw axis."""
    out = -sg["dir"]
    socket = sg["head_top"] + sg["dir"] * sg["socket_depth"] + out * pull
    ref = geom.frame_from_z(socket, out)                      # x,y span the swing plane
    lever = ref[:3, 0] * math.cos(theta) + ref[:3, 1] * math.sin(theta)
    af = tool["across_flats"]
    T = np.eye(4)
    if end == "short":       # short leg in the socket: tool Z = out, tool X = lever
        T[:3, 0], T[:3, 2] = lever, out
        T[:3, 1] = np.cross(out, lever)
        T[:3, 3] = socket
        return T
    # long leg in the socket: tool X = into the screw (dir), tool -Z = lever
    x, z = sg["dir"], -lever
    T[:3, 0], T[:3, 1], T[:3, 2] = x, np.cross(z, x), z
    tip_local = np.array([tool["long_leg"] - af / 2, 0.0, tool["short_leg"] - af / 2])
    T[:3, 3] = socket - T[:3, :3] @ tip_local
    return T


def _near(obstacles, centre, radius):
    out = []
    for o in obstacles:
        b = o.bounds
        d = np.maximum(0, np.maximum(b[0] - centre, centre - b[1]))
        if np.linalg.norm(d) <= radius:
            out.append(o)
    return out


def swing_scan(sg, tool, tool_bvh, end, obstacles):
    """Return (free mask over angles, angles in deg)."""
    reach = tool["long_leg"] + tool["short_leg"] + 5
    near = _near(obstacles, sg["head_top"], reach)
    n = int(round(360 / ANG_STEP_DEG))
    free = np.ones(n, bool)
    obj = geom.fcl_obj(tool_bvh)
    blockers = {}
    for i in range(n):
        geom.fcl_set(obj, key_pose(sg, tool, end, math.radians(i * ANG_STEP_DEG)))
        for o in near:
            if geom.fcl_collide(obj, o.obj):
                free[i] = False
                blockers[o.id] = blockers.get(o.id, 0) + 1
                break
    return free, near, blockers


def windows(free):
    """Contiguous free windows on a circle: list of (start_index, length)."""
    n = len(free)
    if free.all():
        return [(0, n)]
    out, i = [], 0
    start = int(np.argmin(free))          # a blocked index
    k = 0
    while k < n:
        j = (start + k) % n
        if free[j]:
            run = 0
            while k + run < n and free[(start + k + run) % n]:
                run += 1
            out.append((j, run))
            k += run
        else:
            k += 1
    return out


def withdraw_clear(sg, tool, tool_bvh, end, theta, near, dist):
    obj = geom.fcl_obj(tool_bvh)
    s = WITHDRAW_STEP_MM
    while s <= dist + 1e-9:
        geom.fcl_set(obj, key_pose(sg, tool, end, theta, pull=s))
        for o in near:
            if geom.fcl_collide(obj, o.obj):
                return False, o.id, s
        s += WITHDRAW_STEP_MM
    return True, None, None


def tilted(sg, tilt_deg, azimuth_deg):
    """Copy of the screw geometry with the key axis leaned about the socket bottom."""
    socket = sg["head_top"] + sg["dir"] * sg["socket_depth"]
    ref = geom.frame_from_z(socket, -sg["dir"])
    lean = ref[:3, 0] * math.cos(math.radians(azimuth_deg)) + ref[:3, 1] * math.sin(math.radians(azimuth_deg))
    out = -sg["dir"] * math.cos(math.radians(tilt_deg)) + lean * math.sin(math.radians(tilt_deg))
    t = dict(sg)
    t["dir"] = -out
    t["head_top"] = socket - t["dir"] * sg["socket_depth"]
    return t


def _one(sg, tool, bvh, end, obstacles, pull_dist):
    free, near, blockers = swing_scan(sg, tool, bvh, end, obstacles)
    wins = sorted(windows(free), key=lambda w: -w[1])
    swing = wins[0][1] * ANG_STEP_DEG if wins else 0.0
    ok_w, w_block = False, None
    if wins and swing >= MIN_SWING_DEG:
        for (st, ln) in wins[:3]:
            if ln * ANG_STEP_DEG < MIN_SWING_DEG:
                break
            for frac in (0.5, 0.25, 0.75, 0.05, 0.95):
                th = math.radians(((st + frac * ln) % len(free)) * ANG_STEP_DEG)
                ok, bid, s = withdraw_clear(sg, tool, bvh, end, th, near, pull_dist)
                if ok:
                    ok_w = True
                    break
                w_block = (bid, s)
            if ok_w:
                break
    top = sorted(blockers.items(), key=lambda kv: -kv[1])[:3]
    return dict(max_swing_deg=round(swing, 1), free_total_deg=round(float(free.sum()) * ANG_STEP_DEG, 1), withdraw_ok=ok_w,
                withdraw_blocker=w_block, blockers=[b for b, _ in top], passed=bool(swing >= MIN_SWING_DEG and ok_w))


def key_access(sg, lib, obstacles, bvh_cache, engagement=0.0):
    """Measure access for both key ends. Returns dict with the best end."""
    key, tool = key_for(lib, sg["key"])
    if key is None:
        raise RuntimeError(f"toolkit has no hex key for drive {sg['key']} mm")
    if key not in bvh_cache:
        bvh_cache[key] = geom.fcl_bvh(lib.tool_mesh(key))
    bvh = bvh_cache[key]
    pull = min(max(engagement, 0.0), sg["L"]) + sg["socket_depth"] + WITHDRAW_EXTRA_MM
    res = dict(tool=key, ends={}, withdraw_mm=round(pull, 2))
    for end in ("short", "long"):
        r = _one(sg, tool, bvh, end, obstacles, pull)
        r["tilt_deg"] = 0.0
        if end == "long" and not r["passed"]:
            done = False
            for tilt in TILT_SET_DEG:
                az = 0.0
                while az < 360.0 - 1e-9:
                    rt = _one(tilted(sg, tilt, az), tool, bvh, end, obstacles, pull)
                    if rt["passed"]:
                        rt.update(tilt_deg=tilt, tilt_azimuth_deg=az)
                        r, done = rt, True
                        break
                    az += TILT_AZIMUTH_STEP_DEG
                if done:
                    break
        res["ends"][end] = r
    best = max(("short", "long"), key=lambda e: (res["ends"][e]["passed"], res["ends"][e]["max_swing_deg"]))
    res["best_end"] = best
    res["passed"] = res["ends"][best]["passed"]
    res["max_swing_deg"] = res["ends"][best]["max_swing_deg"]
    return res
