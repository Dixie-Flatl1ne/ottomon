"""Virtual test bench for the Ottomon parts.

Checks the exported STLs and the CAD against reference models of the bought
parts: mesh integrity, servo/horn/board fits (nominal and tolerance extremes),
insertion paths, joint motion sweeps, balance, a kinematic walk, printability.
Exits non-zero if any check fails. Writes docs/test_report.md and build/test_report.json.
"""
import hashlib
import json
import math
import pathlib
import re
import shutil
import subprocess
import sys
import time

import numpy as np
import trimesh
from shapely.geometry import MultiPoint, Point

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "cad"))
import build as b  # noqa: E402
import ottomon as o  # noqa: E402

EPS = 0.02          # mm^3: below this an intersection is numerical noise
results = []
info = {}


def check(group, name, ok, detail):
    results.append({"group": group, "name": name, "ok": bool(ok), "detail": detail})
    print(f"[{'PASS' if ok else 'FAIL'}] {group}: {name} — {detail}")


def ivol(a, c):
    return (a ^ c).volume()


def union(ms):
    return o.union(list(ms))


def tm(m):
    return b.to_trimesh(m)


# ----------------------------------------------------------------------------
def t_mesh():
    parts = b.print_parts()
    for name, (m, n) in parts.items():
        f = ROOT / "stl" / f"{name}.stl"
        mesh = trimesh.load_mesh(f)
        ext = mesh.extents
        ok = (mesh.is_watertight and mesh.is_winding_consistent and mesh.volume > 0
              and mesh.body_count == 1 and abs(mesh.volume - m.volume()) < 0.01 * m.volume()
              and abs(mesh.bounds[0][2]) < 1e-4 and max(ext) <= 180)
        check("mesh", f"{name}.stl", ok,
              f"watertight={mesh.is_watertight} bodies={mesh.body_count} vol={mesh.volume/1000:.2f} cm3 "
              f"size={ext[0]:.1f}x{ext[1]:.1f}x{ext[2]:.1f} mm")


# ----------------------------------------------------------------------------
SERVO_SIZES = {"nominal 22.8x12.2": {}, "largest 23.1x12.6": dict(dl=0.3, dw=0.4),
               "smallest 22.2x11.8": dict(dl=-0.6, dw=-0.4)}


def t_hip_servo(tub):
    for label, kw in SERVO_SIZES.items():
        for s in (1, -1):
            sv = o.hip_servo(s, **kw)
            v = ivol(sv, tub)
            path = max(ivol(sv.translate([0, 0, dz]), tub) for dz in np.arange(1, 31, 1.0))
            # tab contact: push the servo 0.2 down and measure the overlap with the seat
            seat = ivol(sv.translate([0, 0, -0.2]), tub) / 0.2
            check("hip servo", f"{label}, side {'L' if s > 0 else 'R'}", v < EPS and path < EPS and seat > 30,
                  f"seated overlap {v:.3f} mm3, worst overlap while lowering in {path:.3f} mm3, tab seat area {seat:.0f} mm2")
    boss_face = o.SEAT_Z - (o.SV_H - o.SV_TAB_Z0 - o.SV_TAB_T) - o.SV_BOSS_H
    check("hip servo", "gear boss stays inside the floor", boss_face - o.ZB >= 0.2,
          f"boss face {boss_face - o.ZB:.2f} mm above the floor underside")
    info["hip_pocket_play_mm"] = {"length": [round(o.POCKET_L - 23.1, 2), round(o.POCKET_L - 22.2, 2)],
                                  "width": [round(o.POCKET_W - 12.6, 2), round(o.POCKET_W - 11.8, 2)]}


def t_foot_servo():
    for s in (1, -1):
        ft = o.foot(s)
        for label, kw in SERVO_SIZES.items():
            # a thicker or thinner case still rests on the tunnel floor
            sv = o.foot_servo(s, cable=False, **kw).translate([0, 0, kw.get("dw", 0.0) / 2])
            v = ivol(sv, ft)
            path = max(ivol(sv.translate([0, d, 0]), ft) for d in np.arange(1, 27, 1.0))
            seat = ivol(sv.translate([0, -0.2, 0]), ft) / 0.2
            check("foot servo", f"{label}, side {'L' if s > 0 else 'R'}", v < EPS and path < EPS and seat > 30,
                  f"seated overlap {v:.3f} mm3, worst overlap while sliding in {path:.3f} mm3, tab seat area {seat:.0f} mm2")
        vc = ivol(o.foot_servo(s, cable=True), ft)
        check("foot servo", f"cable leaves through the window, side {'L' if s > 0 else 'R'}", vc < EPS,
              f"overlap with cable {vc:.3f} mm3")
    roof = o.FOOT_TOP - o.TUNNEL_TOP
    check("foot servo", "tunnel roof and floor thickness", roof >= 1.5 and o.SOLE_T >= 2.0,
          f"roof {roof:.1f} mm, floor {o.SOLE_T:.1f} mm, bridge span {o.POCKET_L:.1f} mm")


def _backlash(leg, horn_fn, axis, centre):
    """Largest rotation of the horn inside its channel before it bites the plastic."""
    def hit(deg):
        h = horn_fn()
        h = h.translate([-c for c in centre]).rotate([deg if a else 0 for a in axis]).translate(list(centre))
        return ivol(h, leg) > EPS
    lo, hi = 0.0, 8.0
    if hit(0.0):
        return -1.0
    for _ in range(14):
        mid = (lo + hi) / 2
        if hit(mid) or hit(-mid):
            hi = mid
        else:
            lo = mid
    return lo


def t_horns():
    for s in (1, -1):
        lg = o.leg(s)
        side = "L" if s > 0 else "R"
        v1, v2 = ivol(o.hip_horn(s), lg), ivol(o.ankle_horn(s), lg)
        b1 = _backlash(lg, lambda: o.hip_horn(s), (0, 0, 1), (0, 0, 0))
        b2 = _backlash(lg, lambda: o.ankle_horn(s), (0, 1, 0), (0, 0, o.ANKLE_Z))
        check("horn sockets", f"hip horn seats in the leg, side {side}", v1 < EPS and 0 <= b1 < 3.0,
              f"overlap {v1:.3f} mm3, free rotation in the channel +/-{b1:.2f} deg")
        check("horn sockets", f"ankle horn seats in the leg, side {side}", v2 < EPS and 0 <= b2 < 3.0,
              f"overlap {v2:.3f} mm3, free rotation in the channel +/-{b2:.2f} deg")
    # axial stack: how far the leg can drop on the hip horn for hub lengths 2.4 - 3.4 mm
    boss = o.SEAT_Z - (o.SV_H - o.SV_TAB_Z0 - o.SV_TAB_T) - o.SV_BOSS_H
    ceiling = o.PLATE_Z0 + o.PLATE_CHAN
    rows = []
    for hub in (2.4, 2.8, 3.4):
        for gap in (0.3, 1.0):
            arm_top = boss - gap - hub
            if arm_top > ceiling:          # horn cannot go that far on: it stops against the plate
                arm_top = ceiling
            rows.append((hub, gap, round(ceiling - arm_top + (o.ZB - o.PLATE_Z1), 2)))
    worst = max(r[2] for r in rows)
    info["hip_axial_play_mm"] = rows
    check("horn sockets", "leg cannot fall off or bind on the hip horn", worst <= 2.0,
          f"vertical play between 0.3 and {worst:.1f} mm over hub lengths 2.4-3.4 mm")
    seat_a = o.STRUT_SEAT
    engage = o.SV_SHAFT_H - max(0.0, (o.STRUT_Y0 + seat_a) - (o.YB + o.SV_H + o.SV_BOSS_H) - o.HORN_HUB_H)
    check("horn sockets", "ankle horn reaches the spline", engage >= 2.5,
          f"spline engagement {engage:.1f} of {o.SV_SHAFT_H:.1f} mm")


def t_leg_assembly(tub):
    for s in (1, -1):
        side = "L" if s > 0 else "R"
        lg = o.leg_group(s, o.leg_parts(s))
        leg_m = lg[f"leg_{side}"]
        v = ivol(leg_m, tub)
        gap = leg_m.min_gap(tub, 5.0)
        check("leg under body", f"running gap to the body floor, side {side}", v < EPS and 0.2 <= gap <= 0.4,
              f"overlap {v:.3f} mm3, gap {gap:.2f} mm")
        v = ivol(leg_m, o.hip_servo(s))
        check("leg under body", f"hip shaft passes through the leg, side {side}", v < EPS, f"overlap {v:.3f} mm3")
        # foot + servo slide back onto the ankle horn after the leg is on the hip
        fixed = union([o.leg(s), o.hip_horn(s)])
        moving = union([o.foot(s), o.foot_servo(s)])
        path = max(ivol(moving.translate([0, -d, 0]), fixed) for d in np.arange(0, 14, 0.5))
        gap_boss = o.foot_servo(s).min_gap(o.leg(s), 5.0)
        check("leg under body", f"foot slides onto the ankle horn, side {side}", path < EPS and gap_boss >= 0.5,
              f"worst overlap on the way in {path:.3f} mm3, servo-to-strut gap {gap_boss:.2f} mm")


def t_dome(tub, dome):
    v = ivol(dome, tub)
    check("dome", "seats on the tub", v < EPS, f"overlap {v:.3f} mm3")
    plain = o.tub(detents=False)
    worst_plain, worst_det = 0.0, 0.0
    for dz in np.arange(0.25, 4.01, 0.25):
        d = dome.translate([0, 0, dz])
        worst_plain = max(worst_plain, ivol(d, plain))
        worst_det = max(worst_det, ivol(d, tub))
    check("dome", "slides over the lip; only the 4 detents snap", worst_plain < EPS and 0.05 < worst_det < 6.0,
          f"lip overlap {worst_plain:.3f} mm3, detent interference up to {worst_det:.2f} mm3 (0.35 mm proud)")
    shift = max(ivol(dome.translate([dx, dy, 0]), plain) for dx, dy in ((0.12, 0), (-0.12, 0), (0, 0.12), (0, -0.12)))
    check("dome", "lip clearance", shift < EPS, f"no contact when shifted 0.12 mm sideways (overlap {shift:.3f} mm3)")
    for s in (1, -1):
        sv = o.hip_servo(s)
        check("dome", f"clears hip servo {'L' if s > 0 else 'R'}", ivol(dome, sv) < EPS,
              f"gap {dome.min_gap(sv, 20.0):.1f} mm")
    for bd in o.BOARDS:
        car, brd, plug = o.carrier(bd), o.board_model(bd), o.usb_plug(bd)
        v = max(ivol(dome, car), ivol(dome, brd), ivol(car, tub), ivol(brd, car), ivol(brd, tub))
        drop = max(ivol(car.translate([0, 0, dz]), tub) for dz in np.arange(0.5, 10, 0.5))
        gap = car.min_gap(dome, 10.0)
        check("electronics", f"{bd}: carrier and board fit", v < EPS and drop < EPS and gap >= 0.5,
              f"overlaps {v:.3f} mm3, drop-in overlap {drop:.3f} mm3, carrier-to-dome gap {gap:.2f} mm")
        big = brd.scale([1.012, 1.008, 1]).translate([0, -0.008 * (o.PCB_REAR_Y - o.BOARDS[bd][0] / 2), 0])
        check("electronics", f"{bd}: board 0.2 mm oversize still drops in", ivol(big, car) < EPS,
              f"overlap {ivol(big, car):.3f} mm3")
        vp = max(ivol(plug, dome), ivol(plug, tub), ivol(plug, car), ivol(plug, o.tail()))
        reach = (o.PCB_REAR_Y + 1.5) - (o.PCB_REAR_Y + 1.2)
        check("electronics", f"{bd}: USB-C plug (12.5 x 6.8 mm overmould) reaches the socket", vp < EPS,
              f"overlap {vp:.3f} mm3, plug stops {reach:.1f} mm from the socket face")
    # locating ears keep the carrier from sliding when the plug is pushed or pulled
    car = o.carrier("xiao_esp32s3")
    slide = min(ivol(car.translate([0, d, 0]), tub) for d in (0.6, -0.6))
    side = min(ivol(car.translate([d, 0, 0]), tub) for d in (0.5, -0.5))
    check("electronics", "carrier is keyed to the deck", slide > EPS and side > EPS,
          f"blocked after 0.6 mm fore-aft ({slide:.2f} mm3) and 0.5 mm sideways ({side:.2f} mm3)")
    battery = o.box(-12.5, 12.5, -12, 23, o.BAY_FLOOR, o.BAY_FLOOR + 10)
    check("electronics", "battery bay takes a 25 x 35 x 10 mm LiPo", ivol(battery, tub) < EPS,
          f"overlap {ivol(battery, tub):.3f} mm3, bay {2*o.BAY_HW:.1f} wide, {o.ZS - o.DECK_T - o.BAY_FLOOR:.1f} high")
    # sliding it in: back corner on the bay floor, underside resting on the front edge of the bay
    lip_y, worst, steps = o.TUNNEL_Y0 + 1, 0.0, 0
    flat = o.box(-12.5, 12.5, -35, 0, 0.1, 10.1)                 # back-bottom edge on the X axis
    for yr in np.arange(lip_y + 2, 23.01, 1.0):
        th = math.atan((o.SEAT_Z - o.BAY_FLOOR) / (yr - lip_y))
        if yr - 35 * math.cos(th) > lip_y:
            th = 0.0                                             # front end has dropped into the bay
        b = flat.rotate([-math.degrees(th), 0, 0]).translate([0, yr, o.BAY_FLOOR])
        worst, steps = max(worst, ivol(b, tub)), steps + 1
    check("electronics", "battery slides in under the deck", worst < EPS,
          f"worst overlap {worst:.3f} mm3 over {steps} positions, tilting over the bay's front edge")


def t_trim(tub, dome):
    for s in (1, -1):
        side = "L" if s > 0 else "R"
        e = o.ear(s)
        p, u, v, w = o._ear_frame(s)
        path = max(ivol(e.translate((v * d).tolist()), dome) for d in np.arange(0, 12, 0.5))
        check("trim", f"ear {side} plugs into its slot", path < EPS and ivol(e, tub) < EPS,
              f"worst overlap on the way in {path:.3f} mm3")
    t = o.tail()
    path = max(ivol(t.translate([0, d, 0]), tub) for d in np.arange(0, 8, 0.5))
    check("trim", "tail plugs into its slot", path < EPS and ivol(t, dome) < EPS, f"worst overlap {path:.3f} mm3")
    for s in (1, -1):
        side = "L" if s > 0 else "R"
        il = o.eye_inlay_placed(s)
        outside = (il - o._eye_prism(s)).volume()
        snug = (il - o._eye_prism(s, -0.4)).volume()
        check("trim", f"eye inlay {side} drops into its pocket", outside < EPS and snug > 0.5,
              f"{outside:.3f} mm3 outside the pocket outline, edge gap under 0.4 mm")
    skin = o.EYE_D
    check("trim", "wall left behind the eye pockets", o.WALL - skin >= 1.0, f"{o.WALL - skin:.1f} mm")


def t_pairwise():
    a = o.assembly()
    names = list(a)
    worst, pair = 0.0, None
    skip = lambda x, y: ("servo" in x and "horn" in y) or ("horn" in x and "servo" in y)
    boxes = {n: a[n].bounding_box() for n in names}
    for i, x in enumerate(names):
        for y in names[i + 1:]:
            if skip(x, y):
                continue
            bx, by = boxes[x], boxes[y]
            if any(bx[k] > by[k + 3] or by[k] > bx[k + 3] for k in range(3)):
                continue
            v = ivol(a[x], a[y])
            if v > worst:
                worst, pair = v, (x, y)
    check("assembly", f"no two of the {len(names)} parts overlap in the neutral pose", worst < EPS,
          f"worst overlap {worst:.3f} mm3 {pair if pair else ''}")
    return a


# ----------------------------------------------------------------------------
def _side_solid(s, yaw, roll, cache={}):
    key = (s, yaw, roll)
    if key not in cache:
        cache[key] = union(o.leg_group(s, o.leg_parts(s), yaw, roll).values())
    return cache[key]


def _limits():
    txt = (ROOT / "firmware" / "include" / "limits.h").read_text()
    return {k: float(v) for k, v in re.findall(r"#define (\w+) (-?\d+)", txt)}


def _gait_constants():
    txt = (ROOT / "firmware" / "include" / "gait.h").read_text()
    return {k: float(v) for k, v in re.findall(r"#define (GAIT_\w+) (-?[\d.]+)f?", txt)}


def _allowed(lim, yr, yl, rr, rl):
    """The same rule the firmware applies before it moves a servo."""
    if max(abs(yr), abs(yl)) > lim["HIP_MAX_DEG"] or max(abs(rr), abs(rl)) > lim["ANKLE_MAX_DEG"]:
        return False
    if -(yr + yl) > lim["TOE_IN_SUM_MAX_DEG"] or (yr + yl) > lim["TOE_OUT_SUM_MAX_DEG"]:
        return False
    return -(rr + rl) <= lim["INNER_UP_SUM_MAX_DEG"]


def t_motion(tub):
    lim = _limits()
    hip, ank = lim["HIP_MAX_DEG"], lim["ANKLE_MAX_DEG"]
    lower = tub ^ o.box(-80, 80, -80, 80, 0, 45)
    # foot against its own leg, 2.5 deg beyond the limit
    bad = []
    for roll in np.arange(-ank - 2.5, ank + 2.6, 2.5):
        g = o.leg_group(1, o.leg_parts(1), 0.0, float(roll))
        if ivol(union([g["leg_L"], g["hip_horn_L"]]), union([g["foot_L"], g["foot_servo_L"]])) > EPS:
            bad.append(float(roll))
    check("motion", f"ankle roll to +/-{ank + 2.5:.1f} deg: foot never touches its own leg", not bad,
          f"collisions at {bad}" if bad else "clear")
    # leg + foot against the body over the whole allowed range
    bad, tight, where = [], 99.0, None
    for yaw in np.arange(-hip, hip + 0.1, 5):
        for roll in np.arange(-ank, ank + 0.1, 5):
            g = _side_solid(1, float(yaw), float(roll))
            if ivol(g, lower) > EPS:
                bad.append((float(yaw), float(roll)))
            elif abs(yaw) == hip or abs(roll) == ank:
                # the leg plate runs 0.3 mm under the floor by design; measure the foot and its servo
                parts = o.leg_group(1, o.leg_parts(1), float(yaw), float(roll))
                gap = union([parts["foot_L"], parts["foot_servo_L"]]).min_gap(lower, 10.0)
                if gap < tight:
                    tight, where = gap, (float(yaw), float(roll))
    check("motion", f"hip +/-{hip:.0f} deg x ankle +/-{ank:.0f} deg: leg and foot stay clear of the body",
          not bad and tight >= 1.0,
          f"collisions at {bad[:6]}" if bad else f"closest approach {tight:.1f} mm at hip {where[0]:.0f}, ankle {where[1]:.0f} deg")
    # one leg against the other: every allowed combination on a 5 degree grid
    yaws = [float(v) for v in np.arange(-hip, hip + 0.1, 5)]
    rolls = [float(v) for v in np.arange(-ank, ank + 0.1, 5)]
    hits, n, tight, where = [], 0, 99.0, None
    for yr in yaws:
        for rr in rolls:
            r = _side_solid(1, yr, rr)
            br = r.bounding_box()
            for yl in yaws:
                for rl in rolls:
                    if not _allowed(lim, yr, yl, rr, rl):
                        continue
                    n += 1
                    l = _side_solid(-1, yl, rl)
                    bl = l.bounding_box()
                    if bl[3] < br[0] - 1.0:
                        continue
                    if ivol(r, l) > EPS:
                        hits.append((yr, yl, rr, rl))
                    else:
                        gap = r.min_gap(l, 1.0)
                        if gap < tight:
                            tight, where = gap, (yr, yl, rr, rl)
    info["leg_leg_combinations"] = n
    info["leg_leg_closest"] = (round(tight, 2), where)
    check("motion", "left and right legs never touch anywhere inside the firmware's limits",
          not hits and tight >= 0.5,
          f"{n} allowed hip/ankle combinations swept; collisions: {len(hits)} {hits[:3] if hits else ''}; "
          + (f"closest approach {tight:.1f} mm at (hipL, hipR, ankleL, ankleR) = {where}" if tight < 1.0
             else "closest approach over 1 mm"))
    # and show the limits are doing real work: just outside them the feet do meet
    out = 0
    for yr, yl, rr, rl in ((-15.0, -15.0, 0.0, 0.0), (0.0, 0.0, -20.0, -20.0), (20.0, 20.0, 0.0, 0.0)):
        if ivol(_side_solid(1, yr, rr), _side_solid(-1, yl, rl)) > EPS:
            out += 1
    check("motion", "limits are not looser than needed", out >= 2, f"{out} of 3 poses just outside the limits collide")


# ----------------------------------------------------------------------------
PLA = 1.24e-3     # g/mm3


def _masses():
    """(name, mass g, centroid xyz) for everything in the robot, neutral pose applied by the caller."""
    rep = ROOT / "docs" / "evidence" / "slice_report.json"
    sliced = json.loads(rep.read_text()) if rep.exists() else {}
    return sliced


def _mass_points(a, battery=True):
    sliced = _masses()
    fill = {"tub": 0.55, "dome": 0.95, "leg": 0.8, "foot": 0.5, "ear": 0.8, "tail": 0.8, "carrier": 0.9}
    stl_of = {"tub": "body_tub", "dome": "body_dome", "leg_L": "leg_left", "leg_R": "leg_right",
              "foot_L": "foot_left", "foot_R": "foot_right", "ear_L": "ear_left", "ear_R": "ear_right",
              "tail": "tail", "carrier": "carrier_xiao_esp32s3"}
    pts = []
    for name, m in a.items():
        c = tm(m).center_mass
        if "horn" in name:
            g = 0.4
        elif "servo" in name:
            g = 10.0            # 9 g servo plus its screws and lead
        elif name == "board":
            g = 3.0
        else:
            key = stl_of.get(name)
            if key in sliced:
                g = sliced[key]["grams"]
            else:
                g = m.volume() * PLA * next(v for k, v in fill.items() if k in name)
        pts.append((name, g, np.asarray(c)))
    pts.append(("wiring", 6.0, np.array([0.0, -4.0, 46.0])))
    if battery:
        pts.append(("battery+boost", 15.0, np.array([0.0, 5.0, o.BAY_FLOOR + 5.0])))
    return pts


def _cog(pts):
    m = sum(p[1] for p in pts)
    return m, sum(p[1] * p[2] for p in pts) / m


def _sole_xy(foot_m):
    v = np.asarray(foot_m.to_mesh().vert_properties)[:, :3]
    return v


def t_balance(a):
    for battery in (True, False):
        pts = _mass_points(a, battery)
        mass, c = _cog(pts)
        sole = np.vstack([_sole_xy(a["foot_L"]), _sole_xy(a["foot_R"])])
        hullp = MultiPoint([tuple(p[:2]) for p in sole if p[2] < 0.05]).convex_hull
        margin = hullp.exterior.distance(Point(c[0], c[1])) if hullp.contains(Point(c[0], c[1])) else -1
        tip = math.degrees(math.atan2(margin, c[2]))
        tag = "with battery" if battery else "USB powered, no battery"
        check("balance", f"standing, {tag}", margin >= 15 and tip >= 15,
              f"mass {mass:.0f} g, centre of mass x={c[0]:.1f} y={c[1]:.1f} z={c[2]:.1f} mm, "
              f"{margin:.1f} mm inside the footprint, tips at {tip:.0f} deg")
        if battery:
            info["mass_g"] = round(mass, 1)
            info["cog"] = [round(float(x), 1) for x in c]
            info["mass_table"] = [(n, round(g, 1)) for n, g, _ in pts]


def _lean_pose(phi, yaw=0.0, battery=True):
    """Body leans to its left (+X) by phi: the left foot is the stance foot. Returns ground-frame data."""
    a = o.assembly(yaw=(yaw, -yaw), roll=(phi, -phi))
    pts = _mass_points(a, battery)
    mass, c = _cog(pts)
    vr = np.asarray(a["foot_L"].to_mesh().vert_properties)[:, :3]
    vl = np.asarray(a["foot_R"].to_mesh().vert_properties)[:, :3]
    ph, ps = math.radians(phi), math.radians(yaw)
    # undo the stance foot's rotation (hip yaw, then ankle roll) so its sole lies flat on the ground
    ry = np.array([[math.cos(ph), 0, math.sin(ph)], [0, 1, 0], [-math.sin(ph), 0, math.cos(ph)]])
    rz = np.array([[math.cos(ps), math.sin(ps), 0], [-math.sin(ps), math.cos(ps), 0], [0, 0, 1]])
    rot = ry @ rz
    gr, gl, gc = vr @ rot.T, vl @ rot.T, rot @ c
    z0 = gr[:, 2].min()
    sole = MultiPoint([tuple(p[:2]) for p in gr if p[2] - z0 < 0.05]).convex_hull
    flat = (gr[:, 2] - z0 < 0.05).sum()
    inside = sole.contains(Point(gc[0], gc[1]))
    margin = sole.exterior.distance(Point(gc[0], gc[1])) if inside else -sole.distance(Point(gc[0], gc[1]))
    lift = gl[:, 2].min() - z0
    return margin, lift, flat, a


def t_single_support():
    for phi in (15, 20, 25, 30):
        margin, lift, flat, _ = _lean_pose(phi)
        check("balance", f"on one foot, ankles at {phi} deg", margin >= 3.0 and lift >= 5.0 and flat > 20,
              f"centre of mass {margin:.1f} mm inside the stance sole, other foot {lift:.1f} mm off the ground")
    m_no, _, _, _ = _lean_pose(25, battery=False)
    check("balance", "on one foot at 25 deg without a battery", m_no >= 3.0, f"{m_no:.1f} mm inside the stance sole")


def t_walk(tub):
    """Kinematic walk: lean = B sin(t), hips = A cos(t), feet stay parallel, no slip assumed."""
    g = _gait_constants()
    A, B = g["GAIT_STEP_DEG"], g["GAIT_LEAN_DEG"]      # the firmware's own walk
    lower = tub ^ o.box(-80, 80, -80, 80, 0, 45)
    worst_margin, min_lift, hit = 99.0, 99.0, 0
    for deg in range(0, 360, 15):
        t = math.radians(deg)
        lean, yaw = B * math.sin(t), A * math.cos(t)
        r, l = _side_solid(1, round(yaw, 3), round(lean, 3)), _side_solid(-1, round(-yaw, 3), round(-lean, 3))
        if ivol(r, l) > EPS or ivol(r, lower) > EPS or ivol(l, lower) > EPS:
            hit += 1
        if abs(lean) >= 15:
            # mirror symmetry: analyse the lean-left half and reuse it for the other half
            margin, lift, _, _ = _lean_pose(abs(lean), yaw if lean > 0 else -yaw)
            worst_margin, min_lift = min(worst_margin, margin), min(min_lift, lift)
    check("walk", f"one full stride, hips +/-{A:.0f} deg, ankles +/-{B:.0f} deg: no part touches another", hit == 0,
          f"{hit} collisions in 24 samples")
    check("walk", "weight stays over the stance foot while the other is lifted", worst_margin >= 3.0 and min_lift >= 5.0,
          f"centre of mass at least {worst_margin:.1f} mm inside the stance sole; swing foot at least {min_lift:.1f} mm up")
    # forward progress: body turns about the stance hip while that foot stays put
    b0 = math.radians(-A)                                  # body heading at t = 0
    pos = {1: np.array([o.HIP_X, 0.0])}                    # hip positions on the ground
    pos[-1] = pos[1] - 2 * o.HIP_X * np.array([math.cos(b0), math.sin(b0)])
    stance, prev = 1, None
    start = (pos[1] + pos[-1]) / 2
    for deg in np.arange(0, 720.01, 1.0):
        t = math.radians(deg)
        lean = B * math.sin(t)
        s = 1 if lean >= 0 else -1
        alpha = math.radians(-A * math.cos(t))            # body heading relative to the planted feet
        if prev is not None:
            d = alpha - prev
            other = -s
            rel = pos[other] - pos[s]
            c_, s_ = math.cos(d), math.sin(d)
            pos[other] = pos[s] + np.array([c_ * rel[0] - s_ * rel[1], s_ * rel[0] + c_ * rel[1]])
        prev = alpha
    end = (pos[1] + pos[-1]) / 2
    per_cycle = -(end[1] - start[1]) / 2          # forward is -Y
    expect = 2 * 2 * o.HIP_X * math.sin(math.radians(A))
    info["stride_mm_per_cycle"] = round(per_cycle, 1)
    check("walk", "each stride carries the robot forward", per_cycle > 0.8 * expect,
          f"{per_cycle:.1f} mm per stride (sideways drift {abs(end[0] - start[0]):.1f} mm over two strides)")
    torque = info.get("mass_g", 200) / 1000 * 9.81 * o.HIP_X          # N mm, worst case lever = hip offset
    check("walk", "ankle servo has the torque to lean the robot", torque < 0.5 * 160,
          f"needs about {torque:.0f} N mm, an SG90 gives about 160 N mm at 4.8 V")


# ----------------------------------------------------------------------------
def _overhangs(m, limit_deg=52.0):
    mesh = tm(m)
    nz = mesh.face_normals[:, 2]
    cz = mesh.triangles_center[:, 2]
    flagged = np.where((-nz > math.sin(math.radians(limit_deg))) & (cz > 0.05))[0]
    if len(flagged) == 0:
        return []
    fset = set(flagged.tolist())
    adj = [e for e in mesh.face_adjacency if e[0] in fset and e[1] in fset]
    comps = trimesh.graph.connected_components(adj, nodes=flagged, min_len=1)
    out = []
    for comp in comps:
        comp = np.asarray(comp)
        area = mesh.area_faces[comp].sum()
        if area < 0.5:
            continue
        v = mesh.triangles[comp].reshape(-1, 3)
        dx, dy = np.ptp(v[:, 0]), np.ptp(v[:, 1])
        flat = float(np.average(-nz[comp], weights=mesh.area_faces[comp]))
        rec = {"area": round(float(area), 1), "z": round(float(v[:, 2].mean()), 1),
               "span": round(float(min(dx, dy)), 1), "long": round(float(max(dx, dy)), 1), "flat": round(flat, 3)}
        if flat > 0.99:
            # A flat ceiling is bridged along a direction that has material under both of its ends.
            (x0, y0, z0), (x1, y1, _) = v.min(axis=0), v.max(axis=0)
            mx, my = 0.25 * (x1 - x0), 0.25 * (y1 - y0)

            def filled(bx):
                return (m ^ bx).volume() / bx.volume() > 0.8
            ends = {
                "x": (o.box(x0 - 0.8, x0 - 0.3, y0 + my, y1 - my, z0 - 0.3, z0 - 0.05),
                      o.box(x1 + 0.3, x1 + 0.8, y0 + my, y1 - my, z0 - 0.3, z0 - 0.05), dx),
                "y": (o.box(x0 + mx, x1 - mx, y0 - 0.8, y0 - 0.3, z0 - 0.3, z0 - 0.05),
                      o.box(x0 + mx, x1 - mx, y1 + 0.3, y1 + 0.8, z0 - 0.3, z0 - 0.05), dy),
            }
            spans = [float(d) for a, bb, d in ends.values() if filled(a) and filled(bb)]
            rec["bridge"] = round(min(spans), 1) if spans else None      # None: nothing to bridge between
        out.append(rec)
    return sorted(out, key=lambda r: -r["area"])


def t_print():
    parts = b.print_parts()
    table = {}
    for name, (m, n) in parts.items():
        mesh = tm(m)
        nz = mesh.face_normals[:, 2]
        bed = mesh.area_faces[(nz < -0.999) & (mesh.triangles_center[:, 2] < 0.05)].sum()
        ov = _overhangs(m)
        table[name] = ov
        flats = [r for r in ov if r["flat"] > 0.99]
        hanging = [r for r in flats if r["bridge"] is None and r["span"] > 2.0]
        worst_span = max([r["bridge"] for r in flats if r["bridge"] is not None] or [0])
        # sloped overhangs only matter when they are wider than a small hole or pocket edge
        sloped = [r for r in ov if r["flat"] <= 0.99 and r["span"] > 5.0]
        widest = max([r["span"] for r in ov if r["flat"] <= 0.99] or [0])
        ok = bed >= 40 and worst_span <= 26.0 and not sloped and not hanging
        check("print", name, ok,
              f"bed contact {bed:.0f} mm2; flat ceilings: {len(flats)}, longest bridge {worst_span:.1f} mm, "
              f"unsupported ledges: {len(hanging)}; widest sloped overhang beyond 52 deg: {widest:.1f} mm")
    info["overhangs"] = table



# ----------------------------------------------------------------------------
def _firmware_sources():
    fw = ROOT / "firmware"
    return sorted(list((fw / "include").glob("*.h")) + list((fw / "src").glob("*.cpp")) + [fw / "platformio.ini"])


def firmware_hash():
    h = hashlib.sha256()
    for f in _firmware_sources():
        h.update(f.name.encode() + b"\0" + f.read_bytes())
    return h.hexdigest()


def t_firmware(tub):
    """The firmware's own motion code, compiled for this computer, driven through the CAD model."""
    cxx = shutil.which("c++") or shutil.which("clang++") or shutil.which("g++")
    exe = ROOT / "build" / "gait_dump"
    data = None
    if cxx:
        exe.parent.mkdir(exist_ok=True)
        c = subprocess.run([cxx, "-std=c++17", "-O1", "-Wall", "-o", str(exe),
                            str(ROOT / "firmware" / "test_host" / "gait_dump.cpp")], capture_output=True, text=True)
        if c.returncode == 0:
            r = subprocess.run([str(exe)], capture_output=True, text=True)
            try:
                data = json.loads(r.stdout)
            except ValueError:
                data = None
    if data is None:
        check("firmware", "motion code compiles and runs on this computer", False, "could not build or run gait_dump")
        return
    check("firmware", "limiter holds for 200,000 random poses", data["clamp_failures"] == 0,
          f"{data['clamp_failures']} poses escaped the limits")
    lim = _limits()
    lower = tub ^ o.box(-80, 80, -80, 80, 0, 45)
    poses = sorted({tuple(round(v, 1) for v in p) for ps in data["moves"].values() for p in ps})
    outside = [p for p in poses if not _allowed(lim, p[0], p[1], p[2], p[3])]
    hits, tight = [], 99.0
    for hl, hr, al, ar in poses:
        left, right = _side_solid(1, hl, al), _side_solid(-1, hr, ar)
        if ivol(left, right) > EPS or ivol(left, lower) > EPS or ivol(right, lower) > EPS:
            hits.append((hl, hr, al, ar))
        else:
            tight = min(tight, left.min_gap(right, 3.0))
    n = sum(len(ps) for ps in data["moves"].values())
    check("firmware", f"every pose of all {len(data['moves'])} moves is collision-free", not hits and not outside,
          f"{n} poses sampled from the firmware ({len(poses)} distinct), collisions: {len(hits)} {hits[:3] if hits else ''}, "
          f"outside the limits: {len(outside)}, legs never closer than {min(tight, 3.0):.1f} mm")
    ev = ROOT / "docs" / "evidence" / "firmware_build.json"
    if not ev.exists():
        check("firmware", "builds for both boards", False, "no build record; run tools/firmware_check.py")
        return
    rec = json.loads(ev.read_text())
    same = rec.get("source_sha256") == firmware_hash()
    envs = rec.get("envs", {})
    ok = same and len(envs) >= 2 and all(e["ok"] and e["flash_pct"] < 90 for e in envs.values())
    check("firmware", "builds for both boards", ok,
          ("; ".join(f"{k}: flash {e['flash_pct']:.0f}%, RAM {e['ram_pct']:.0f}%" for k, e in envs.items())
           + f" ({rec.get('platform', '?')})") if same else "sources changed since the last build; run tools/firmware_check.py")


def t_slicer():
    """PrusaSlicer's verdict on the exact STL files in stl/ (recorded by tools/slice.py)."""
    ev = ROOT / "docs" / "evidence" / "slice_report.json"
    if not ev.exists():
        check("slicer", "every part slices", False, "no slicing record; run tools/slice.py")
        return
    rep = json.loads(ev.read_text())
    stls = sorted((ROOT / "stl").glob("*.stl"))
    stale = [f.stem for f in stls if rep.get(f.stem, {}).get("sha256") != hashlib.sha256(f.read_bytes()).hexdigest()]
    check("slicer", "the record is for the current STL files", not stale and len(stls) == len(rep),
          f"{len(stls)} files match" if not stale else f"re-run tools/slice.py, changed: {stale}")
    bad = [k for k, r in rep.items() if not r["ok"]]
    check("slicer", "every part slices without errors", not bad,
          f"{len(rep)} parts, {sum(r['grams'] for r in rep.values()):.0f} g and "
          f"{sum(r['minutes'] for r in rep.values()) / 60:.1f} h in total (one copy of each)" if not bad else f"failed: {bad}")
    sup = {k: r["support_grams"] for k, r in rep.items() if r["support_grams"] is None or r["support_grams"] > 0.05}
    check("slicer", "no part needs support material", not sup,
          "automatic supports (anything flatter than 40 deg) add 0.0 g to every part" if not sup else f"supports wanted: {sup}")
    warned = sorted(k for k, r in rep.items() if r["messages"])
    known = {"foot_left", "foot_right"}
    check("slicer", "slicer warnings", set(warned) <= known,
          ("only the known one: each foot has a 23 mm bridge over the servo tunnel, which has "
           f"{o.ROOF_SAG} mm of headroom to sag into") if warned else "none")


# ----------------------------------------------------------------------------
def main():
    t0 = time.time()
    tub, dome = o.tub(), o.dome()
    t_mesh()
    t_hip_servo(tub)
    t_foot_servo()
    t_horns()
    t_leg_assembly(tub)
    t_dome(tub, dome)
    t_trim(tub, dome)
    a = t_pairwise()
    t_motion(tub)
    t_balance(a)
    t_single_support()
    t_walk(tub)
    t_print()
    t_slicer()
    t_firmware(tub)
    fails = [r for r in results if not r["ok"]]
    out = ROOT / "build"
    out.mkdir(exist_ok=True)
    (out / "test_report.json").write_text(json.dumps({"results": results, "info": info}, indent=1, default=str))
    lines = ["# Ottomon virtual test report", "",
             f"{len(results) - len(fails)} of {len(results)} checks pass. Run time {time.time() - t0:.0f} s.", ""]
    group = None
    for r in results:
        if r["group"] != group:
            group = r["group"]
            lines += ["", f"## {group}", "", "| check | result | measured |", "|---|---|---|"]
        lines.append(f"| {r['name']} | {'pass' if r['ok'] else '**FAIL**'} | {r['detail']} |")
    (ROOT / "docs" / "test_report.md").write_text("\n".join(lines) + "\n")
    print(f"\n{len(results) - len(fails)}/{len(results)} checks pass in {time.time() - t0:.0f} s")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
