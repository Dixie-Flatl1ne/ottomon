"""Ottomon: an Otto-size walking creature. Parametric CAD (manifold3d).

Frame: X = robot's left (the viewer's right when it faces you), front = -Y, Z = up, ground at z = 0. Units: mm.
Each leg is modelled in "leg-local" coordinates: origin on the ground under the
hip axis, +X = outward for the left leg (side = +1). The right side (side = -1) is the mirror image.
"""
import math

import numpy as np
from manifold3d import CrossSection, JoinType, Manifold, OpType

SEG = 72

# ----------------------------------------------------------------------------
# Bought parts (nominal sizes; pockets add the clearances below)
# ----------------------------------------------------------------------------
SV_L = 22.8        # case length
SV_W = 12.2        # case width
SV_H = 22.7        # case height, bottom to top face (shaft side)
SV_TAB_Z0 = 16.0   # bottom to underside of mounting tabs
SV_TAB_T = 2.5     # tab thickness
SV_TAB_SPAN = 32.3
SV_HOLE_PITCH = 27.8
SV_BOSS_D = 11.8
SV_BOSS_H = 4.0    # top face to boss face (where the shaft comes out)
SV_SHAFT_D = 4.8
SV_SHAFT_H = 3.2
SV_AXIS = 6.0      # shaft axis from the near end of the case
SV_CEN = SV_L / 2 - SV_AXIS          # case centre from shaft axis (5.4)

HORN_HUB_D = 7.0
HORN_HUB_H = 2.8   # hub length on the servo side of the arm
HORN_ARM_T = 1.5
HORN_ARM_LEN = 16.0   # shaft centre to arm tip
HORN_W_HUB = 5.6
HORN_W_TIP = 4.0

# Fit clearances
POCKET_L = 23.6    # takes 22.2 - 23.2 mm cases (SG90 and Feetech FS90)
POCKET_W = 12.9    # takes 11.8 - 12.6 mm cases (SG90 and Feetech FS90)
PILOT_D = 1.6      # for the servo's own 2 mm self-tapping screws
HUB_HOLE_D = 7.4
HORN_CLR = 0.25    # per side, arm in its channel

# ----------------------------------------------------------------------------
# Layout
# ----------------------------------------------------------------------------
HIP_X = 21.0
SOLE_T = 2.4
ANKLE_Z = SOLE_T + SV_W / 2          # 8.5
YB = -11.0                           # y of the foot servo's bottom face
SEAT_Y = YB + SV_TAB_Z0              # rear face of the foot block (tab seat)
FOOT_X0, FOOT_X1 = -11.6, 22.4
SOLE_IN = 5.0                        # sole reaches this much further inward than the block
FOOT_TOP = 17.3
ROOF_SAG = 0.3                       # headroom for the tunnel roof, a 23 mm bridge, to sag into
TUNNEL_TOP = SOLE_T + POCKET_W + ROOF_SAG

STRUT_Y0 = YB + SV_H + SV_BOSS_H + 0.9   # 16.6 inner face
STRUT_SEAT = 2.0
CHAN_D = 1.9
STRUT_Y1 = STRUT_Y0 + STRUT_SEAT + CHAN_D  # 20.5
STRUT_HW = 7.5

PLATE_Z0 = 21.6
PLATE_R_OUT = 5.6
PLATE_SEAT = 2.4
PLATE_CHAN = 1.8
PLATE_Z1 = PLATE_Z0 + PLATE_CHAN + PLATE_SEAT   # 25.8

ZB = PLATE_Z1 + 0.3                  # body floor underside 26.1
FLOOR_T = 8.6                        # servo boss sits 0.4 inside the floor
SEAT_Z = ZB + FLOOR_T                # 34.7 hip servo tab seat
BAY_FLOOR = ZB + 3.0                 # sunken battery bay
HIP_SV_Y0 = -(SV_L - SV_AXIS)        # hip servo case runs forward from the axis

BODY_R = 42.0
BODY_SY = 0.95
BODY_YC = -4.0
ZW = 48.0                            # widest point
ZS = 52.0                            # seam between tub and dome
DOME_B = 46.0
OVH = math.radians(45)               # steepest inside overhang of the dome
WALL = 2.0
TIP_R = 3.0

BAY_HW = 12.65
WALL_T = 2.0
DECK_T = 2.0
DECK_Y0 = 3.0
DECK_HAUNCH = 7.0                    # leaves an 11 mm bridge
TUNNEL_Y0 = -17.0
RAIL_H = 1.5
LIP_H = 2.5
LIP_T = 1.6
LIP_CLR = 0.2
USB_HW = 6.8

PCB_REAR_Y = 26.8
CARRIER_T = 1.6

EYE_X, EYE_Z, EYE_A, EYE_B, EYE_D = 13.5, 72.0, 6.2, 8.6, 0.8
MOUTH_Z = 61.5
EAR_Z, EAR_TILT, EAR_T = 86.0, math.radians(30), 4.0
EAR_ARCH = 3.4                         # height of the pointed arch that closes the ear slot

BOARDS = {
    # name: (pcb length along Y, pcb width along X)
    "xiao_esp32s3": (21.0, 17.8),
    "esp32s3_zero": (23.5, 18.0),   # also takes the 22.5 x 18 S3 SuperMini
}


# ----------------------------------------------------------------------------
# helpers
# ----------------------------------------------------------------------------
def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cyl_z(r, z0, z1, x=0.0, y=0.0, seg=SEG, r2=None):
    return Manifold.cylinder(z1 - z0, r, r if r2 is None else r2, seg).translate([x, y, z0])


def cyl_y(r, y0, y1, x=0.0, z=0.0, seg=SEG):
    return Manifold.cylinder(y1 - y0, r, r, seg).rotate([-90, 0, 0]).translate([x, y0, z])


def cyl_x(r, x0, x1, y=0.0, z=0.0, seg=SEG):
    return Manifold.cylinder(x1 - x0, r, r, seg).rotate([0, 90, 0]).translate([x0, y, z])


def sphere(r, x, y, z, seg=48):
    return Manifold.sphere(r, seg).translate([x, y, z])


def hull(*ms):
    return Manifold.batch_hull(list(ms))


def union(ms):
    return Manifold.batch_boolean(list(ms), OpType.Add)


def _ccw(pts):
    a = 0.0
    for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1]):
        a += x0 * y1 - x1 * y0
    return list(pts) if a > 0 else list(reversed(pts))


def cs_poly(pts):
    return CrossSection([_ccw(pts)])


def cs_circle(r, x=0.0, y=0.0, seg=SEG):
    return CrossSection.circle(r, seg).translate([x, y])


def cs_hull(*cs):
    return CrossSection.batch_hull(list(cs))


def ext_z(cs, z0, z1):
    return Manifold.extrude(cs, z1 - z0).translate([0, 0, z0])


def ext_y(cs_xz, y0, y1):
    """Extrude a cross-section drawn in (x, z) along +Y."""
    pts = [[(z, x) for x, z in poly] for poly in cs_xz.to_polygons()]
    m = Manifold.extrude(CrossSection([_ccw(p) for p in pts]), y1 - y0)
    return m.transform([[0, 1, 0, 0], [0, 0, 1, y0], [1, 0, 0, 0]])


def ext_x(cs_yz, x0, x1):
    """Extrude a cross-section drawn in (y, z) along +X."""
    m = Manifold.extrude(cs_yz, x1 - x0)
    return m.transform([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]])


def place(m, origin, ex, ey, ez):
    """Map local axes onto the given world axes (right-handed)."""
    ex, ey, ez = (np.asarray(v, float) for v in (ex, ey, ez))
    assert np.dot(np.cross(ex, ey), ez) > 0.99, "frame must be right-handed"
    mat = np.column_stack([ex, ey, ez, np.asarray(origin, float)])
    return m.transform(mat.tolist())


def place_sheared(m, origin, ex, ey, axis):
    """Like place(), but the local Z axis may lean (used for self-supporting pocket walls)."""
    mat = np.column_stack([np.asarray(v, float) for v in (ex, ey, axis, origin)])
    assert np.linalg.det(mat[:, :3]) > 0.5
    return m.transform(mat.tolist())


def teardrop_x(r, x0, x1, y, z):
    """Hole along X whose roof comes to a 45 degree point, so it prints without support."""
    cs = cs_circle(r, y, z, 32) + cs_poly([(y - r * 0.7071, z + r * 0.7071), (y + r * 0.7071, z + r * 0.7071),
                                           (y, z + r * 1.4142)])
    return ext_x(cs, x0, x1)


def unplace(m, origin, ex, ey, ez):
    r = np.column_stack([ex, ey, ez]).astype(float)
    t = -r.T @ np.asarray(origin, float)
    return m.transform(np.column_stack([r.T, t]).tolist())


def mirror_x(m):
    return m.mirror([1, 0, 0])


def rot_z(m, deg, cx=0.0, cy=0.0):
    return m.translate([-cx, -cy, 0]).rotate([0, 0, deg]).translate([cx, cy, 0])


def rot_y_axis(m, deg, x, z):
    """Rotate about the line through (x, *, z) parallel to Y."""
    return m.translate([-x, 0, -z]).rotate([0, deg, 0]).translate([x, 0, z])


# ----------------------------------------------------------------------------
# body shape
# ----------------------------------------------------------------------------
_RHO = (ZW - ZB) * math.sqrt(2)      # lower arc starts at exactly 45 degrees
_RC = BODY_R - _RHO
_K = math.tan(OVH)
_UT = (_K * DOME_B / BODY_R) / math.sqrt(1 + (_K * DOME_B / BODY_R) ** 2)
_ZT = ZW + _UT * DOME_B
_RT = BODY_R * math.sqrt(1 - _UT ** 2)
Z_APEX = _ZT + _RT / _K
_ZC = Z_APEX - TIP_R / math.sin(OVH)
Z_TOP = _ZC + TIP_R
_L = TIP_R / _K
_Z_TAN = Z_APEX - _L * math.cos(OVH)


def r_out(z):
    """Outer radius (in the XZ plane) at height z."""
    if z < ZB or z >= Z_TOP:
        return 0.0
    if z <= ZW:
        return _RC + math.sqrt(_RHO ** 2 - (ZW - z) ** 2)
    if z <= _ZT:
        return BODY_R * math.sqrt(1 - ((z - ZW) / DOME_B) ** 2)
    if z <= _Z_TAN:
        return (Z_APEX - z) * _K
    return math.sqrt(max(TIP_R ** 2 - (z - _ZC) ** 2, 0.0))


def dr_out(z, h=1e-3):
    return (r_out(z + h) - r_out(z - h)) / (2 * h)


def _profile():
    pts = []
    for z in np.linspace(ZB, ZW, 40):
        pts.append((r_out(z), z))
    for z in np.linspace(ZW, _ZT, 80)[1:]:
        pts.append((r_out(z), z))
    for z in np.linspace(_ZT, _Z_TAN, 6)[1:]:
        pts.append((r_out(z), z))
    for th in np.linspace(math.pi / 2 - OVH, 0, 12)[1:]:
        pts.append((TIP_R * math.sin(th), _ZC + TIP_R * math.cos(th)))
    left = [(-r, z) for r, z in reversed(pts[:-1])]
    return pts + left


_PROFILE = cs_poly(_profile())
_body_cache = {}


def body_solid(delta=0.0):
    """Body envelope offset by delta (negative = inward), true to the surface normal."""
    key = round(delta, 4)
    if key not in _body_cache:
        cs = _PROFILE if delta == 0 else _PROFILE.offset(delta, JoinType.Round, 2.0, 64)
        _body_cache[key] = Manifold.revolve(cs, 200).scale([1, BODY_SY, 1]).translate([0, BODY_YC, 0])
    return _body_cache[key]


Z_CAV = Z_APEX - WALL / math.sin(OVH)      # tip of the cavity


def cavity():
    """Inside of the body. The plain offset rounds the tip into a small flat roof, so a 45 degree
    cone is added to carry it to a point (nothing to bridge)."""
    if "cav" not in _body_cache:
        cone = cs_poly([(0, Z_CAV - 4), (4 * _K, Z_CAV - 4), (0, Z_CAV)])
        cone = Manifold.revolve(cone, 200).scale([1, BODY_SY, 1]).translate([0, BODY_YC, 0])
        _body_cache["cav"] = body_solid(-WALL) + cone
    return _body_cache["cav"]


def surf_point(x, z, front=True):
    r = r_out(z)
    y = BODY_SY * math.sqrt(max(r * r - x * x, 0.0))
    return np.array([x, BODY_YC + (-y if front else y), z])


def surf_normal(p):
    x, y, z = p
    g = np.array([2 * x, 2 * (y - BODY_YC) / BODY_SY ** 2, -2 * r_out(z) * dr_out(z)])
    return g / np.linalg.norm(g)


def surf_frame(p):
    """Tangent frame at a surface point: (across, up, outward normal)."""
    n = surf_normal(p)
    up = np.array([0, 0, 1.0]) - n[2] * n
    up /= np.linalg.norm(up)
    return np.cross(up, n), up, n


def _slab(z0, z1):
    return box(-80, 80, -80, 80, z0, z1)


# ----------------------------------------------------------------------------
# horn sockets
# ----------------------------------------------------------------------------
def horn_channel_cs(clr=HORN_CLR):
    """Outline of the single-arm horn, arm along +X (2D)."""
    w0, w1 = HORN_W_HUB / 2 + clr, HORN_W_TIP / 2 + clr
    xt = HORN_ARM_LEN - HORN_W_TIP / 2
    arm = cs_hull(cs_circle(w0, 0, 0), cs_circle(w1, xt + 0.6, 0))
    return arm + cs_circle(HUB_HOLE_D / 2)


# ----------------------------------------------------------------------------
# legs and feet (leg-local coordinates, left side; side = -1 mirrors)
# ----------------------------------------------------------------------------
def leg(side=1):
    # Kept small on the outer side: the foot swings up under there when the ankle rolls.
    lobe = cs_hull(cs_circle(5.4), cs_circle(4.6, -(HORN_ARM_LEN + 0.6 - HORN_W_TIP / 2), 0),
                   cs_poly([(-STRUT_HW, 0), (0, 0), (0, STRUT_Y1), (-STRUT_HW, STRUT_Y1)]))
    outline = (cs_circle(PLATE_R_OUT) + lobe
               + cs_poly([(-STRUT_HW, 0), (PLATE_R_OUT, 0), (PLATE_R_OUT, 6), (-STRUT_HW, 6)])
               + cs_poly([(-STRUT_HW, 5), (STRUT_HW, 5), (STRUT_HW, STRUT_Y1), (-STRUT_HW, STRUT_Y1)]))
    plate = ext_z(outline, PLATE_Z0, PLATE_Z1)
    # strut down to the ankle, rounded around the axis
    strut_cs = cs_hull(
        cs_circle(5.5, 0, ANKLE_Z),
        cs_poly([(-STRUT_HW, 15.5), (STRUT_HW, 15.5), (STRUT_HW, PLATE_Z1), (-STRUT_HW, PLATE_Z1)]),
    )
    strut = ext_y(strut_cs, STRUT_Y0, STRUT_Y1)
    gusset = ext_x(cs_poly([(STRUT_Y0 - 3, PLATE_Z0), (STRUT_Y0, PLATE_Z0), (STRUT_Y0, PLATE_Z0 - 3)]),
                   -STRUT_HW, STRUT_HW)
    m = plate + strut + gusset
    # hip: hub hole through, arm channel on the underside pointing inward (-X)
    m -= cyl_z(HUB_HOLE_D / 2, PLATE_Z0 - 1, PLATE_Z1 + 1)
    hip_chan = ext_z(horn_channel_cs(), PLATE_Z0 - 1, PLATE_Z0 + PLATE_CHAN).mirror([1, 0, 0])
    m -= hip_chan
    # ankle: hub hole through the strut, arm channel on the outer face pointing up
    rh = HUB_HOLE_D / 2
    tear = cs_poly([(-rh * 0.7071, ANKLE_Z - rh * 0.7071), (rh * 0.7071, ANKLE_Z - rh * 0.7071),
                    (0.9, ANKLE_Z - rh - 0.8), (-0.9, ANKLE_Z - rh - 0.8)])
    m -= cyl_y(rh, STRUT_Y0 - 1, STRUT_Y1 + 1, 0, ANKLE_Z) + ext_y(tear, STRUT_Y0 - 1, STRUT_Y1 + 1)
    ank = ext_z(horn_channel_cs(), 0, CHAN_D + 1)       # arm along +X, thickness along Z
    ank = place(ank, [0, STRUT_Y1 - CHAN_D, ANKLE_Z], [0, 0, 1], [1, 0, 0], [0, 1, 0])
    m -= ank
    return m if side > 0 else mirror_x(m)


def foot(side=1):
    r = 3.0
    zt = FOOT_TOP - r
    x0, x1 = FOOT_X0 + r, FOOT_X1 - r
    yf = YB - 2.2 + r
    block = hull(
        box(FOOT_X0, FOOT_X1, SEAT_Y - 2, SEAT_Y, 0, zt),
        cyl_y(r, yf, SEAT_Y, x0, zt), cyl_y(r, yf, SEAT_Y, x1, zt),
        cyl_z(r, 0, zt, x0, yf), cyl_z(r, 0, zt, x1, yf),
        sphere(r, x0, yf, zt), sphere(r, x1, yf, zt),
    )
    toe_r, toe_z, toe_y = 5.2, 3.2, -22.5
    toe_x = [-5.5, 5.4, 16.3]
    toes = [sphere(toe_r, tx, toe_y, toe_z) for tx in toe_x]
    body = hull(block, *toes) ^ _slab(0, 60)
    sole = ext_z(cs_hull(*[cs_circle(toe_r, tx, toe_y) for tx in toe_x],
                         cs_circle(toe_r, FOOT_X0 - SOLE_IN + toe_r, -20),
                         cs_circle(7, FOOT_X0 - SOLE_IN + 7, 17), cs_circle(7, FOOT_X1 - 7, 17)), 0, SOLE_T)
    m = body + sole
    # toe grooves
    for gx in ((toe_x[0] + toe_x[1]) / 2, (toe_x[1] + toe_x[2]) / 2):
        m -= box(gx - 0.6, gx + 0.6, -40, toe_y + 2.5, 2.2, 30)
    # servo tunnel, entered from the back
    xs0 = -SV_AXIS - (POCKET_L - SV_L) / 2
    m -= box(xs0, xs0 + POCKET_L, YB - 0.4, SEAT_Y + 1, SOLE_T, TUNNEL_TOP)
    # cable window through the inner post (9.6 mm wide so an 8 mm 3-pin servo connector passes without de-pinning)
    win = cs_poly([(YB - 0.2, SOLE_T - 1.5), (YB + 9.4, SOLE_T - 1.5), (YB + 9.4, ANKLE_Z + 0.5),
                   (YB + 4.6, ANKLE_Z + 5.3), (YB - 0.2, ANKLE_Z + 0.5)])
    m -= ext_x(win, FOOT_X0 - 1, xs0 + 0.1)
    # floor cable relief channel for side-exit servos (e.g. Feetech FS90, cable facing down; 1.5 mm deep)
    m -= box(xs0 - 0.1, xs0 + POCKET_L - 2.0, YB - 0.2, YB + 9.4, SOLE_T - 1.5, SOLE_T + 0.1)
    # pilot holes for the two servo screws
    for hx in (SV_CEN - SV_HOLE_PITCH / 2, SV_CEN + SV_HOLE_PITCH / 2):
        m -= cyl_y(PILOT_D / 2, SEAT_Y - 6, SEAT_Y + 1, hx, ANKLE_Z, 24)
    return m if side > 0 else mirror_x(m)


# ----------------------------------------------------------------------------
# body: tub (lower) and dome (upper)
# ----------------------------------------------------------------------------
def _hip_servo_hole(s):
    cx = s * HIP_X
    y0 = HIP_SV_Y0 - (POCKET_L - SV_L) / 2
    return box(cx - POCKET_W / 2, cx + POCKET_W / 2, y0, y0 + POCKET_L, ZB - 1, SEAT_Z + 1)


def _lock_boss(s):
    """Thickened lip for the optional M2 screw that locks the dome."""
    b = hull(box(35.3, 46, BODY_YC - 4, BODY_YC + 4, ZS - 1, ZS + 5.0),
             box(40.3, 46, BODY_YC - 4, BODY_YC + 4, ZS - 6.5, ZS - 6))
    b = (b ^ body_solid(-WALL - LIP_CLR) ^ _slab(ZS, 200)) + (b ^ body_solid(0) ^ _slab(0, ZS))
    return b if s > 0 else mirror_x(b)


LOCK_Z = ZS + 3.2
DETENT_AZ = (45, 135, 225, 315)


def _detents(grow):
    """Spherical bumps on the lip's outer face (grow > 0 gives the dome's dimples)."""
    out = []
    z = ZS + 1.4
    r_face = r_out(z) - WALL - LIP_CLR
    for az in DETENT_AZ:
        a = math.radians(az)
        cx, cy = (r_face - 0.85) * math.cos(a), BODY_SY * (r_face - 0.85) * math.sin(a) + BODY_YC
        out.append(sphere(1.2 + grow, cx, cy, z, 24))
    return union(out)


def tub(detents=True):
    out = body_solid(0)
    cav = cavity()
    m = out ^ _slab(0, ZS)
    m -= cav ^ _slab(SEAT_Z, 200)
    # sunken battery bay between the hip servos
    m -= box(-BAY_HW, BAY_HW, TUNNEL_Y0 + 1, 60, BAY_FLOOR, SEAT_Z + 1) ^ cav
    inside_lip = body_solid(-WALL - LIP_CLR - LIP_T - 0.2)
    # bay walls, carried up as rails that locate the board carrier
    for s in (1, -1):
        w = box(s * BAY_HW if s > 0 else -BAY_HW - WALL_T, s * BAY_HW + WALL_T if s > 0 else -BAY_HW,
                TUNNEL_Y0, 60, SEAT_Z - 0.5, ZS)
        m += w ^ out
        rail = box(min(s * BAY_HW, s * (BAY_HW + WALL_T)), max(s * BAY_HW, s * (BAY_HW + WALL_T)),
                   DECK_Y0, 60, ZS - 0.5, ZS + RAIL_H) ^ inside_lip
        rail -= box(-40, 40, 13, 18, ZS, ZS + 10)          # notch for the carrier's ears
        m += rail
    # deck over the bay
    m += box(-BAY_HW - 0.5, BAY_HW + 0.5, DECK_Y0, 60, ZS - DECK_T, ZS) ^ out
    # 45 degree haunches under the deck shorten its bridge; the battery still slides in below them
    zd = ZS - DECK_T
    haunch = ext_y(cs_poly([(BAY_HW + 0.1, zd - DECK_HAUNCH - 0.1), (BAY_HW + 0.1, zd + 0.1), (BAY_HW - DECK_HAUNCH, zd + 0.1)]), DECK_Y0, 60)
    m += (haunch + mirror_x(haunch)) ^ out
    # zip-tie holes through both bay walls
    m -= box(-BAY_HW - WALL_T - 1, BAY_HW + WALL_T + 1, 22, 25.5, ZS - DECK_T - 4.2, ZS - DECK_T - 0.8)
    # lip that registers the dome, on a 45 degree corbel
    lip = (body_solid(-WALL - LIP_CLR) - body_solid(-WALL - LIP_CLR - LIP_T)) ^ _slab(ZS, ZS + LIP_H)
    ri = r_out(ZS) - WALL
    corbel_cs = cs_poly([(ri + 0.3, ZS - 2.4), (ri + 0.3, ZS), (ri - 2.1, ZS)])
    corbel = (Manifold.revolve(corbel_cs, 200).scale([1, BODY_SY, 1]).translate([0, BODY_YC, 0])) ^ out
    m += lip + corbel
    if detents:
        m += _detents(0.0) ^ _slab(ZS, 200)
    for s in (1, -1):
        m += _lock_boss(s)
        pilot = teardrop_x(PILOT_D / 2, 33.5, 41, BODY_YC, LOCK_Z)
        m -= pilot if s > 0 else mirror_x(pilot)
    # USB gap in the lip
    m -= box(-10.5, 10.5, 20, 60, ZS, ZS + 10)
    # hip servos
    for s in (1, -1):
        m -= _hip_servo_hole(s)
        for hy in (-SV_CEN - SV_HOLE_PITCH / 2, -SV_CEN + SV_HOLE_PITCH / 2):
            m -= cyl_z(PILOT_D / 2, SEAT_Z - 7, SEAT_Z + 1, s * HIP_X, hy, 24)
    # foot servo cables come up here
    m -= hull(cyl_z(3.5, ZB - 1, SEAT_Z + 1, -2.5, -21, 32), cyl_z(3.5, ZB - 1, SEAT_Z + 1, 2.5, -21, 32))
    # tail slot
    m -= ext_y(cs_poly([(-2.7, 36), (0.3, 36), (0.3, 42.5), (-1.2, 44.0), (-2.7, 42.5)]), 25, 60)
    return m


def _eye_cone(grow=0.0, t0=-3.0, t1=3.0):
    """Eye outline whose wall flares 45 degrees: every edge of the pocket prints without support
    and the inlay centres itself. Local frame: z = 0 on the surface, +z outward."""
    def ring(t):
        return ext_z(CrossSection.circle(1.0, 72).scale([EYE_A + grow + t, EYE_B + grow + t]), t - 1e-3, t + 1e-3)
    return hull(ring(t0), ring(t1))


def _eye_prism(s, grow=0.0):
    p = surf_point(s * EYE_X, EYE_Z)
    ea, eb, n = surf_frame(p)
    return place(_eye_cone(grow), p, ea, eb, n)


def _mouth_prism():
    p = surf_point(0, MOUTH_Z)
    ea, eb, n = surf_frame(p)
    pts_o, pts_i = [], []
    for a in np.linspace(math.radians(222), math.radians(318), 24):
        pts_o.append((6.2 * math.cos(a), 4.0 + 6.2 * math.sin(a)))
        pts_i.append((4.9 * math.cos(a), 4.0 + 4.9 * math.sin(a)))
    return place_sheared(ext_z(cs_poly(pts_o + pts_i[::-1]), -6, 6), p, ea, eb, n + eb)


def _ear_frame(s):
    p = np.array([s * r_out(EAR_Z), BODY_YC, EAR_Z])
    v = np.array([s * math.sin(EAR_TILT), 0, math.cos(EAR_TILT)])
    u = np.array([math.cos(EAR_TILT), 0, -s * math.sin(EAR_TILT)])
    return p, u, v, np.cross(u, v)      # u x v = -Y, so local +c faces the front


def _ear_slot(s):
    """Slot for the ear tab. The tab slides in along the ear's axis. Above the point where the slot
    leaves the inside of the shell it is closed by a steep pointed arch, so the shell never has to
    bridge the slot."""
    p, u, v, w = _ear_frame(1)
    c0, c1 = -EAR_T / 2 - 0.2, -EAR_T / 2 + 2.8
    slot = place(box(-5.2, 5.2, -12, 3, c0, c1), p, u, v, w)
    # where the upper end face (a = -5.2) meets the inside of the shell
    zi = (u[0] * (Z_CAV / _K - p[0]) - u[2] * p[2] + 5.2) / (u[0] / _K - u[2])
    xi = (Z_CAV - zi) / _K
    y0, y1 = BODY_YC - c1, BODY_YC - c0
    arch = cs_poly([(y0, zi - 0.3), (y1, zi - 0.3), (y1, zi), ((y0 + y1) / 2, zi + EAR_ARCH), (y0, zi)])
    slot += ext_x(arch, xi - EAR_ARCH - 1, xi + 12)
    return slot if s > 0 else mirror_x(slot)


def dome():
    out = body_solid(0)
    m = (out ^ _slab(ZS, 200)) - cavity()
    # USB doorway at the back, with a gable so it prints without support
    door = cs_poly([(-USB_HW, ZS - 1), (USB_HW, ZS - 1), (USB_HW, ZS + 8.5), (0, ZS + 8.5 + 1.3 * USB_HW), (-USB_HW, ZS + 8.5)])
    m -= ext_y(door, 20, 60)
    # eyes and mouth: shallow pockets that follow the surface
    skin = out - body_solid(-EYE_D)
    for s in (1, -1):
        m -= _eye_prism(s) ^ skin
        m -= _ear_slot(s)
    m -= _mouth_prism() ^ (out - body_solid(-0.6))
    # dimples for the lip detents, and the optional lock screw holes
    m -= _detents(0.1)
    lock = teardrop_x(1.2, 36, 46, BODY_YC, LOCK_Z)
    m -= lock + mirror_x(lock)
    return m


# ----------------------------------------------------------------------------
# small parts
# ----------------------------------------------------------------------------
def ear(s=1):
    """Ear in assembly position."""
    p, u, v, w = _ear_frame(s)
    sx = 1 if s > 0 else -1          # local +a is always the lower/outer edge
    outline = cs_hull(cs_circle(8.0, 0, 2), cs_circle(1.7, -1.5 * sx, 28))
    inner = cs_hull(cs_circle(4.6, 0, 5), cs_circle(0.9, -1.2 * sx, 21))
    e = ext_z(outline, -EAR_T / 2, EAR_T / 2) - ext_z(inner, EAR_T / 2 - 0.6, EAR_T)
    e = place(e, p, u, v, w) - body_solid(0.05)
    tab = place(box(-5.0, 5.0, -9, 1.5, -EAR_T / 2, -EAR_T / 2 + 2.6), p, u, v, w)
    return e + tab


def ear_print(s=1):
    p, u, v, w = _ear_frame(s)
    return unplace(ear(s), p, u, v, w)


def tail():
    cs = cs_hull(cs_circle(4.2, 36.5, 40), cs_circle(6.5, 47, 41), cs_circle(1.3, 54.5, 48.5))
    t = ext_x(cs, -2.5, 2.5) - body_solid(0.05)
    return t + box(-2.5, 0.1, 31.5, 37, 36.2, 42.3)


INLAY_T, INLAY_GAP, INLAY_RECESS = 0.6, 0.15, 0.2


def eye_inlay():
    """Flat 0.6 mm inlay, printed face down, with the same 45 degree edge as its pocket.
    It flexes onto the curved pocket floor when glued."""
    m = _eye_cone(-INLAY_GAP, -INLAY_RECESS - INLAY_T, -INLAY_RECESS)
    m -= cyl_z(1.7, -2, 2, -1.8, 3.6, 48)
    return m.rotate([0, 180, 0])                    # face on the bed, highlight to the upper right


def eye_inlay_placed(s):
    """Inlay glued in its pocket (reference model; the real one bends to the surface)."""
    p = surf_point(s * EYE_X, EYE_Z)
    ea, eb, n = surf_frame(p)
    return place(eye_inlay().rotate([0, 180, 0]), p, ea, eb, n)


def carrier(board):
    """Board carrier, in assembly position on the deck (USB to the rear)."""
    blen, bw = BOARDS[board]
    hw = bw / 2 + 0.15
    y1 = PCB_REAR_Y + 0.15
    y0 = PCB_REAR_Y - blen - 0.15
    z0, zp, zw = ZS, ZS + CARRIER_T, ZS + CARRIER_T + 2.4
    m = box(-(BAY_HW - 0.2), BAY_HW - 0.2, y0 - 1.4, y1 - 1.0, z0, zp)
    m += box(-hw - 1.2, hw + 1.2, y1 - 2.0, y1 + 1.3, z0, zp)     # narrow tail clears the lip
    # ears that drop into the rail notches
    m += box(-(BAY_HW + WALL_T - 0.15), BAY_HW + WALL_T - 0.15, 13.25, 17.75, z0, z0 + RAIL_H)
    # slots under the header rows (2.54 mm headers, rows 15.24 mm apart)
    for s in (1, -1):
        m -= box(s * 7.62 - 1.5, s * 7.62 + 1.5, y0 + 1.0, y1 - 3.0, z0 - 1, zp + 1)
    # front wall, corner walls, rear corner posts either side of the USB socket
    m += box(-hw - 1.2, hw + 1.2, y0 - 1.2, y0, zp, zw)
    for s in (1, -1):
        xa, xb = sorted((s * hw, s * (hw + 1.2)))
        m += box(xa, xb, y0 - 1.2, y0 + 4, zp, zw)
        m += box(xa, xb, y1 - 4, y1 + 1.2, zp, zw)
        xc, xd = sorted((s * 5.4, s * (hw + 1.2)))
        m += box(xc, xd, y1, y1 + 1.2, zp, zw)
    return m


def fit_coupon():
    """Half-hour test print: one servo pocket with tab seats, one horn socket."""
    t = 6.0
    m = box(-22, 22, -11, 11, 0, t)
    m -= box(-POCKET_L / 2, POCKET_L / 2, -POCKET_W / 2, POCKET_W / 2, -1, t + 1)
    for s in (1, -1):
        m -= cyl_z(PILOT_D / 2, -1, t + 1, s * SV_HOLE_PITCH / 2, 0, 24)
    pad = box(22, 52, -11, 11, 0, PLATE_Z1 - PLATE_Z0)
    pad -= cyl_z(HUB_HOLE_D / 2, -1, 10, 29, 0)
    pad -= ext_z(horn_channel_cs(), PLATE_SEAT, 10).translate([29, 0, 0])
    return m + pad


# ----------------------------------------------------------------------------
# reference models of the bought parts (for the fit and motion tests)
# ----------------------------------------------------------------------------
def servo(dl=0.0, dw=0.0, cable=True):
    """SG90, shaft along +Z, axis at the origin, bottom at z = 0. dl/dw grow the case."""
    L, W = SV_L + dl, SV_W + dw
    x0 = SV_CEN - L / 2
    m = box(x0, x0 + L, -W / 2, W / 2, 0, SV_H)
    span = SV_TAB_SPAN + dl
    m += box(SV_CEN - span / 2, SV_CEN + span / 2, -W / 2, W / 2, SV_TAB_Z0, SV_TAB_Z0 + SV_TAB_T)
    m += cyl_z(SV_BOSS_D / 2, SV_H, SV_H + SV_BOSS_H)
    m += hull(cyl_z(2.75, SV_H, SV_H + SV_BOSS_H, 0, 0, 32), cyl_z(2.75, SV_H, SV_H + SV_BOSS_H, 7.0, 0, 32))
    m += cyl_z(SV_SHAFT_D / 2, SV_H + SV_BOSS_H, SV_H + SV_BOSS_H + SV_SHAFT_H, 0, 0, 32)
    if cable:
        m += box(x0 - 3.0, x0, -1.9, 1.9, 3.0, 4.4)
    return m


def horn(gap=0.35):
    """Single-arm horn, socket end at z = gap above the boss face, arm along +X."""
    arm = cs_hull(cs_circle(HORN_W_HUB / 2, 0, 0), cs_circle(HORN_W_TIP / 2, HORN_ARM_LEN - HORN_W_TIP / 2, 0))
    m = cyl_z(HORN_HUB_D / 2, 0, HORN_HUB_H + HORN_ARM_T) + ext_z(arm, HORN_HUB_H, HORN_HUB_H + HORN_ARM_T)
    return m.translate([0, 0, gap])


def screw_head(z0=0.0):
    """Head of the horn screw, sitting on the outer face of the horn."""
    return cyl_z(1.9, HORN_HUB_H + HORN_ARM_T + 0.35, HORN_HUB_H + HORN_ARM_T + 0.35 + 1.3, 0, 0, 24)


def hip_servo(s, **kw):
    return place(servo(**kw), [s * HIP_X, 0, SEAT_Z + SV_TAB_Z0 + SV_TAB_T], [0, -1, 0], [-1, 0, 0], [0, 0, -1])


def hip_horn(s):
    """In leg-local coordinates."""
    h = place(horn() + screw_head(), [0, 0, SEAT_Z - (SV_H - SV_TAB_Z0 - SV_TAB_T) - SV_BOSS_H],
              [-1, 0, 0], [0, 1, 0], [0, 0, -1])
    return h if s > 0 else mirror_x(h)


def foot_servo(s, **kw):
    """In leg-local coordinates."""
    m = place(servo(**kw), [0, YB, ANKLE_Z], [1, 0, 0], [0, 0, -1], [0, 1, 0])
    return m if s > 0 else mirror_x(m)


def ankle_horn(s):
    h = place(horn() + screw_head(), [0, YB + SV_H + SV_BOSS_H, ANKLE_Z], [0, 0, 1], [1, 0, 0], [0, 1, 0])
    return h if s > 0 else mirror_x(h)


def board_model(board):
    blen, bw = BOARDS[board]
    z = ZS + CARRIER_T
    pcb = box(-bw / 2, bw / 2, PCB_REAR_Y - blen, PCB_REAR_Y, z, z + 1.6)
    usb = box(-4.5, 4.5, PCB_REAR_Y - 6.2, PCB_REAR_Y + 1.2, z + 1.6, z + 1.6 + 3.3)
    return pcb + usb


def usb_plug(board="xiao_esp32s3"):
    z = ZS + CARRIER_T + 1.6 + 1.65
    return box(-6.25, 6.25, PCB_REAR_Y + 1.5, PCB_REAR_Y + 26, z - 3.4, z + 3.4)


# ----------------------------------------------------------------------------
# assembly
# ----------------------------------------------------------------------------
def leg_group(s, parts, yaw=0.0, roll=0.0):
    """Place leg-local parts in the robot frame.

    yaw: hip angle in degrees, positive turns the toes outward.
    roll: ankle angle in degrees, positive lifts the outer edge of the foot.
    Returns {name: manifold}. `parts` maps name -> (leg-local manifold, moves_with_foot).
    """
    out = {}
    for name, (m, with_foot) in parts.items():
        if with_foot:
            m = rot_y_axis(m, -s * roll, 0.0, ANKLE_Z)
        m = rot_z(m, s * yaw)        # +yaw swings the toes (at -Y) outward
        out[name] = m.translate([s * HIP_X, 0, 0])
    return out


def leg_parts(s):
    return {
        f"leg_{'L' if s > 0 else 'R'}": (leg(s), False),
        f"hip_horn_{'L' if s > 0 else 'R'}": (hip_horn(s), False),
        f"ankle_horn_{'L' if s > 0 else 'R'}": (ankle_horn(s), False),
        f"foot_{'L' if s > 0 else 'R'}": (foot(s), True),
        f"foot_servo_{'L' if s > 0 else 'R'}": (foot_servo(s), True),
    }


def assembly(board="xiao_esp32s3", yaw=(0.0, 0.0), roll=(0.0, 0.0)):
    """All parts in the robot frame. yaw/roll are (left, right)."""
    a = {
        "tub": tub(), "dome": dome(),
        "ear_L": ear(1), "ear_R": ear(-1), "tail": tail(),
        "carrier": carrier(board), "board": board_model(board),
        "hip_servo_L": hip_servo(1), "hip_servo_R": hip_servo(-1),
    }
    for i, s in enumerate((1, -1)):
        a.update(leg_group(s, leg_parts(s), yaw[i], roll[i]))
    return a


PRINTED = ["tub", "dome", "leg_L", "leg_R", "foot_L", "foot_R", "ear_L", "ear_R", "tail", "carrier"]
