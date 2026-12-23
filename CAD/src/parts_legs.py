"""Leg links (flat, extruded +Z) and wheel halves (axis X). Units mm, original STL coordinates."""
from math import asin, atan2, cos, hypot, radians, sin, sqrt
import cadquery as cq
from common import check, save, render

V = cq.Vector

# [cheesecake] shared bearing pocket (both faces)
BEARING_D, BEARING_DEPTH, BEARING_BORE = 19.3, 6.2, 10.3
LEAD_D, LEAD_DEPTH = 21.3, 1.0
# [cheesecake] motor bolt pattern
M_BORE, BCD_A, DIA_A = 10.3, 20.4, 4.3   # 3 holes at 0/120/240
BCD_B, DIA_B, CBORE_D = 25.0, 3.5, 6.5   # 6 holes at 30+60k
END_R = 22.5


def polar(r, deg):
    return (r * cos(radians(deg)), r * sin(radians(deg)))


def cyl(x, y, d, z0, z1):
    return cq.Solid.makeCylinder(d / 2, z1 - z0, V(x, y, z0), V(0, 0, 1))


def cut(body, tools):
    return body.cut(*tools).clean()


def plate(length, r0, z0, z1):
    """Outline: circle r0 at origin, circle END_R at (length, 0), flanks tangent to r0 through (length, END_R)."""
    a = asin(r0 / hypot(length, END_R)) - atan2(END_R, length)
    c, s = r0 * sin(a), r0 * cos(a)
    w = (cq.Workplane("XY", origin=(0, 0, z0)).moveTo(c, s)
         .threePointArc((-r0, 0), (c, -s))
         .lineTo(length, -END_R)
         .threePointArc((length + END_R, 0), (length, END_R))
         .close())
    return w.extrude(z1 - z0).val()


def bearing(x, t):
    """Pocket with lead-in from both faces plus through bore."""
    out = [cyl(x, 0, BEARING_BORE, -1, t + 1)]
    for z, s in ((0, 1), (t, -1)):
        out.append(cyl(x, 0, BEARING_D, *sorted((z - s, z + s * BEARING_DEPTH))))
        out.append(cyl(x, 0, LEAD_D, *sorted((z - s, z + s * LEAD_DEPTH))))
    return out


def motor(t, cbore_depth, bore=True):
    """Motor mount at origin, counterbores on Z=0 face."""
    out = [cyl(0, 0, M_BORE, -1, t + 1)] if bore else []
    out += [cyl(*polar(BCD_A / 2, a), DIA_A, -1, t + 1) for a in (0, 120, 240)]
    for a in range(30, 360, 60):
        p = polar(BCD_B / 2, a)
        out += [cyl(*p, DIA_B, -1, t + 1), cyl(*p, CBORE_D, -1, cbore_depth)]
    return out


# [cheesecake] L1: 15 plate + R22.5 boss with R15 fillet
def _l1(length, r0, cbore_depth, t=15, top=30, boss_r=END_R, fil=15):
    body = plate(length, r0, 0, t)
    mid = (boss_r + fil - fil * sin(radians(45)), t + fil - fil * cos(radians(45)))
    boss = (cq.Workplane("XZ").moveTo(0, t).lineTo(boss_r + fil, t)
            .threePointArc(mid, (boss_r, top)).lineTo(0, top).close()
            .revolve(360, (0, 0), (0, 1)).val())
    body = body.fuse(boss.intersect(plate(length, r0, t, top))).clean()
    return cq.Workplane(obj=cut(body, motor(top, cbore_depth) + bearing(length, t)))


def l1_100mm():
    return _l1(100, END_R, cbore_depth=19)


def l1_150mm():
    return _l1(150, 35, cbore_depth=4)


# [cheesecake] L2: plain bar, bearing each end
def l2(length=240, t=15):
    return cq.Workplane(obj=cut(plate(length, END_R, 0, t), bearing(0, t) + bearing(length, t)))


# [cheesecake] L4: motor end + slot + 2 small holes
def _l4(length, r0, bore, t=15):
    tools = motor(t, 1.0, bore) + bearing(length, t)
    tools.append(cq.Workplane("XY", origin=(0, 0, -1)).center(47.5, 0).slot2D(15, 10).extrude(t + 2).val())
    tools += [cyl(59, y, 3.0, -1, t + 1) for y in (-14, 14)]
    return cq.Workplane(obj=cut(plate(length, r0, 0, t), tools))


def l4_100mm():
    return _l4(100, END_R, bore=True)


def l4_150mm():
    return _l4(150, 35, bore=False)  # [cheesecake] vendor 150 has no centre bore


# [cheesecake] L3: motor housing at origin, R100 neck, bearing at 240
L3_LEN, L3_R0, L3_NECK_R, L3_T, L3_TOP = 240, 42.0, 100.0, 15, 27
L3_BCD, L3_CBORE_DEPTH = 74.0, 11.0
L3_CAV_R, L3_CAV_HW = 28.8, 15.54
L3_S_R, L3_S_X = 12.0, 67.42  # [cheesecake] wall end S-curve


def _l3_outline(z0, z1):
    cy = END_R + L3_NECK_R
    nx = sqrt((L3_R0 + L3_NECK_R) ** 2 - cy ** 2)
    k = L3_R0 / (L3_R0 + L3_NECK_R)
    tx, ty = nx * k, cy * k
    am = (radians(-90) + atan2(ty - cy, tx - nx)) / 2
    mx, my = nx + L3_NECK_R * cos(am), cy + L3_NECK_R * sin(am)
    w = (cq.Workplane("XY", origin=(0, 0, z0)).moveTo(nx, END_R)
         .threePointArc((mx, my), (tx, ty))
         .threePointArc((-L3_R0, 0), (tx, -ty))
         .threePointArc((mx, -my), (nx, -END_R))
         .lineTo(L3_LEN, -END_R)
         .threePointArc((L3_LEN + END_R, 0), (L3_LEN, END_R))
         .close())
    return w.extrude(z1 - z0).val()


def l3():
    body = _l3_outline(0, L3_T)

    # [cheesecake] raised wall, S-profile end (two tangent R12 arcs)
    R, x2 = L3_S_R, L3_S_X
    x1 = x2 - R * sqrt(3)
    h = L3_TOP - L3_T
    s30, c30 = sin(radians(30)), cos(radians(30))
    xm = x2 - R * sin(radians(60))
    side = (cq.Workplane("XZ").moveTo(-60, L3_T).lineTo(x2, L3_T)
            .threePointArc((x2 - R * s30, L3_T + R - R * c30), (xm, L3_T + h / 2))
            .threePointArc((x1 + R * s30, L3_TOP - R + R * c30), (x1, L3_TOP))
            .lineTo(-60, L3_TOP).close().extrude(60, both=True).val())
    wall = _l3_outline(L3_T, L3_TOP).intersect(side)
    cavity = [cyl(0, 0, 2 * L3_CAV_R, L3_T, L3_TOP + 1),
              cq.Solid.makeBox(90, 2 * L3_CAV_HW, h + 1, V(0, -L3_CAV_HW, L3_T))]
    body = body.fuse(wall.cut(*cavity)).clean()

    tools = bearing(L3_LEN, L3_T)
    tools += [cyl(0, 0, M_BORE, -1, L3_T), cyl(0, 0, 17.0, 9.7, L3_T + 1)]
    for i in range(8):
        p = polar(L3_BCD / 2, 22.5 + 45 * i)
        tools.append(cyl(*p, CBORE_D, -1, L3_CBORE_DEPTH))
        # [cheesecake] vendor quirk: one upper hole is 0.18 off-pattern
        q = (14.213, -34.361) if i == 6 else p
        tools += [cyl(*p, 3.4, -1, L3_CBORE_DEPTH + 0.5), cyl(*q, 3.4, L3_CBORE_DEPTH, L3_TOP + 1)]
    tools += [cyl(x, y, 3.0, -1, L3_T + 1) for x in (104.75, 222) for y in (-14, 14)]
    # [cheesecake] cable slot 75x15, R5 corners, 5 deep
    slot = cq.Workplane("XY", origin=(0, 0, 10)).center(79.5, 0).rect(75, 15).extrude(L3_T - 10 + 0.01)
    tools.append(slot.edges("|Z").fillet(5).val())
    return cq.Workplane(obj=cut(body, tools))


# [cheesecake] ---- wheel halves (axis X) ----
RIM_ID, RIM_OD, FLANGE_OD = 125.5, 143.5, 152.5
X_FRONT, X_FLANGE, X_HUB_BACK, X_SPLIT, X_OUT = 4.0, 0.0, -15.3, -35.3, -47.0
RIM_BCD = 134.5            # [cheesecake] 8 x M3 joining screws
LUG_X = -30.3
LUG_ANGLE = 67.5           # [cheesecake] notch angle in wheel_hub
HUB1_CLOCK = 45.0          # [cheesecake] wheel_hub window frame -> wheel_hub_1
SPOKE_HW, HUB_R, F_R = 10.0, 25.0, 9.3


def xcyl(y, z, d, x0, x1):
    return cq.Solid.makeCylinder(d / 2, x1 - x0, V(x0, y, z), V(1, 0, 0))


def revolve_x(pts):
    """Revolve (x, r) polygon about the X axis."""
    return cq.Workplane("XY").polyline(pts).close().revolve(360, (0, 0), (1, 0)).val()


def rot_x(s, deg):
    return s.rotate(V(0, 0, 0), V(1, 0, 0), deg)


def _windows():
    """Four spoke windows: spoke 20 wide, R20 at hub, R9.3 at rim."""
    r, R, big = HUB_R, RIM_ID / 2, 20.0
    c1 = (SPOKE_HW + big, sqrt((r + big) ** 2 - (SPOKE_HW + big) ** 2))
    c2 = (SPOKE_HW + F_R, sqrt((R - F_R) ** 2 - (SPOKE_HW + F_R) ** 2))

    def mid(c, rad, p, q):
        mx, my = (p[0] + q[0]) / 2 - c[0], (p[1] + q[1]) / 2 - c[1]
        k = rad / sqrt(mx * mx + my * my)
        return (c[0] + mx * k, c[1] + my * k)

    a = (SPOKE_HW, c1[1])
    b = (SPOKE_HW, c2[1])
    c = (c2[0] * R / (R - F_R), c2[1] * R / (R - F_R))
    g = (c1[0] * r / (r + big), c1[1] * r / (r + big))
    sw = lambda p: (p[1], p[0])
    d45 = sqrt(0.5)
    w = (cq.Workplane("YZ", origin=(X_SPLIT - 5, 0, 0)).moveTo(*a).lineTo(*b)
         .threePointArc(mid(c2, F_R, b, c), c)
         .threePointArc((R * d45, R * d45), sw(c))
         .threePointArc(mid(sw(c2), F_R, sw(c), sw(b)), sw(b))
         .lineTo(*sw(a))
         .threePointArc(mid(sw(c1), big, sw(a), sw(g)), sw(g))
         .threePointArc((r * d45, r * d45), g)
         .threePointArc(mid(c1, big, g, a), a)
         .close().extrude(50).val())
    return [rot_x(w, 90 * i) for i in range(4)]


def _front_grooves():
    """R9.3 cylinders rounding the spoke front edges: spoke narrows from 20 to 10 at the face."""
    off = SPOKE_HW / 2 + F_R
    ring = xcyl(0, 0, RIM_ID, X_FRONT - F_R - 1, X_FRONT + 1).cut(xcyl(0, 0, 2 * HUB_R, X_FRONT - F_R - 2, X_FRONT + 2))
    out = []
    for y in (-off, off):
        c = cq.Solid.makeCylinder(F_R, RIM_ID / 2 + 1, V(X_FRONT, y, 0), V(0, 0, 1)).intersect(ring)
        out += [rot_x(t, 90 * i) for i in range(4) for t in c.Solids()]
    return out


def _strip(width, x0, x1, angle):
    box = cq.Solid.makeBox(x1 - x0, 30, width, V(x0, 50, -width / 2))
    return rot_x(box, angle)


def wheel_hub():
    body = revolve_x([
        (X_HUB_BACK, 0), (X_FRONT, 0), (X_FRONT, FLANGE_OD / 2), (X_FLANGE, FLANGE_OD / 2),
        (X_FLANGE, RIM_OD / 2), (X_SPLIT, RIM_OD / 2), (X_SPLIT, RIM_ID / 2),
        (X_HUB_BACK, RIM_ID / 2 - (X_HUB_BACK - X_SPLIT))])  # [cheesecake] 45 deg gusset
    tools = _windows() + _front_grooves()
    tools += [_strip(10.0, X_SPLIT - 1, LUG_X, a) for a in (LUG_ANGLE, LUG_ANGLE + 180)]
    tools += [xcyl(*polar(RIM_BCD / 2, 45 * i), 3.0, X_SPLIT - 1, -22.0) for i in range(8)]
    # [cheesecake] motor mount, (y, z) pattern
    xa, xb = X_HUB_BACK - 1, X_FRONT + 1
    tools.append(xcyl(0, 0, 10.0, xa, xb))
    tools += [xcyl(*polar(BCD_A / 2, a), DIA_A, xa, xb) for a in (0, 120, 240)]
    for a in range(30, 360, 60):
        p = polar(BCD_B / 2, a)
        tools += [xcyl(*p, DIA_B, xa, xb), xcyl(*p, CBORE_D, 0.7, xb)]
    return cq.Workplane(obj=cut(body, tools))


def wheel_hub_1():
    body = revolve_x([
        (X_OUT, RIM_ID / 2), (X_OUT, FLANGE_OD / 2), (-43.0, FLANGE_OD / 2),
        (-43.0, RIM_OD / 2), (X_SPLIT, RIM_OD / 2), (X_SPLIT, RIM_ID / 2)])
    # [cheesecake] 2 drive lugs, inner edge follows hub window fillet
    lim = xcyl(0, 0, RIM_OD, X_SPLIT, LUG_X)
    windows = [rot_x(w, HUB1_CLOCK) for w in _windows()]
    for a in (LUG_ANGLE, LUG_ANGLE + 180):
        lug = _strip(9.7, X_SPLIT, LUG_X, a + HUB1_CLOCK).intersect(lim).cut(*windows)
        body = body.fuse(max(lug.Solids(), key=lambda s: s.Volume()))
    tools = []
    for i in range(8):
        p = polar(RIM_BCD / 2, 45 * i)
        tools += [xcyl(*p, 3.5, X_OUT - 1, X_SPLIT + 1), xcyl(*p, CBORE_D, X_OUT - 1, -45.0)]
    return cq.Workplane(obj=cut(body.clean(), tools))


PARTS = (l1_100mm, l1_150mm, l2, l3, l4_100mm, l4_150mm, wheel_hub, wheel_hub_1)

if __name__ == "__main__":
    for fn in PARTS:
        name = fn.__name__
        p = fn()
        check(p, name)
        save(p, f"Parts/{name}.step")
        views = ((1, -.6, .4), (-1, .6, .4)) if "wheel" in name else ((0, 0, 1), (0, 0, -1), (1, -1.2, .8))
        render([(p, (.7, .72, .75))], f"renders/part_{name}.png", views, size=(600, 600))
