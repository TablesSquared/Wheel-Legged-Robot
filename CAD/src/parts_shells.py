import math
import cadquery as cq
from common import load_stl, check, save, render

# [cheesecake] shared datums (mm), original STL coords
Y0 = 19.717                  # top/bottom shell mid-plane in Y
XA, XB = -210.0, -10.0       # shell end faces
XC = -110.0                  # shell mid X
RO, WALL = 60.0, 10.0        # outer arc radius, wall
FLAT = 60.0                  # half width of flat top; arc centres at Y0 +/- FLAT, z=-RO
ZB, ZLIP = -20.0, -22.0      # bottom face, lip tip
LIP_IN, LIP_OUT = 90.0, 97.137
LIP_X = [(-200, -190), (-115, -105), (-30, -20)]
END_T = 10.0                 # solid end block thickness
NOTCH_Z, NOTCH_R = -15.0, 5.0
END_D, END_DEPTH = 5.0, 15.0
END_HOLES = [(0, -7.0), (-40.818, -7.0), (40.818, -7.0), (-81.637, -11.618), (81.637, -11.618)]  # (y-Y0, z)

# [cheesecake] front/back shells: same axis as top shell arc
CY, CZ = Y0 - FLAT, -RO
RI = 54.0                    # inner arc radius
YBK = -77.72                 # flat mating face
BOSS_R = 7.0
BOSSES = [(-83.975, -30.0), (-93.283, -60.0), (-83.975, -90.0)]


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane().box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cyl_x(y, z, d, x0, x1):
    return cq.Workplane('YZ', origin=(x0, 0, 0)).center(y, z).circle(d / 2).extrude(x1 - x0)


def cyl_z(x, y, d, z0, z1):
    return cq.Workplane('XY', origin=(0, 0, z0)).center(x, y).circle(d / 2).extrude(z1 - z0)


def arch(r, ztop, x0, x1):
    # [cheesecake] flat top + two arcs about (Y0 +/- FLAT, -RO), down to ZB
    w = math.sqrt(r * r - (ZB + RO) ** 2)
    a = (math.asin((ZB + RO) / r) + math.pi / 2) / 2  # mid-arc angle
    mw, mz = r * math.cos(a), -RO + r * math.sin(a)
    return (cq.Workplane('YZ', origin=(x0, 0, 0))
            .moveTo(Y0 - FLAT - w, ZB)
            .threePointArc((Y0 - FLAT - mw, mz), (Y0 - FLAT, ztop))
            .lineTo(Y0 + FLAT, ztop)
            .threePointArc((Y0 + FLAT + mw, mz), (Y0 + FLAT + w, ZB))
            .close().extrude(x1 - x0))


def notch(yc, hw, x0, x1):
    # [cheesecake] underside recess in end block, R5 top corners
    r, k, z0 = NOTCH_R, NOTCH_R / math.sqrt(2), ZB - 3
    a, b = yc - hw, yc + hw
    return (cq.Workplane('YZ', origin=(x0, 0, 0))
            .moveTo(a, z0).lineTo(a, ZB)
            .threePointArc((a + r - k, ZB + k), (a + r, NOTCH_Z))
            .lineTo(b - r, NOTCH_Z)
            .threePointArc((b - r + k, ZB + k), (b, ZB))
            .lineTo(b, z0).close().extrude(x1 - x0))


def shell_body(notches, lip_sides):
    p = arch(RO, 0.0, XA, XB)
    p = p.cut(arch(RO - WALL, -WALL, XA + END_T, XB - END_T))
    for (yc, hw), (x0, x1) in zip(notches, [(XA, XA + END_T), (XB - END_T, XB)]):
        p = p.cut(notch(yc, hw, x0, x1))
    for side in lip_sides:
        for x0, x1 in LIP_X:
            y0, y1 = sorted((Y0 + side * LIP_IN, Y0 + side * LIP_OUT))
            p = p.union(box(x0, x1, y0, y1, ZLIP, ZB))
    for dy, z in END_HOLES:
        p = p.cut(cyl_x(Y0 + dy, z, END_D, XA, XA + END_DEPTH))
        p = p.cut(cyl_x(Y0 + dy, z, END_D, XB - END_DEPTH, XB))
    return p


def up_shell():
    p = shell_body([(Y0, 50.41), (Y0, 50.41)], (-1, 1))
    xh = -110.72  # [cheesecake] plain hole pattern is 0.72 off mid X in the vendor part
    holes = [(3.3, dx, dy) for dx in (-75, -40, 40, 75) for dy in (-55, 55)]
    holes += [(3.3, dx, dy) for dx in (-40, 40) for dy in (-25, 25)]
    holes += [(6.0, dx, dy) for dx in (-80, 80) for dy in (-45, 45)]
    holes += [(6.0, -45, 0), (6.0, 45, 0), (15.0, 0, -45), (15.0, 0, 45)]
    for d, dx, dy in holes:
        p = p.cut(cyl_z(xh + dx, Y0 + dy, d, -WALL - 1, 1))
    # [cheesecake] printed thread: major 21.83, minor 17.5, pitch 2.5 (60 deg V); modelled at minor dia
    p = p.cut(cyl_z(XC, Y0, 17.5, -WALL - 1, 1))
    return p.clean()


def down_shell():
    p = shell_body([(Y0 - 5, 55.0), (Y0 + 5, 55.0)], (1,))
    # [cheesecake] 10 x 10 pockets mid X, both sides
    for side in (-1, 1):
        y0, y1 = sorted((Y0 + side * 85, Y0 + side * 95))
        p = p.cut(box(-115, -105, y0, y1, ZB - 3, NOTCH_Z))
    # [cheesecake] underside bosses d8 x 3; four have R3 root fillet
    boss_d, boss_z, fil = 8.0, -13.0, 3.0
    small = [(x, Y0 + dy) for x in (-134.415, -85.415) for dy in (-19.087, 38.913)]
    plain = [(-45.49, Y0 - 14.767), (-59.49, Y0 + 14.233)]
    r, k = boss_d / 2, fil / math.sqrt(2)
    for x, y in small:
        b = (cq.Workplane('XZ', origin=(x, y, 0))
             .moveTo(0, -9.5).lineTo(r + fil, -9.5).lineTo(r + fil, -WALL)
             .threePointArc((r + fil - k, boss_z + k), (r, boss_z))
             .lineTo(0, boss_z).close().revolve(360, (0, 0), (0, 1)))
        p = p.union(b)
    for x, y in plain:
        p = p.union(cyl_z(x, y, boss_d, boss_z, -9.5))
    for x, y in small + plain:
        p = p.cut(cyl_z(x, y, 3.0, boss_z - 1, 1))
    # [cheesecake] counterbored holes: d3.5 through, d7 x 5 deep from top
    for dx in (-85, -29, 29, 85):
        for dy in (-55, 55):
            p = p.cut(cyl_z(XC + dx, Y0 + dy, 3.5, -WALL - 1, 1))
            p = p.cut(cyl_z(XC + dx, Y0 + dy, 7.0, -5.0, 1))
    return p.clean()


def side_cover():
    # [cheesecake] common body of front/back shells
    p = cyl_x(CY, CZ, 2 * RO, XA, XB).intersect(box(XA, XB, CY - RO - 1, YBK, -100, -20))
    p = p.cut(cyl_x(CY, CZ, 2 * RI, XA, XB).intersect(box(XA - 1, XB + 1, -120, -40, -83, -37)))
    p = p.cut(box(XA - 1, XB + 1, BOSSES[0][0], -70, -90, -30))  # flat face stops at the boss circles
    y, z = BOSSES[1]
    h = math.sqrt(BOSS_R ** 2 - (-89.905 - y) ** 2)  # middle boss is flat-sided at z +/- h
    mid = cyl_x(y, z, 2 * BOSS_R, XA, XB).union(box(XA, XB, -95.0, -89.905, z - h, z + h))
    p = p.union(mid.intersect(box(XA, XB, -100, -70, z - h, z + h)))
    for y, z in (BOSSES[0], BOSSES[2]):
        p = p.union(cyl_x(y, z, 2 * BOSS_R, XA, XB))
    for y, z in BOSSES:
        p = p.cut(cyl_x(y, z, END_D, XA, XA + END_DEPTH))
        p = p.cut(cyl_x(y, z, END_D, XB - END_DEPTH, XB))
    return p


def front_shell():
    return side_cover().clean()


def back_shell():
    p = side_cover()
    # [cheesecake] chamfer 5 x 5.3 on top mating edge
    p = p.cut(cq.Workplane('YZ', origin=(XA, 0, 0))
              .polyline([(-83.0, -20.0), (YBK + 1, -20.0 - 5.0 * (YBK + 1 + 83) / (YBK + 83)),
                         (YBK + 1, -19.0), (-83.0, -19.0)]).close().extrude(XB - XA))

    def cyl_y(d, y0, y1):
        return cq.Workplane('XZ', origin=(0, y1, 0)).center(-170.0, -59.93).circle(d / 2).extrude(y1 - y0)

    # [cheesecake] stepped round port: d22 outer, d16 neck, d25 inner
    p = p.cut(cyl_y(22.0, -102, -98.78)).cut(cyl_y(16.0, -99, -95.2)).cut(cyl_y(25.0, -95.28, -70))
    # [cheesecake] rectangular window 48.5 x 30 with inner ledge
    win = box(-80.25, -31.75, -102, -70, -75, -45)
    ledge = box(-80.25, -31.75, -97.28, -94.28, -75, -45).cut(box(-79, -33, -98, -94, -73.5, -46.5))
    return p.cut(win.cut(ledge)).clean()


def laleral_disc():
    X0, T = -39.5, 10.0
    zc, ya, yb, R = -24.9, 27.702, 147.702, 60.0
    p = (cq.Workplane('YZ', origin=(X0, 0, 0))
         .moveTo(ya, zc - R).lineTo(yb, zc - R).threePointArc((yb + R, zc), (yb, zc + R))
         .lineTo(ya, zc + R).threePointArc((ya - R, zc), (ya, zc - R)).close().extrude(T))

    # [cheesecake] two identical motor openings
    for c in (45.202, 130.202):
        def P(u, z):
            return (c + u, z)
        cut = (cq.Workplane('YZ', origin=(X0 - 1, 0, 0))
               .moveTo(*P(-22.782, -6.16))
               .threePointArc(P(0, zc - 29.5), P(22.782, -6.16))
               .lineTo(*P(22.782, 0))
               .threePointArc(P(20.18, 2.15), P(17.41, 4.012))
               .lineTo(*P(17.41, 17.1))
               .threePointArc(P(16.531, 19.221), P(14.41, 20.1))
               .lineTo(*P(-4.5, 20.1))
               .threePointArc(P(-6.621, 19.221), P(-7.5, 17.1))
               .lineTo(*P(-7.5, 10.181))
               .threePointArc(P(-8.161, 8.402), P(-9.754, 7.41))
               .threePointArc(P(-16.603, 4.482), P(-22.782, 0))
               .close().extrude(T + 2))
        p = p.cut(cut)

    def bore(y, z, d, x0):
        return cyl_x(y, z, d, x0, X0 + T + 1)

    # [cheesecake] motor bolts: 7 x d3.5 on PCD 74, 45 deg pitch, about each opening
    for c in (45.202, 130.202):
        for i in (0, 2, 3, 4, 5, 6, 7):
            a = math.radians(22.5 + 45 * i)
            y = c + 37 * math.cos(a)
            p = p.cut(bore(y, zc + 37 * math.sin(a), 3.5, X0 - 1))
    # [cheesecake] rim holes d3.6; (y, z). d6 x 1 cbore on straights, d7.9 x 3 cbore at the ends
    shallow = [(6.065, 23.482), (46.883, 28.1), (87.702, 28.1), (128.52, 28.1), (169.339, 23.482),
               (6.065, -73.282), (46.883, -77.9), (87.702, -77.9), (128.52, -77.9), (169.339, -73.282)]
    deep = [(-15.99, 5.1), (-25.298, -24.9), (-15.99, -54.9),
            (191.294, 5.244), (200.701, -24.725), (191.493, -54.755)]
    for pts, d, depth in ((shallow, 6.0, 1.0), (deep, 7.9, 3.0)):
        for y, z in pts:
            p = p.cut(bore(y, z, 3.6, X0 - 1)).cut(bore(y, z, d, X0 + T - depth))
    return p.clean()


PARTS = [up_shell, down_shell, front_shell, back_shell, laleral_disc]

if __name__ == '__main__':
    for f in PARTS:
        n = f.__name__
        p = f()
        check(p, n)
        save(p, f'Parts/{n}.step')
        views = ((1, -.6, .8), (-1, .6, -.8)) if n != 'laleral_disc' else ((1, -.3, .2), (-1, .3, .2))
        if n in ('front_shell', 'back_shell'):
            views = ((.5, -1, .4), (-.5, 1, .4))
        render([(load_stl(n), (.55, .62, .72))], f'renders/part_{n}_ref.png', views)
        render([(p, (.85, .65, .4))], f'renders/part_{n}.png', views)
