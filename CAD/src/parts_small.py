import math, os, sys
import cadquery as cq
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import check, save, render, load_stl

V = cq.Vector


# [cheesecake] helpers
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane().box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cyl(x, y, d, z0, z1):
    return cq.Workplane().center(x, y).circle(d / 2).extrude(z1 - z0).translate((0, 0, z0))


def path(start, segs, z0, h):
    """segs: ('L', end) or ('A', centre, end, +1 ccw / -1 cw). Returns extruded prism."""
    wp, p = cq.Workplane().workplane(offset=z0).moveTo(*start), start
    for s in segs:
        if s[0] == 'L':
            wp, p = wp.lineTo(*s[1]), s[1]
            continue
        _, c, e, d = s
        r = math.dist(c, p)
        a0 = math.atan2(p[1] - c[1], p[0] - c[0])
        sweep = (d * (math.atan2(e[1] - c[1], e[0] - c[0]) - a0)) % (2 * math.pi)
        a = a0 + d * sweep / 2
        wp, p = wp.threePointArc((c[0] + r * math.cos(a), c[1] + r * math.sin(a)), e), e
    return wp.close().extrude(h)


def revolve(pts):
    """pts in (r, z), full turn about Z."""
    return cq.Workplane('XZ').polyline(pts).close().revolve(360, (0, 0), (0, 1))


def bracket_1():
    T, R = 3.0, 3.0                       # [cheesecake] plate thickness, corner radius
    X0, X1, Y0, Y1 = -3.0, 61.0, -3.0, 52.0
    W = 6.0                               # [cheesecake] frame width
    CX, CY, RB, RF = 29.0, 49.0, 5.0, 10.0  # [cheesecake] top bump
    dx = math.sqrt((RB + RF) ** 2 - 13.0 ** 2)
    xa, xb = CX - dx, CX + dx

    def bump_pts(yedge, cyf):
        # [cheesecake] tangent points between bump arc and blend arcs
        k = RF / (RF + RB)
        ta = (xa + (CX - xa) * k, cyf + (CY - cyf) * k)
        return ta, (2 * CX - ta[0], ta[1])

    ta, tb = bump_pts(Y1, Y1 + RF)
    outer = path((0, Y0), [
        ('L', (X1 - R, Y0)), ('A', (X1 - R, Y0 + R), (X1, Y0 + R), 1),
        ('L', (X1, Y1 - R)), ('A', (X1 - R, Y1 - R), (X1 - R, Y1), 1),
        ('L', (xb, Y1)), ('A', (xb, Y1 + RF), tb, -1), ('A', (CX, CY), ta, 1), ('A', (xa, Y1 + RF), (xa, Y1), -1),
        ('L', (0, Y1)), ('A', (0, Y1 - R), (X0, Y1 - R), 1),
        ('L', (X0, 0)), ('A', (0, 0), (0, Y0), 1)], 0, T)
    ix0, ix1, iy0, iy1 = X0 + W, X1 - W, Y0 + W, Y1 - W
    ua, ub = bump_pts(iy1, iy1 - RF)
    inner = path((ix0, iy0), [
        ('L', (ix1, iy0)), ('L', (ix1, iy1)),
        ('L', (xb, iy1)), ('A', (xb, iy1 - RF), ub, 1), ('A', (CX, CY), ua, -1), ('A', (xa, iy1 - RF), (xa, iy1), 1),
        ('L', (ix0, iy1))], 0, T)
    plate = outer.cut(inner)
    bosses = [(9.5, 16.75), (9.5, 32.25), (48.3, 16.75), (48.3, 32.25)]
    for x, y in bosses:                   # [cheesecake] tabs, width 6, round end
        edge = ix0 if x < CX else ix1
        plate = plate.union(box(min(x, edge), max(x, edge), y - 3, y + 3, 0, T)).union(cyl(x, y, 6, 0, T))
    plate = plate.clean()
    foot = outer.val()
    for x, y in bosses:                   # [cheesecake] d5 boss, 2 high, R1 root fillet
        b = (cq.Workplane('XZ').moveTo(0, T).lineTo(3.5, T)
             .threePointArc((2.5 + 1 - math.cos(math.pi / 4), T + 1 - math.sin(math.pi / 4)), (2.5, T + 1))
             .lineTo(2.5, 5).lineTo(0, 5).close().revolve(360, (0, 0), (0, 1)).translate((x, y, 0)))
        tab = cyl(x, y, 6, T, 5).union(box(x - 5 if x < CX else x, x if x < CX else x + 5, y - 3, y + 3, T, 5))
        plate = plate.union(b.intersect(tab))
    for x, y in bosses:
        plate = plate.cut(cyl(x, y, 2.0, -1, 6))
    for x, y in [(0, 0), (58, 0), (0, 49), (58, 49), (CX, CY)]:
        plate = plate.cut(cyl(x, y, 3.5, -1, 6))
    return plate.clean()


def bracket_2():
    X0, X1, Y0, Y1 = -199.75, -76.25, -45.0327, 84.4673
    Z0, Zm, Z1 = -87.5, -83.5, -81.5      # [cheesecake] bottom, deck underside, top
    y = lambda v: Y0 + v
    part = box(X0, X1, Y0, Y1, Z0, Z1)

    # [cheesecake] left window with mounting ears
    L, R = -190.5, -144.25
    eL, eR, eR2 = -180.837, -153.837, -146.263
    a, b, c = y(44.2376), y(94.2376), y(36.236)   # ear centre rows
    F, E, C = 2.8, 4.0, 5.0               # [cheesecake] ear fillet, ear radius, corner radius
    y0, y1 = y(9.25), y(120.25)

    def left_ear(yc):   # [cheesecake] travelling -Y down the left wall
        return [('L', (L, yc + E + F)), ('A', (L + F, yc + E + F), (L + F, yc + E), 1),
                ('L', (eL, yc + E)), ('A', (eL, yc), (eL, yc - E), -1),
                ('L', (L + F, yc - E)), ('A', (L + F, yc - E - F), (L, yc - E - F), 1)]

    segs = [('L', (L + C, y1)), ('A', (L + C, y1 - C), (L, y1 - C), 1)]
    segs += left_ear(b) + left_ear(a)
    segs += [('L', (L, y0 + C)), ('A', (L + C, y0 + C), (L + C, y0), 1),
             ('L', (R - C, y0)), ('A', (R - C, y0 + C), (R, y0 + C), 1),
             # lower right: double ear (d3 at eR2 and eR)
             ('L', (R, c - E)), ('L', (eR2, c - E)), ('A', (eR2, c), (eR2 - E, c), -1),
             ('L', (eR2 - E, a - E - F)), ('A', (eR2 - E - F, a - E - F), (eR2 - E - F, a - E), 1),
             ('L', (eR, a - E)), ('A', (eR, a), (eR, a + E), -1),
             ('L', (R - F, a + E)), ('A', (R - F, a + E + F), (R, a + E + F), 1),
             ('L', (R, b - E - F)), ('A', (R - F, b - E - F), (R - F, b - E), 1),
             ('L', (eR, b - E)), ('A', (eR, b), (eR, b + E), -1),
             ('L', (R - F, b + E)), ('A', (R - F, b + E + F), (R, b + E + F), 1),
             ('L', (R, y1 - C)), ('A', (R - C, y1 - C), (R - C, y1), 1)]
    part = part.cut(path((R - C, y1), segs, Z0 - 1, 8))

    # [cheesecake] three right slots; middle strip x -125..-95 is a 4 deep underside pocket
    sx0, sx1, dx0, dx1 = -134.25, -85.75, -125.0, -95.0
    for ya, yb, fa, fb in [(9.25, 41.75, C, 0), (49.75, 79.75, 0, 0), (87.75, 120.25, 0, C)]:
        s = box(sx0, sx1, y(ya), y(yb), Z0 - 1, Z1 + 1)
        if fa or fb:
            s = s.edges('|Z').edges('<Y' if fa else '>Y').fillet(C)
        pocket = s.intersect(box(dx0, dx1, y(14.25 if fa else ya), y(115.25 if fb else yb), Z0 - 1, Zm))
        through = s.cut(box(dx0, dx1, Y0, Y1, Z0 - 2, Z1 + 2))
        part = part.cut(through).cut(pocket)

    for d, pts in {
        3.5: [(-195.263, c), (-195.263, b), (-195, y(9.75)), (-195, y(119.75)), (-139, y(9.75)),
              (-139, y(119.75)), (-81, y(9.75)), (-81, y(119.75))],
        3.0: [(eL, a), (eL, b), (eR, a), (eR, b), (eR2, c), (eR2, b)],
        3.3: [(-139, y(21.875)), (-139, y(64.75)), (-139, y(107.625)), (-81, y(17.75)), (-81, y(111.75))],
    }.items():
        for x, yy in pts:
            part = part.cut(cyl(x, yy, d, Z0 - 1, Z1 + 1))
    return part.clean()


def bracket_3():
    LEN, S, D = 129.5, 9.0, 3.5           # [cheesecake] square bar, M3 clearance
    part = box(0, LEN, 0, S, 0, S)
    for x in (9.75, 103.75):              # [cheesecake] holes along Z
        part = part.cut(cyl(x, S / 2, D, -1, S + 1))
    for x in (27.75, 121.75):             # [cheesecake] holes along Y
        part = part.cut(cq.Workplane('XZ').center(x, S / 2).circle(D / 2).extrude(-(S + 2)).translate((0, -1, 0)))
    return part


def cable_organizer():
    PITCH, H, W = 28.0, 5.0, 8.0          # [cheesecake] hole pitch, ear height, width
    foot = cq.Workplane().center(PITCH / 2, 0).slot2D(PITCH + W, W).extrude(10)
    # [cheesecake] saddle profile in XZ: R5 shoulders, R1 roots
    cx, cz, r, f = 9.0, 5.0, 5.0, 1.0
    fx = cx - math.sqrt((r + f) ** 2 - f ** 2)
    t = (cx + (fx - cx) * r / (r + f), cz + f * r / (r + f))
    m = lambda p: (PITCH - p[0], p[1])
    k = math.cos(math.pi / 4)
    a0 = math.atan2(t[1] - cz, t[0] - cx)
    am = (a0 + math.pi / 2) / 2
    mid = (cx + r * math.cos(am), cz + r * math.sin(am))
    fm = lambda: (fx + f * math.cos((-math.pi / 2 + a0 - math.pi) / 2),
                  cz + f + f * math.sin((-math.pi / 2 + a0 - math.pi) / 2))
    prof = (cq.Workplane('XZ').moveTo(-4, 0).lineTo(9, 0).lineTo(9, 3)
            .threePointArc((11 - 2 * k, 3 + 2 * k), (11, 5)).lineTo(17, 5)
            .threePointArc((17 + 2 * k, 3 + 2 * k), (19, 3)).lineTo(19, 0).lineTo(32, 0).lineTo(32, H)
            .lineTo(*m((fx, cz))).threePointArc(m(fm()), m(t))
            .threePointArc(m(mid), m((cx, cz + r))).lineTo(cx, cz + r)
            .threePointArc(mid, t).threePointArc(fm(), (fx, cz)).lineTo(-4, H).close()
            .extrude(W / 2 + 1, both=True))
    part = foot.intersect(prof)
    for x in (0, PITCH):
        part = part.cut(cyl(x, 0, 3.5, -1, 11))
    return part.clean()


def cable_organizer_1():
    PITCH, W, T, D = 28.0, 8.0, 5.0, 3.4
    return (cq.Workplane().center(PITCH / 2, 0).slot2D(PITCH + W, W).extrude(T)
            .cut(cyl(0, 0, D, -1, T + 1)).cut(cyl(PITCH, 0, D, -1, T + 1)))


def bolt_pin():
    # [cheesecake] d12 x 10 cap: d6 socket, d2.5 bore, d7.85 pocket, 1 mm chamfer
    return revolve([(3, 0), (6, 0), (6, 10), (4.925, 10), (3.925, 9), (3.925, 7.3),
                    (1.25, 7.3), (1.25, 4.4), (3, 4.4)])


def screw_top_tray():
    return revolve([(3, 0), (15, 0), (15, 2), (5.35, 2), (5.35, 7), (1.75, 7), (1.75, 2), (3, 2)])


def screw_m20():
    P, R_MIN, R_MAJ = 2.5, 7.685, 9.85    # [cheesecake] sharp 60 deg V, right hand
    PHASE = 1.142                         # [cheesecake] root z at angle 0
    Z_A, Z_B = 3.5, 43.0                  # [cheesecake] threaded length
    z0, height = PHASE - P, 19 * P
    ri = R_MIN - 0.05
    prof = [(ri, 0.005), (R_MIN, 0.005), (R_MAJ, P / 2), (R_MIN, P - 0.005), (ri, P - 0.005)]
    helix = [cq.Wire.makeHelix(P, height, r, center=V(0, 0, z0 + dz)) for r, dz in prof]
    faces = [cq.Face.makeRuledSurface(helix[i], helix[(i + 1) % 5]) for i in range(5)]
    for end in (0, 1):                    # [cheesecake] planar end caps
        pts = [h.positionAt(end) for h in helix]
        faces.append(cq.Face.makeFromWires(cq.Wire.makePolygon(pts, close=True)))
    ridge = cq.Solid.makeSolid(cq.Shell.makeShell(faces)).fix()
    ridge = cq.Workplane(obj=ridge).intersect(cyl(0, 0, 2 * R_MAJ + 1, Z_A, Z_B))
    core = cyl(0, 0, 2 * R_MIN, Z_A, Z_B)
    body = revolve([(0, -2.5), (12.5, -2.5), (12.5, 2.5), (10, 2.5), (10, Z_A), (0, Z_A)])
    part = body.union(core.union(ridge))
    return part.cut(cyl(0, 0, 11, 37, 44)).cut(cyl(0, 0, 3, 27, 37.001))


PARTS = [bracket_1, bracket_2, bracket_3, cable_organizer, cable_organizer_1, bolt_pin, screw_m20, screw_top_tray]

if __name__ == '__main__':
    for fn in PARTS:
        n = fn.__name__
        if sys.argv[1:] and n not in sys.argv[1:]:
            continue
        p = fn()
        check(p, n)
        save(p, f'Parts/{n}.step')
        render([(p, (.6, .7, .85))], f'renders/part_{n}.png', ((0, 0, 1), (1, -1.2, .8), (-1, 1, -.9)), size=(700, 700))
