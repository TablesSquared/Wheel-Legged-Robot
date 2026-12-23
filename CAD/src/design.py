# [cheesecake] new parts, robot frame: X forward, Y left, Z up, origin = body centre, mm
import sys
import numpy as np, cadquery as cq
from OCP.gp import gp_Trsf
from common import ROOT, save, render, shape_of
from parts_shells import shell_body, Y0
V = cq.Vector

def loc(M):
    t = gp_Trsf(); t.SetValues(*[float(x) for x in np.asarray(M)[:3].ravel()]); return cq.Location(t)

SHELL = np.array([[0, -1, 0, 19.717], [1, 0, 0, 110], [0, 0, 1, 60], [0, 0, 0, 1.]])  # [cheesecake] vendor shell frame to robot

def box(x0, x1, y0, y1, z0, z1, r=0):
    b = cq.Workplane().box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))
    return b.edges('|Z').fillet(r) if r else b

def cyl(x, y, d, z0, z1):
    return cq.Workplane(origin=(x, y, z0)).circle(d / 2).extrude(z1 - z0)

def hexa(x, y, af, z0, z1):
    return cq.Workplane(origin=(x, y, z0)).polygon(6, af / np.cos(np.pi / 6)).extrude(z1 - z0)

TOP = 60.0
SHELL_Y = (-75.72, -40.72, 39.28, 74.28)                      # [cheesecake] vendor hole rows
SHELL_HOLES = [(sx * 55, y) for sx in (-1, 1) for y in SHELL_Y]
BOLTS = [(-55, -75.72), (-55, -40.72), (55, -75.72), (55, -40.72), (55, 39.28), (25, 39.28)]
# [cheesecake] Raspberry Pi 4B/5: board centre, USB to rear, USB-C side inward
PI_X, PI_Y, FLOOR, POST = 0.5, -65.0, 3.0, 4.0
PCB_Z = TOP + FLOOR + POST
PI_HOLES = [(PI_X + dx, PI_Y + dy) for dx in (39, -19) for dy in (-24.5, 24.5)]
WX0, WX1, WY0, WY1, T = -47.0, 47.0, -96.5, -33.0, 2.5
WALL_TOP = PCB_Z + 17.5 + 1.0                                 # [cheesecake] USB-A stack top + 1
LID_T = 2.5
LID_POSTS = [(-40, -98.5), (40, -98.5), (-30, -31.0)]
# [cheesecake] LiDAR scan plane is 27.2 above its base; keeps the vendor laser TF height 103.85
LX, LY, LZ = 45.0, 0.0, 103.85 - 27.2
LIDAR_HOLES = [(LX + 23.4, LY - 8.62), (LX - 23.4, LY - 8.62), (LX, LY + 23.3)]

def clamp_thread():
    # [cheesecake] female M20 x 2.5 cutter, same V as vendor top shell
    P, ri, r1, r2, z0, h = 2.5, 8.6, 8.75, 10.915, TOP - 15, 20.0
    prof = [(ri, .005), (r1, .005), (r2, P / 2), (r1, P - .005), (ri, P - .005)]
    hx = [cq.Wire.makeHelix(P, h, r, center=V(0, 0, z0 + dz)) for r, dz in prof]
    f = [cq.Face.makeRuledSurface(hx[i], hx[(i + 1) % 5]) for i in range(5)]
    f += [cq.Face.makeFromWires(cq.Wire.makePolygon([w.positionAt(e) for w in hx], close=True)) for e in (0, 1)]
    ridge = cq.Workplane(obj=cq.Solid.makeSolid(cq.Shell.makeShell(f)).fix())
    return ridge, cyl(0, 0, 17.5, TOP - 15, TOP + 5)

def top_case_v2():
    s = shape_of(shell_body([(Y0, 50.41), (Y0, 50.41)], (-1, 1))).moved(loc(SHELL))
    p = cq.Workplane(obj=s)
    # [cheesecake] underside pockets: 10 wall to 5 skin, ribs between
    for x0, x1, y0, y1 in [(-47, -3, -87, -35), (3, 47, -87, -35), (-47, -3, 35, 87), (3, 47, 35, 87),
                           (18, 47, -29, 29), (-47, -18, -8, 29)]:
        p = p.cut(box(x0, x1, y0, y1, TOP - 11, TOP - 5, 4))
    p = p.union(cyl(25, 39.28, 11, TOP - 10, TOP - 4))        # [cheesecake] boss for the inner bolt
    for x, y in SHELL_HOLES + [(25, 39.28)]:
        p = p.cut(cyl(x, y, 3.4, TOP - 11, TOP + 1))
    for x, y in BOLTS:
        p = p.cut(hexa(x, y, 5.7, TOP - 11, TOP - 7.4))       # [cheesecake] M3 nut from inside
    p = p.cut(box(-50, -16, -25.5, -14.5, TOP - 11, TOP + 1, 5.4))  # [cheesecake] cable slot to Pi power side
    ridge, core = clamp_thread()
    return p.cut(core).cut(ridge)

def housing():
    zf = TOP + FLOOR
    p = box(-60, 60, -98, -33, TOP, zf, 3).union(box(17.5, 60, -40, 45, TOP, zf, 3))
    # [cheesecake] Pi bay walls
    p = p.union(box(WX0, WX1, WY0, WY1, TOP, WALL_TOP, 3).cut(box(WX0 + T, WX1 - T, WY0 + T, WY1 - T, zf, WALL_TOP + 1, 1)))
    for x, y in LID_POSTS:
        p = p.union(cyl(x, y, 7, TOP, WALL_TOP))
    for x, y in LID_POSTS:
        p = p.cut(cyl(x, y, 2.5, WALL_TOP - 12, WALL_TOP + 1))  # [cheesecake] M3 self-tap
    for x, y in PI_HOLES:
        p = p.union(cyl(x, y, 6.5, TOP, PCB_Z)).cut(cyl(x, y, 2.1, TOP + 1, PCB_Z + 1))  # [cheesecake] M2.5 self-tap
    # [cheesecake] openings reach the top edge so they print without bridges
    p = p.cut(box(WX0 - 1, WX0 + T + .01, PI_Y - 27, PI_Y + 27, PCB_Z - 1, WALL_TOP + 1))   # USB, Ethernet (Pi 4B and 5)
    p = p.cut(box(-17, 40, WY1 - T - .01, WY1 + 1, PCB_Z - 1, WALL_TOP + 1))                # USB-C, HDMI, AV
    p = p.cut(box(WX1 - T - .01, WX1 + 1, PI_Y - 8, PI_Y + 8, zf, WALL_TOP + 1))            # SD card
    for i in range(9):
        x = -32 + 8 * i
        p = p.cut(box(x - 1.5, x + 1.5, WY0 - 1, WY0 + T + .01, PCB_Z + 2, WALL_TOP - 3))   # vents
    # [cheesecake] LiDAR pedestal, hollow, 45 deg front corbel
    ped = box(17.5, 60, -20, 29, TOP, LZ, 3)
    cor = (cq.Workplane('XZ', origin=(0, -3, 0))
           .polyline([(55, zf), (60, zf), (72.5, LZ - 1.15), (72.5, LZ), (55, LZ)]).close().extrude(11.5))
    ped = ped.union(cor).cut(box(20.5, 57, -17, 26, zf, LZ - 4, 2))
    ped = ped.cut(box(26, 52, -21, -16.9, zf, LZ - 4)).cut(box(17, 20.6, 0, 18, zf, LZ - 4))   # cable ports
    p = p.union(ped)
    for x, y in LIDAR_HOLES:
        p = p.cut(cyl(x, y, 2.6, TOP - 1, LZ + 1)).cut(hexa(x, y, 5.1, TOP - 1, LZ - 2.6))     # [cheesecake] M2.5 nut from below
    for x, y in BOLTS:
        p = p.cut(cyl(x, y, 3.4, TOP - 1, zf + 1))
    return p.clean()

def lid():
    z0, z1 = WALL_TOP, WALL_TOP + LID_T
    p = box(WX0, WX1, WY0, WY1, z0, z1, 3)
    for x, y in LID_POSTS:
        p = p.union(cyl(x, y, 7, z0, z1))
    for x, y in LID_POSTS:
        p = p.cut(cyl(x, y, 3.4, z0 - 1, z1 + 1))
    for i in range(9):
        x = -12 + 5 * i
        p = p.cut(box(x - 1.25, x + 1.25, PI_Y - 20, PI_Y + 20, z0 - 1, z1 + 1, 1.2))       # [cheesecake] vents over SoC
    return p.clean()

PARTS = dict(top_case_v2=top_case_v2, pi_lidar_housing=housing, pi_lid=lid)

if __name__ == '__main__':
    for n, f in PARTS.items():
        if sys.argv[1:] and n not in sys.argv[1:]: continue
        p = f(); s = shape_of(p); b = s.BoundingBox()
        print(n, 'valid', s.isValid(), 'solids', len(s.Solids()), 'cm3', round(s.Volume() / 1000, 1),
              'x', round(b.xmin, 1), round(b.xmax, 1), 'y', round(b.ymin, 1), round(b.ymax, 1), 'z', round(b.zmin, 1), round(b.zmax, 1))
        assert s.isValid() and len(s.Solids()) == 1, n
        save(p, f'Parts/{n}.step')
        render([(p, (.55, .62, .72))], f'renders/new_{n}.png', ((-1, 1.1, .9), (1, -1.2, .8), (.6, -.8, -1)), (700, 600))
