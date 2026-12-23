# [cheesecake] bought components; frame: origin = mounting face centre, Z away from mount, mm
import os, math
import cadquery as cq
from common import ROOT, save, render

V = cq.Vector

# [cheesecake] helpers
def box(x, y, z, at=(0, 0, 0)):
    return cq.Workplane().box(x, y, z, centered=(True, True, False)).translate(at)

def cyl(d, h, at=(0, 0, 0), dir=(0, 0, 1)):
    return cq.Workplane(obj=cq.Solid.makeCylinder(d / 2, h, V(*at), V(*dir)))

def rrect(x, y, h, r, at=(0, 0, 0)):
    return box(x, y, h, at).edges("|Z").fillet(r)

def pcb(x, y, t=1.6, hole=0, inset=2.5, r=1):
    b = rrect(x, y, t, r)
    if hole:
        for sx in (-1, 1):
            for sy in (-1, 1):
                b = b.cut(cyl(hole, t, (sx * (x / 2 - inset), sy * (y / 2 - inset), 0)))
    return b

def fuse(base, *parts):
    for p in parts:
        base = base.union(p)
    return base.clean()

# [cheesecake] STL-19P: datasheet unless noted
def lidar():
    s, zb, zt = 38.59, 22.2, 35.0
    body = cq.Workplane().center(0, -0.095).rect(s, s).extrude(zb, taper=2)
    body = body.edges(cq.selectors.InverseSelector(cq.selectors.StringSyntaxSelector("|X or |Y"))).fillet(4.5)
    holes = [(23.4, -8.62), (-23.4, -8.62), (0, 23.3)]
    for x, y in holes:
        # [cheesecake] tab 3.5 thick, r3.58: vendor LD19 mesh
        if x:
            tab = box(abs(x) - 16, 7.16, 3.5, (math.copysign((abs(x) + 16) / 2, x), y, 0))
        else:
            tab = box(7.16, y - 16, 3.5, (0, (y + 16) / 2, 0))
        body = fuse(body, tab, cyl(7.2, 3.5, (x, y, 0)))
    for x, y in holes:
        body = body.cut(cyl(2.5, 3.5, (x, y, 0))).cut(cyl(4.46, 2, (x, y, 0)))
    h = zt - zb
    rb = 35.29 / 2 + h * math.tan(math.radians(1.5))
    cap = cq.Workplane(obj=cq.Solid.makeCone(rb, 35.29 / 2, h, V(0, 0, zb), V(0, 0, 1))).faces(">Z").fillet(1)
    body = fuse(body, cap)
    # [cheesecake] ZH1.5 4P on -Y face: size from vendor photo
    face = -(s / 2 - 5.1 * math.tan(math.radians(2)))
    body = body.cut(box(9.3, 4, 3.9, (0, face + 1.6, 3.15)))
    for i in range(4):
        body = body.union(box(0.5, 3.6, 0.5, ((i - 1.5) * 1.5, face + 2.0, 4.85)))
    # [cheesecake] 0 deg mark at +X
    tri = cq.Workplane().workplane(offset=zt - 0.3).polyline([(15.6, 0), (13, 1.5), (13, -1.5)]).close().extrude(0.3)
    return body.cut(tri).clean()

# [cheesecake] Pi 4B from official 2D drawing; X long axis, z0 = PCB underside
def pi4b():
    t = 1.4
    def at(x, y, w, d, h):
        return box(w, d, h, (x - 42.5, y - 28, t))
    b = rrect(85, 56, t, 3)
    for x in (3.5, 61.5):
        for y in (3.5, 52.5):
            b = b.cut(cyl(2.7, t, (x - 42.5, y - 28, 0)))
    return fuse(b,
        at(32.5, 52.5, 50.8, 5, 8.5),                                   # GPIO
        at(11.2, 2.6, 9, 7.6, 3.2),                                     # USB-C
        at(26.0, 2.8, 7.8, 8.4, 3.0), at(39.5, 2.8, 7.8, 8.4, 3.0),     # micro HDMI
        at(54, 5, 7, 12, 6),                                            # AV jack
        at(77, 45.75, 21.6, 16, 13.5),                                  # Ethernet
        at(79, 27, 17.6, 13.4, 16), at(79, 9, 17.6, 13.4, 16),          # USB
        at(4, 28, 4, 22, 5.5), at(46.5, 11.5, 4, 22, 5.5),              # DSI, CSI
        at(29.25, 32.5, 15, 15, 2.4))                                   # SoC

# [cheesecake] CP2102 adapter: all estimated
def cp2102():
    t = 1.6
    return fuse(pcb(30, 18, t),
        box(7, 7, 0.9, (0, 0, t)),
        box(6, 8, 2.8, (-13.5, 0, t)),    # micro-USB
        box(4.5, 9, 4.2, (12.7, 0, t)))   # ZH 4P

# [cheesecake] pack 135x42x41 from BOM; leads and XT60 estimated
def lipo():
    p = rrect(135, 42, 41, 4)
    w = [cyl(5.5, 26, (67, y, 22), (1, 0, 0)) for y in (-4, 4)]
    return fuse(p, *w, box(17, 15.8, 8.1, (101, 0, 18)))

# [cheesecake] tyre: OD 185, W 53 from vendor mesh; ID and holes estimated; axis Z
def tyre():
    # [cheesecake] bore 143.6 with 152.6 flange seats, matched to the printed wheel halves
    W, ro, ri, rs = 53.0, 92.5, 71.8, 76.3
    pts = [(rs, 0), (ro, 0), (ro, W), (rs, W), (rs, 48.4), (ri, 48.4), (ri, 5.5), (rs, 5.5)]
    ring = cq.Workplane("XZ").polyline(pts).close().revolve(360, (0, 0), (0, 1))
    ring = ring.edges(cq.selectors.RadiusNthSelector(-1)).fillet(10)
    for i in range(30):
        a = 2 * math.pi * i / 30
        ring = ring.cut(cyl(6, W, (81 * math.cos(a), 81 * math.sin(a), 0)))
    return ring

# [cheesecake] 16 mm switch: estimated; z0 = bezel underside on panel
def switch16():
    s = fuse(cyl(18, 2), cyl(13, 1, (0, 0, 2)), cyl(15.8, 19, (0, 0, -19)))
    for x in (-4, 0, 4):
        s = s.union(box(1, 2.8, 6, (x, 0, -25)))
    return s

# [cheesecake] 48x29 voltmeter: estimated (similar part 48x29x21, cutout 45.5x26.5); z0 = panel face
def voltmeter():
    s = fuse(box(48, 29, 2.5), box(45.3, 26, 19, (0, 0, -19)))
    return s.cut(box(36, 18, 0.8, (0, 0, 1.7)))

# [cheesecake] ESP32 + IMU board: estimated
def esp32_imu():
    t = 1.6
    return fuse(pcb(70, 50, t, 3.2, 3),
        box(18, 25.5, 3.1, (-12, 8, t)),      # ESP32 module
        box(4, 4, 1, (12, 0, t)),             # IMU
        box(9, 7.4, 3.2, (-31.5, -8, t)),     # USB
        box(30, 2.5, 8.5, (8, -19, t)), box(30, 2.5, 8.5, (8, 19, t)))

def xt30(x, y, z):
    return box(13.5, 5.5, 10, (x, y, z)).cut(box(11.5, 3.5, 6, (x, y, z + 4)))

# [cheesecake] 8-way XT30(2+2) board: estimated
def pdb_xt30():
    t = 1.6
    return fuse(pcb(80, 50, t, 3.2, 3), *[xt30(x, y, t) for x in (-27, -9, 9, 27) for y in (-14, 14)])

# [cheesecake] 190 A board: estimated
def ocp_190a():
    t = 2.0
    b = fuse(pcb(60, 40, t, 3.2, 3),
        box(12, 14, 9, (-22, 0, t)), box(12, 14, 9, (22, 0, t)),
        box(20, 24, 4.5, (0, 0, t)))
    for x in (-22, 22):
        b = b.cut(cyl(5, 4, (x, 0, t + 5)))
    return b

# [cheesecake] CAN module: estimated
def can_module():
    t = 1.6
    return fuse(pcb(32, 22, t, 2.5, 2), box(5, 6, 1.6, (0, 0, t)),
        box(8, 10, 8.5, (11, 0, t)), box(2.5, 10, 8.5, (-13, 0, t)))

# [cheesecake] SP3485 TTL-RS485: estimated
def rs485():
    t = 1.6
    return fuse(pcb(44, 16, t), box(5, 4, 1.6, (0, 0, t)),
        box(8, 10, 8.5, (17, 0, t)), box(2.5, 10, 8.5, (-19, 0, t)))

# [cheesecake] active buzzer module: estimated
def buzzer():
    t = 1.6
    return fuse(pcb(32, 13, t), cyl(12, 8.5, (6, 0, t)), box(2.5, 7.6, 6, (-14, 0, t))).cut(cyl(2.5, 3, (6, 0, t + 5.5)))

# [cheesecake] HotRC F10A: 28x15 from BOM, rest estimated
def f10a():
    return fuse(rrect(28, 15, 10, 1), cyl(1.2, 20, (14, 4, 7), (1, 0, 0))).cut(box(5, 12, 7, (-11.5, 0, 3)))

# [cheesecake] F6800ZZ: 10x19x5, flange 21x1 from supplier listings; axis Z
def bearing():
    b = fuse(cyl(19, 5), cyl(21, 1)).cut(cyl(10, 5))
    groove = cyl(17, 0.4).cut(cyl(12, 0.4))
    return b.cut(groove).cut(groove.translate((0, 0, 4.6)))

PARTS = dict(lidar_stl19p=lidar, raspberry_pi4b=pi4b, cp2102_adapter=cp2102, lipo_6s_4000=lipo,
             tyre_8x2125=tyre, switch_16mm=switch16, voltmeter_48x29=voltmeter, esp32_imu_board=esp32_imu,
             pdb_xt30_8way=pdb_xt30, overcurrent_190a=ocp_190a, can_module=can_module,
             rs485_sp3485=rs485, buzzer_module=buzzer, hotrc_f10a=f10a, bearing_f6800=bearing)

COLOR = dict(tyre_8x2125=(.2, .2, .22), lidar_stl19p=(.3, .3, .34), lipo_6s_4000=(.25, .4, .7))

def main():
    for n, fn in PARTS.items():
        s = fn()
        save(s, f"components/{n}.step")
        r = cq.importers.importStep(os.path.join(ROOT, f"components/{n}.step")).val()
        bb = r.BoundingBox()
        print(n, r.isValid(), len(r.Solids()), round(r.Volume()), round(bb.xlen, 2), round(bb.ylen, 2), round(bb.zlen, 2), "z", round(bb.zmin, 2))
        assert r.isValid() and r.Volume() > 0
        render([(s, COLOR.get(n, (.6, .62, .66)))], f"renders/comp_{n}.png",
               views=((1, -1.2, .8), (0, 0, 1), (0, -1, 0)), size=(500, 450))

if __name__ == "__main__":
    main()
