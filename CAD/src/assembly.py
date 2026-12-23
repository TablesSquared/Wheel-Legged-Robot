# [cheesecake] full robot, robot frame: X forward, Y left, Z up, origin = body centre, mm
# usage: assembly.py [vendor|v2]
import sys, re, os, itertools
from concurrent.futures import ProcessPoolExecutor
import numpy as np, cadquery as cq
from common import ROOT, render, to_mesh, shape_of
from design import loc, SHELL, PI_X, PI_Y, PCB_Z, LX, LY, LZ

def R(deg, ax):
    a, c, s = np.radians(deg), 0, 0; c, s = np.cos(a), np.sin(a); M = np.eye(4)
    i, j = {'x': (1, 2), 'y': (2, 0), 'z': (0, 1)}[ax]; M[i, i] = M[j, j] = c; M[i, j] = -s; M[j, i] = s; return M
def T(x, y, z):
    M = np.eye(4); M[:3, 3] = x, y, z; return M

def joints():
    s = open(ROOT + '/wheel_legged_urdf_pkg.urdf', encoding='utf8').read(); J = {}
    for j in re.findall(r'<joint.*?</joint>', s, re.S):
        g = lambda p: re.search(p, j, re.S).group(1)
        x = [float(v) * 1000 for v in g(r'xyz="(.*?)"').split()]; r = [np.degrees(float(v)) for v in g(r'rpy="(.*?)"').split()]
        J[g(r'child\s+link="(.*?)"')] = (g(r'parent\s+link="(.*?)"'), T(*x) @ R(r[2], 'z') @ R(r[1], 'y') @ R(r[0], 'x'))
    return J

FLIP = R(180, 'x')
BLK, GREY, STEEL, NEW, NEW2, RUB = (.17, .18, .2), (.42, .44, .48), (.72, .73, .75), (.95, .5, .12), (.98, .68, .3), (.08, .08, .09)

def layout(kind):
    """List of (name, step file, 4x4, colour)."""
    J = joints(); L = []
    def fk(l): return R(np.degrees(.0033107), 'y') if l == 'base_link' else fk(J[l][0]) @ J[l][1]  # [cheesecake] removes the 0.19 deg URDF export tilt
    add = lambda n, f, M, c: L.append((n, f, M, c))
    P, C = 'Parts/', 'components/'
    top = 'up_shell' if kind == 'vendor' else 'top_case_v2'
    add(top, P + top, SHELL if kind == 'vendor' else np.eye(4), GREY if kind == 'vendor' else NEW2)
    add('down_shell', P + 'down_shell', R(90, 'z') @ FLIP @ T(110, -19.717, 60), GREY)
    add('front_shell', P + 'front_shell', SHELL, GREY)
    add('back_shell', P + 'back_shell', R(-90, 'z') @ T(110, -19.717, 60), GREY)
    c = T(39.5, -87.717, 24.9)
    for s, a in (('left', 90), ('right', -90)):
        add(s + '_side_plate', P + 'laleral_disc', T(0, 100 if a > 0 else -100, 0) @ R(a, 'z') @ FLIP @ c, BLK)
        y = 1 if a > 0 else -1
        for f, x in (('front', 42.5), ('back', -42.5)):
            add(f'{s}_{f}_motor', C + 'motor_fs6010_8', T(x, y * 110, 0) @ (np.eye(4) if y > 0 else R(180, 'z')) @ R(-90, 'x') @ R(201, 'z'), STEEL)
        add(s + '_latch_pin', P + 'bolt_pin', T(-103.69, y * 110, 30) @ R(-90 * y, 'x'), BLK)
        F, B = fk(s + '_front_motor_link'), fk(s + '_back_motor_link')
        l4, l3, wh = fk(s + '_l4_link'), fk(s + '_l3_link'), fk(s + '_wheel_motor_link')
        o = lambda k: J[f'{s}_{k}_link'][1][:3, 3]
        ang = lambda v: np.degrees(np.arctan2(v[1], v[0]))
        l1M = F @ R(ang(o('l1')), 'z') @ T(0, 0, 30) @ FLIP
        l4M = B @ R(ang(o('l4')), 'z') @ T(0, 0, 15) @ FLIP
        l3M = l4 @ T(*o('l3')[:2], 8.8) @ R(ang(o('l3')) + 180, 'z')
        l2f = fk(s + '_l1_link'); w = np.linalg.inv(l2f) @ wh[:, 3]
        l2M = l2f @ T(0, 0, -23.8) @ R(ang(w), 'z')
        print(kind, s, 'l2 pivot distance to wheel axis', round(float(np.hypot(*w[:2])), 3), '(part 240)')
        for n, f, M in (('l1', 'l1_150mm', l1M), ('l2', 'l2', l2M), ('l3', 'l3', l3M), ('l4', 'l4_150mm', l4M)): add(f'{s}_{n}', P + f, M, BLK)
        for n, M, xs in (('l1', l1M, [150]), ('l2', l2M, [0, 240]), ('l3', l3M, [240]), ('l4', l4M, [150])):
            for x in xs:
                add(f'{s}_{n}_bearing_{x}a', C + 'bearing_f6800', M @ T(x, 0, 0), STEEL)
                add(f'{s}_{n}_bearing_{x}b', C + 'bearing_f6800', M @ T(x, 0, 15) @ FLIP, STEEL)
        add(s + '_wheel_motor', C + 'motor_fs6010_8', l3 @ T(0, 0, 27) @ R(147 if y > 0 else 258, 'z'), STEEL)
        hub = wh @ T(0, 0, 15.25) @ R(66 if y > 0 else 86, 'z') @ R(-90, 'y')
        add(s + '_wheel_hub', P + 'wheel_hub', hub, BLK); add(s + '_wheel_hub_1', P + 'wheel_hub_1', hub @ R(-45, 'x'), BLK)
        add(s + '_tyre', C + 'tyre_8x2125', wh @ T(0, 0, -33.2), RUB)
    # [cheesecake] internals: tray from its own vendor coordinates; bar, bracket_1 height and battery inferred
    add('tray', P + 'bracket_2', SHELL, GREY)
    add('battery_bar', P + 'bracket_3', SHELL @ T(-76.5, -37.033, -81.5) @ R(90, 'z'), GREY)
    add('board_bracket', P + 'bracket_1', SHELL @ T(-146.263, -8.797, -56.5) @ R(90, 'z'), GREY)
    add('battery', C + 'lipo_6s_4000', T(0, 0, -21.5) @ R(180, 'z'), (.85, .65, .1))
    add('clamp_tray', P + 'screw_top_tray', T(0, 0, 19.5), BLK)
    add('clamp_screw', P + 'screw_m20', T(0, 0, 64.5) @ FLIP @ R(270, 'z'), BLK)
    M = R(-90, 'z') @ T(110, -19.717, 60)
    add('power_switch', C + 'switch_16mm', M @ T(-170, -98.78, -59.93) @ R(90, 'x'), (.8, .1, .1))
    add('voltmeter', C + 'voltmeter_48x29', M @ T(-56, -97.28, -60) @ R(90, 'x'), (.35, .05, .05))
    if kind == 'v2':
        add('pi_lidar_housing', P + 'pi_lidar_housing', np.eye(4), NEW); add('pi_lid', P + 'pi_lid', np.eye(4), NEW2)
        add('raspberry_pi', C + 'raspberry_pi4b', T(PI_X, PI_Y, PCB_Z) @ R(180, 'z'), (.1, .5, .22))
        add('lidar_stl19p', C + 'lidar_stl19p', T(LX, LY, LZ), (.12, .12, .14))
    return L

_c = {}
def part(f):
    if f not in _c: _c[f] = cq.importers.importStep(f'{ROOT}/{f}.step').val()
    return _c[f]

def clash(a):
    (n1, f1, M1, _), (n2, f2, M2, _) = a
    try: return n1, n2, round(part(f1).moved(loc(M1)).intersect(part(f2).moved(loc(M2))).Volume(), 1)
    except Exception as e: return n1, n2, 'ERR ' + str(e)[:60]

if __name__ == '__main__':
    kind = (sys.argv[1:] or ['v2'])[0]; L = layout(kind)
    A = cq.Assembly(name='biped_' + kind)
    for n, f, M, c in L: A.add(part(f), name=n, loc=loc(M), color=cq.Color(*c))
    A.export(f'{ROOT}/Parts/ASSEMBLY_{kind}.step')
    mesh = {f: to_mesh(part(f), .2, .3) for f in {l[1] for l in L}}
    I, bb = [], {}
    for n, f, M, c in L:
        m = mesh[f].copy(); m.apply_transform(M); bb[n] = m.bounds; I.append((m, c, n))
    V = ((1, -1.3, .55), (-1, 1.1, .7))
    render([i[:2] for i in I], f'renders/assembly_{kind}.png', V, (1000, 900))
    hide = ('left_side', 'front_shell', 'left_front', 'left_back', 'left_l', 'left_w', 'left_t')
    render([i[:2] for i in I if not i[2].startswith(hide)], f'renders/assembly_{kind}_inside.png', ((1, .9, .5),), (1300, 900))
    up = {'top': 60, 'clamp_s': 95, 'pi_lidar': 130, 'raspberry': 175, 'pi_lid': 225, 'lidar_': 200, 'up_shell': 60}
    ex = []
    for m, c, n in I:
        d = next((v for k, v in up.items() if n.startswith(k)), 0)
        if n.startswith('pi_lidar'): d = 130
        if not n.startswith(('left_l', 'right_l', 'left_w', 'right_w', 'left_t', 'right_t')):
            m = m.copy(); m.apply_translation((0, 0, d)); ex.append((m, c))
    render(ex, f'renders/exploded_{kind}.png', ((1, -1.2, .6), (-1, 1.2, .6)), (900, 1100))
    P = [(a, b) for a, b in itertools.combinations(L, 2) if (np.minimum(bb[a[0]][1], bb[b[0]][1]) - np.maximum(bb[a[0]][0], bb[b[0]][0]) > .05).all()]
    print(kind, len(L), 'instances', len(P), 'pairs to check')
    with ProcessPoolExecutor(2) as ex2:
        for r in ex2.map(clash, P, chunksize=4):
            if isinstance(r[2], str) or r[2] > .5: print('CLASH', kind, *r, 'mm3', flush=True)
