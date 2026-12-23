#!/usr/bin/env python3
# [cheesecake] Gazebo digital twin of the real robot, fed only by the panel's HTTP API (read-only)
# [cheesecake] python3 twin.py <robot[:port]> [true|false = window]   (PIN on stdin)
# [cheesecake] python3 twin.py --selftest
import http.client
import json
import math
import signal
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

import balance as bal

HERE = Path(__file__).resolve().parent
MODEL = HERE / 'model' / 'model.sdf'
WORLD = 'twin'
RATE = 30                    # [cheesecake] pose updates/s
POLL = 0.1                   # [cheesecake] s between state polls
TAU = 0.08                   # [cheesecake] pose smoothing s
AHEAD = 0.25                 # [cheesecake] max dead reckoning s
LOST_AFTER = 1.5             # [cheesecake] s without good data
TILE = 40                    # [cheesecake] wall tile, cells (2 m at 0.05)
WALL_H = 1.0
WALL_PERIOD = 1.0            # [cheesecake] min s between wall rebuilds
TILE_BUDGET = 3              # [cheesecake] tiles per rebuild: each stalls the sim ~25 ms
NOISE, NOISE_AGE = 3, 10.0   # [cheesecake] fewer changed cells than this wait this many s
MAX_SIDE, MAX_RECTS, MAX_SCAN = 2000, 5000, 2000
HIDDEN = (0.0, 0.0, -20.0, 0.0, 0.0, 0.0, 1.0)


# ---- validation: everything from the network ----
def num(v, lim=1e4):
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or abs(v) > lim:
        raise ValueError('bad number')
    return float(v)


def triple(v):
    if not isinstance(v, list) or len(v) != 3:
        raise ValueError('bad pose')
    return [num(a) for a in v]


def parse_state(raw):
    d = json.loads(raw)
    if not isinstance(d, dict) or not isinstance(d.get('frame'), str) or len(d['frame']) > 64:
        raise ValueError('not a panel state')
    scan = d.get('scan') or []
    if not isinstance(scan, list) or len(scan) > MAX_SCAN:
        raise ValueError('bad scan')
    opt = lambda k, lim: None if d.get(k) is None else num(d[k], lim)
    m = d.get('map')
    if m is not None:
        w, h, res = num(m['w'], MAX_SIDE), num(m['h'], MAX_SIDE), num(m['res'], 1.0)
        if w < 1 or h < 1 or w % 1 or h % 1 or res < 0.01:
            raise ValueError('bad map size')
        m = {'ver': num(m['ver'], 1e12), 'w': int(w), 'h': int(h), 'res': res, 'ox': num(m['ox']), 'oy': num(m['oy'])}
    height = opt('height', 10)
    return {'frame': d['frame'], 'robot': None if d.get('robot') is None else triple(d['robot']),
            'scan': [(num(p[0]), num(p[1])) for p in scan], 'map': m,
            'goal': None if d.get('goal') is None else triple(d['goal']),
            'v': opt('v', 100) or 0.0, 'w': opt('w', 100) or 0.0, 'pitch': math.radians(opt('pitch', 180) or 0.0),
            'height': min(bal.H_MAX, max(bal.H_MIN, bal.H_DEF if height is None else height)),
            'link': d.get('robot_link') is not False}


class Fatal(Exception):
    pass


class Panel:
    def __init__(self, address, pin):
        host, _, port = address.partition(':')
        self.host, self.port = host, int(port or 8081)
        self.pin, self.cookie, self.conn = pin, None, None

    def request(self, method, path, limit, body=None, headers=None):
        if self.conn is None:
            self.conn = http.client.HTTPConnection(self.host, self.port, timeout=2)
        try:
            h = dict(headers or {})
            if self.cookie:
                h['Cookie'] = self.cookie
            self.conn.request(method, path, body, h)
            r = self.conn.getresponse()
            data, end = bytearray(), time.monotonic() + 5
            while chunk := r.read1(65536):
                data += chunk
                if len(data) > limit or time.monotonic() > end:
                    raise ValueError('reply too large or too slow')
            # [cheesecake] keep it even without a PIN: a new token per poll would push out real sessions
            cookie = (r.getheader('Set-Cookie') or '').split(';')[0]
            if cookie.startswith('rig='):
                self.cookie = cookie
            return r, bytes(data)
        except BaseException:
            self.conn.close()
            self.conn = None
            raise

    def login(self):
        origin = f'http://{self.host}:{self.port}'
        r, _ = self.request('POST', '/login', 4096, json.dumps({'pin': self.pin}),
                            {'Content-Type': 'application/json', 'Origin': origin})
        if r.status in (401, 403):
            raise Fatal('PIN refused by the robot. Start the twin again with the right PIN.')
        if r.status != 200:
            time.sleep(5)          # [cheesecake] rate limit or odd reply: do not hammer
            raise ValueError(f'login failed (HTTP {r.status})')

    def get(self, path, limit):
        r, data = self.request('GET', path, limit)
        if r.status == 401:
            self.login()
            r, data = self.request('GET', path, limit)
        if r.status != 200:
            raise ValueError(f'HTTP {r.status}')
        return data


# ---- walls ----
def rectangles(mask):
    # [cheesecake] greedy: widest run, then grow down; returns (x, y, w, h)
    m, out = mask.copy(), []
    rows, cols = m.shape
    for y in range(rows):
        x = 0
        while x < cols:
            if not m[y, x]:
                x += 1
                continue
            x1 = x + 1
            while x1 < cols and m[y, x1]:
                x1 += 1
            y1 = y + 1
            while y1 < rows and m[y1, x:x1].all():
                y1 += 1
            m[y:y1, x:x1] = False
            out.append((x, y, x1 - x, y1 - y))
            x = x1
    return out


def tiles(grid, meta):
    # [cheesecake] {(tx, ty): mask} on a world-fixed cell lattice, so map growth keeps old tiles
    ys, xs = np.nonzero(grid < 64)
    res = meta['res']
    xs = xs + round(meta['ox'] / res)
    ys = ys + round(meta['oy'] / res)
    out = {}
    for x, y in zip(xs.tolist(), ys.tolist()):
        key = (x // TILE, y // TILE)
        if key not in out:
            out[key] = np.zeros((TILE, TILE), bool)
        out[key][y % TILE, x % TILE] = True
    return out


def dirty_tiles(shown, new, res, now):
    # [cheesecake] tile keys due for a rebuild, biggest change first
    score = {}
    for key, mask in new.items():
        if key not in shown or shown[key][0][1] != res:
            score[key] = TILE * TILE + int(mask.sum())
        else:
            n = int((shown[key][0][0] ^ mask).sum())
            if n >= NOISE or (n and now - shown[key][2] >= NOISE_AGE):
                score[key] = n
    score.update({key: TILE * TILE for key in shown if key not in new})
    return sorted(score, key=score.get, reverse=True)


def box(name, x, y, z, size, rgb):
    c = f'{rgb} 1'
    return (f'<visual name="{name}"><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose><cast_shadows>false</cast_shadows>'
            f'<geometry><box><size>{size}</size></box></geometry>'
            f'<material><ambient>{c}</ambient><diffuse>{c}</diffuse></material></visual>')


def model_xml(name, visuals, z=0.0):
    return (f'<model name="{name}"><static>true</static><pose>0 0 {z} 0 0 0</pose>'
            f'<link name="link">{visuals}</link></model>')


def tile_sdf(name, key, rects, res):
    vis = ''.join(box(f'b{i}', (key[0] * TILE + x + w / 2) * res, (key[1] * TILE + y + h / 2) * res, WALL_H / 2,
                      f'{w * res:.3f} {h * res:.3f} {WALL_H}', '0.35 0.55 0.75')
                  for i, (x, y, w, h) in enumerate(rects))
    return f'<?xml version="1.0"?><sdf version="1.11">{model_xml(name, vis)}</sdf>'


# ---- robot puppet ----
def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def place(x, y, z, yaw, pitch, local, q):
    # [cheesecake] body point + joint pitch q -> world (x y z qx qy qz qw)
    lx, ly, lz = local
    bx = lx * math.cos(pitch) + lz * math.sin(pitch)
    bz = -lx * math.sin(pitch) + lz * math.cos(pitch)
    quat = qmul((0, 0, math.sin(yaw / 2), math.cos(yaw / 2)),
                (0, math.sin((pitch + q) / 2), 0, math.cos((pitch + q) / 2)))
    return (x + bx * math.cos(yaw) - ly * math.sin(yaw), y + bx * math.sin(yaw) + ly * math.cos(yaw), z + bz, *quat)


def robot_parts():
    # [cheesecake] {link name: (side y, visuals xml)} from model.sdf
    out = {}
    for link in ET.parse(MODEL).getroot().find('model').findall('link'):
        vis = link.findall('visual')
        if not vis:
            continue
        for v in vis:
            for flag in v.findall('visibility_flags'):
                v.remove(flag)
            for uri in v.iter('uri'):
                uri.text = str(MODEL.parent / uri.text)
        pose = [float(a) for a in (link.findtext('pose') or '0 0 0 0 0 0').split()]
        out[link.get('name')] = (pose[1], ''.join(ET.tostring(v, encoding='unicode') for v in vis))
    return out


def body_poses(h, spin):
    # [cheesecake] {link: (body xyz without y, joint pitch)}
    out = {'base_link': ((0.0, 0.0), 0.0)}
    for chain, sx in (('back', -1), ('front', 1)):
        a_t, a_s = bal.ik(h, sx)
        knee = (sx * bal.HIP_X + bal.THIGH * math.cos(a_t), bal.THIGH * math.sin(a_t))
        for i, side in enumerate(('left', 'right')):
            out[f'{side}_{chain}_thigh'] = ((sx * bal.HIP_X, 0.0), bal.ZERO[chain][0] - a_t)
            out[f'{side}_{chain}_shank'] = (knee, bal.ZERO[chain][1] - a_s)
            out[f'{side}_wheel'] = ((0.0, -h), spin[i])
    return out


def world_sdf(parts):
    models = ''.join(model_xml(n, vis, -20) for n, (_, vis) in parts.items())
    models += model_xml('lost', box('v', 0, 0, 0, '0.14 0.14 0.14', '1 0.05 0.05'), -20)
    models += model_xml('goal', box('v', 0, 0, 0.3, '0.06 0.06 0.6', '1 0.5 0') +
                        box('a', 0.12, 0, 0.58, '0.2 0.05 0.05', '1 0.5 0'), -20)
    grey = '<material><ambient>0.3 0.3 0.32 1</ambient><diffuse>0.3 0.3 0.32 1</diffuse></material>'
    floor = f'<visual name="v"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>{grey}</visual>'
    plug = lambda f, n, inner='': f'<plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}">{inner}</plugin>'
    return (f'<?xml version="1.0"?><sdf version="1.11"><world name="{WORLD}">'
            '<physics name="p" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>'
            + plug('physics', 'Physics') + plug('user-commands', 'UserCommands') + plug('scene-broadcaster', 'SceneBroadcaster')
            + plug('sensors', 'Sensors', '<render_engine>ogre2</render_engine>')
            + '<scene><ambient>0.7 0.7 0.7 1</ambient><background>0.7 0.75 0.8 1</background><shadows>false</shadows></scene>'
            '<light type="directional" name="sun"><direction>-0.3 0.2 -0.9</direction><diffuse>0.7 0.7 0.7 1</diffuse></light>'
            + model_xml('floor', floor) + models + '</world></sdf>')


# ---- runtime ----
class Twin:
    def __init__(self, panel):
        self.panel = panel
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.st = self.grid = None
        self.good_t = 0.0
        self.error = 'not connected yet'
        self.fatal = None

    def poll(self):
        ver, next_map = None, 0.0
        while not self.stop.is_set():
            t = time.monotonic()
            try:
                st = parse_state(self.panel.get('/state.json', 2_000_000))
                with self.lock:
                    self.st = st
                    if st['link']:
                        self.good_t, self.error = time.monotonic(), None
                    else:
                        self.error = 'panel answers but has no robot data'
                m = st['map']
                if m and m['ver'] != ver and t >= next_map:
                    size = m['w'] * m['h']
                    data = self.panel.get(f"/map.bin?v={int(m['ver'])}", size + MAX_SIDE * 64)
                    if len(data) == size:      # [cheesecake] else the map changed between the two requests
                        with self.lock:
                            self.grid = (np.frombuffer(data, np.uint8).reshape(m['h'], m['w']), m)
                        ver, next_map = m['ver'], t + WALL_PERIOD
            except Fatal as e:
                self.fatal = str(e)
                return
            except Exception as e:         # [cheesecake] network or bad data: keep trying
                self.error = f'{type(e).__name__}: {e}'[:120]
                ver = None
                self.stop.wait(0.5)
            self.stop.wait(max(0.0, POLL - (time.monotonic() - t)))


def run(address, gui):
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.marker_pb2 import Marker
    from gz.msgs10.marker_v_pb2 import Marker_V
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node

    panel = Panel(address, sys.stdin.readline().rstrip('\r\n'))
    twin = Twin(panel)
    parts = robot_parts()
    world = Path('/tmp/twin.sdf')
    world.write_text(world_sdf(parts))
    url = f'http://{panel.host}:{panel.port}'

    def quit_(*_):
        twin.stop.set()
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, quit_)

    gz = subprocess.Popen(['gz', 'sim', '-r', '-v', '1', *([] if gui else ['-s', '--headless-rendering']), str(world)])
    pose_node, wall_node = Node(), Node()

    def call(node, service, msg, kind=None, timeout=1000):
        ok, rep = node.request(f'/world/{WORLD}/{service}' if service[0] != '/' else service,
                               msg, kind or type(msg), Boolean, timeout)
        return ok and rep.data

    def walls():
        shown, old, seen, seq, scan_t, build_t = {}, [], None, 0, 0.0, 0.0
        while not twin.stop.wait(0.2):
            with twin.lock:
                grid, st = twin.grid, twin.st
            for name in old[:]:            # [cheesecake] remove one cycle after the new one: no flicker
                if call(wall_node, 'remove', Entity(name=name, type=Entity.MODEL), Entity):
                    old.remove(name)
            t0 = time.monotonic()
            if grid is not seen and t0 - build_t >= WALL_PERIOD:
                build_t = t0
                data, meta = grid
                new = tiles(data, meta)
                due = dirty_tiles(shown, new, meta['res'], t0)
                budget = TILE_BUDGET if shown else len(due)     # [cheesecake] first build: everything
                done, ok = 0, True
                for key in due[:budget]:
                    if key not in new:
                        old.append(shown.pop(key)[1])
                        continue
                    rects = rectangles(new[key])
                    if sum(v[3] for k, v in shown.items() if k != key) + len(rects) > MAX_RECTS:
                        print(f'twin: more than {MAX_RECTS} wall boxes, some walls not drawn', flush=True)
                        break
                    seq += 1
                    name = f'wall_{seq}'
                    if not call(wall_node, 'create', EntityFactory(sdf=tile_sdf(name, key, rects, meta['res'])),
                                EntityFactory):
                        ok = False
                        continue
                    if key in shown:
                        old.append(shown[key][1])
                    shown[key] = ((new[key], meta['res']), name, t0, len(rects))
                    done += 1
                # [cheesecake] small or over-budget changes: keep looking at this grid
                if ok and not dirty_tiles(shown, new, meta['res'], float('inf')):
                    seen = grid
                if done:
                    print(f"twin: walls {meta['w']}x{meta['h']} cells, {sum(v[3] for v in shown.values())} boxes, "
                          f"{done} tiles rebuilt in {(time.monotonic() - t0) * 1000:.0f} ms", flush=True)
            if gui and st and time.monotonic() - scan_t > 0.4:
                scan_t = time.monotonic()
                m = Marker(ns='scan', id=1, type=Marker.LINE_LIST, action=Marker.ADD_MODIFY)
                m.material.ambient.g = m.material.diffuse.g = m.material.emissive.g = 1.0
                m.material.ambient.a = m.material.diffuse.a = m.material.emissive.a = 1.0
                for x, y in st['scan']:
                    m.point.add(x=x, y=y, z=0.0)
                    m.point.add(x=x, y=y, z=0.25)
                if not st['scan']:
                    m.action = Marker.DELETE_MARKER
                call(wall_node, '/marker_array', Marker_V(marker=[m]), Marker_V, 200)

    threading.Thread(target=twin.poll, daemon=True).start()
    threading.Thread(target=walls, daemon=True).start()
    print('=' * 60)
    print(f' DIGITAL TWIN of {address} (view only)')
    print(f' DRIVE THE ROBOT HERE:  {url}')
    print(' Stop: Ctrl+C')
    print('=' * 60, flush=True)

    cur, spin, lost, last = None, [0.0, 0.0], None, time.monotonic()
    while not twin.stop.wait(1 / RATE):
        if gz.poll() is not None:
            print('twin: Gazebo exited, stopping')
            break
        if twin.fatal:
            print(f'twin: {twin.fatal}')
            break
        now = time.monotonic()
        dt, last = now - last, now
        with twin.lock:
            st, good_t, error = twin.st, twin.good_t, twin.error
        is_lost = now - good_t > LOST_AFTER
        if is_lost != lost and (good_t or error != 'not connected yet'):
            if is_lost:
                print(f'twin: LINK LOST ({error or 'no reply'}); pose frozen, retrying {url}', flush=True)
            else:
                print('twin: link OK', flush=True)
            lost = is_lost
        if st and not is_lost and st['robot'] and (st['frame'] in ('map', 'odom') or not cur):
            x, y, yaw = st['robot']
            age = min(now - good_t, AHEAD)    # [cheesecake] dead reckon between polls
            yaw_t = yaw + st['w'] * age
            x += st['v'] * age * math.cos(yaw)
            y += st['v'] * age * math.sin(yaw)
            want = [x, y, yaw_t, st['pitch'], st['height']]
            if cur is None or math.hypot(x - cur[0], y - cur[1]) > 1.0:
                cur = want
            else:
                k = 1 - math.exp(-dt / TAU)
                cur = [c + k * (math.remainder(w - c, math.tau) if i == 2 else w - c)
                       for i, (c, w) in enumerate(zip(cur, want))]
            for i, side in enumerate((-1, 1)):
                spin[i] = math.remainder(spin[i] + (st['v'] + side * st['w'] * bal.TRACK / 2) / bal.R * dt, math.tau)
        msg = Pose_V()

        def add(name, p):
            q = msg.pose.add(name=name)
            q.position.x, q.position.y, q.position.z = p[:3]
            q.orientation.x, q.orientation.y, q.orientation.z, q.orientation.w = p[3:]

        x, y, yaw, pitch, h = cur or [0.0, 0.0, 0.0, 0.0, bal.H_DEF]
        z = bal.R + h * math.cos(pitch)
        for name, ((lx, lz), q) in body_poses(h, spin).items():
            add(name, place(x, y, z, yaw, pitch, (lx, parts[name][0], lz), q))
        add('lost', (x, y, z + 0.4, 0, 0, 0, 1) if is_lost else HIDDEN)
        goal = st and st['goal']
        add('goal', (goal[0], goal[1], 0, 0, 0, math.sin(goal[2] / 2), math.cos(goal[2] / 2)) if goal else HIDDEN)
        call(pose_node, 'set_pose_vector', msg, Pose_V, 200)

    twin.stop.set()
    if gz.poll() is None:
        gz.send_signal(signal.SIGINT)
        try:
            gz.wait(8)
        except subprocess.TimeoutExpired:
            gz.kill()
    sys.exit(1 if twin.fatal else 0)


def selftest():
    # [cheesecake] puppet FK must reproduce model.sdf at the default height
    root = ET.parse(MODEL).getroot().find('model')
    poses = body_poses(bal.H_DEF, [0, 0])
    for link in root.findall('link'):
        if link.get('name') in poses and link.get('name') != 'base_link':
            px, _, pz = [float(a) for a in link.findtext('pose').split()][:3]
            (x, z), q = poses[link.get('name')]
            assert math.hypot(x - px, z - pz) < 1e-4 and abs(q) < 1e-9, link.get('name')
    assert abs(place(1, 2, 3, math.pi / 2, 0, (0.1, 0, 0), 0)[1] - 2.1) < 1e-9
    # [cheesecake] rectangles cover exactly the occupied cells
    mask = np.random.default_rng(1).random((TILE, TILE)) < 0.4
    cover = np.zeros(mask.shape, int)
    for x, y, w, h in rectangles(mask):
        cover[y:y + h, x:x + w] += 1
    assert (cover == mask).all()
    assert len(rectangles(np.ones((TILE, TILE), bool))) == 1
    good = {'frame': 'map', 'robot': [1, 2, 0], 'scan': [], 'map': {'ver': 1, 'w': 4, 'h': 4, 'res': 0.05, 'ox': 0, 'oy': 0},
            'goal': None, 'v': None, 'w': 0, 'pitch': 1, 'height': 9}
    assert parse_state(json.dumps(good))['height'] == bal.H_MAX
    for k, v in (('robot', [1, 2]), ('robot', [float('nan'), 0, 0]), ('robot', ['1', 0, 0]), ('frame', 5),
                 ('scan', [[0, 0]] * (MAX_SCAN + 1)), ('map', {**good['map'], 'w': 10**6}),
                 ('map', {**good['map'], 'res': 0}), ('v', float('inf'))):
        try:
            parse_state(json.dumps({**good, k: v}))
            raise AssertionError(f'accepted {k}={str(v)[:40]}')
        except ValueError:
            pass
    a = np.zeros((TILE, TILE), bool)
    b = a.copy()
    b[0, 0] = True
    shown = {(0, 0): ((a, 0.05), 'n', 100.0, 0)}
    assert dirty_tiles(shown, {(0, 0): b}, 0.05, 101) == [] and dirty_tiles(shown, {(0, 0): b}, 0.05, 200) == [(0, 0)]
    assert dirty_tiles(shown, {}, 0.05, 101) == [(0, 0)] and dirty_tiles({}, {(1, 1): b}, 0.05, 0) == [(1, 1)]
    ET.fromstring(world_sdf(robot_parts()))
    print('selftest ok')


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        selftest()
    else:
        run(sys.argv[1], len(sys.argv) < 3 or sys.argv[2] == 'true')
