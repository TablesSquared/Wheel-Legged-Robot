#!/usr/bin/env python3
# [cheesecake] are the odometry, LiDAR mounting and IMU calibrated? THE ROBOT DRIVES: clear 2.5 m ahead
# [cheesecake] python3 calibrate.py --ros-args -p use_sim_time:=true   [--distance 1.5]
# [cheesecake] python3 calibrate.py --selftest     math on synthetic data, no ROS
import math
import sys
import time
from pathlib import Path

import numpy as np

V, W = 0.15, 0.4                     # [cheesecake] m/s, rad/s
# [cheesecake] PASS limits
TOL_DIST, TOL_TRACK = 0.02, 0.03     # [cheesecake] fraction
TOL_LYAW, TOL_LXY = 1.0, 0.02        # [cheesecake] deg, m
TOL_PITCH, TOL_LEVEL, TOL_GYRO = 1.0, 5.0, 0.01   # [cheesecake] deg vs truth, deg without truth, rad/s


def rot(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def relative(a, b):
    # [cheesecake] pose b seen from pose a (x, y, yaw) -> (dx, dy), dyaw
    return rot(-a[2]) @ np.subtract(b[:2], a[:2]), math.remainder(b[2] - a[2], math.tau)


def track_factor(scale, true_yaw, odom_yaw):
    # [cheesecake] scale = radius factor; take it out so only the track error is left
    return scale * odom_yaw / true_yaw


def normals(pts, k=8):
    d = ((pts[:, None] - pts[None]) ** 2).sum(2)
    near = pts[np.argsort(d, axis=1)[:, :k]]
    c = near - near.mean(1, keepdims=True)
    val, vec = np.linalg.eigh(c.transpose(0, 2, 1) @ c)
    return vec[:, :, 0], val[:, 0] < 0.1 * val[:, 1]     # [cheesecake] keep straight-wall points only


def match(a, b, th, t, iters=60):
    # [cheesecake] point-to-line ICP: find (th, t) so that a ~ rot(th) b + t
    n, good = normals(a)
    a, n = a[good], n[good]
    t = np.array(t, float)
    for i in range(iters):
        p = b @ rot(th).T + t
        d = ((p[:, None] - a[None]) ** 2).sum(2)
        j = d.argmin(1)
        keep = d[np.arange(len(p)), j] < max(0.05, 0.5 * 0.9 ** i) ** 2
        if keep.sum() < 20:
            break
        p, q, m = p[keep], a[j[keep]], n[j[keep]]
        r = ((p - q) * m).sum(1)
        J = np.column_stack((m[:, 1] * p[:, 0] - m[:, 0] * p[:, 1], m))
        s = np.sqrt(np.minimum(1, 0.02 / np.maximum(np.abs(r), 1e-9)))   # [cheesecake] Huber
        x = np.linalg.lstsq(J * s[:, None], -r * s, rcond=None)[0]
        th += x[0]
        t = rot(x[0]) @ t + x[1:]
    p = b @ rot(th).T + t
    d = ((p[:, None] - a[None]) ** 2).sum(2)
    j = d.argmin(1)
    r = np.abs(((p - a[j]) * n[j]).sum(1))[d[np.arange(len(p)), j] < 0.01]
    ok = len(r) > 0.4 * len(b) and np.median(r) < 0.03
    return th, t, ok


def lidar_yaw(a, b, d, th, p):
    # [cheesecake] straight run: the walls must move exactly opposite to the robot
    th_s, t, ok = match(a, b, th, d + (rot(th) - np.eye(2)) @ p)
    v = d + (rot(th_s) - np.eye(2)) @ p
    return math.remainder(math.atan2(v[1], v[0]) - math.atan2(t[1], t[0]), math.tau), ok


def lidar_xy(a, b, d, th, p, yaw):
    # [cheesecake] half turn on the spot: an off-centre scanner also moves, which gives its x/y
    th_s, t, ok = match(a, b, th, rot(-yaw) @ (d + (rot(th) - np.eye(2)) @ p))
    return np.linalg.solve(rot(th_s) - np.eye(2), rot(yaw) @ t - d), ok


def judge(rows):
    # [cheesecake] rows: (name, measured, expected, correction text, limit, ok override)
    bad = 0
    print(f'\n{"check":<22}{"measured":>10}{"expected":>10}  {"limit":<8}{"result":<7}correction')
    for name, got, want, fix, lim, *ok in rows:
        passed = (ok[0] if ok else True) and abs(got - want) <= lim
        bad += not passed
        print(f'{name:<22}{got:>10.4f}{want:>10.4f}  {"+-" + format(lim, "g"):<8}{"PASS" if passed else "CHECK":<7}{fix}')
    print(f'\n{"ALL PASS" if not bad else f"{bad} to CHECK"}')
    return bad


def run():
    import signal

    import rclpy
    import tf2_ros
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from sensor_msgs.msg import Imu, LaserScan

    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'SLAM Navigation'))
    from web_view import yaw_of

    def pitch_of(o):
        return math.degrees(math.asin(max(-1.0, min(1.0, 2 * (o.w * o.y - o.z * o.x)))))

    class Cal(Node):
        def __init__(self):
            super().__init__('calibrate')
            self.pose, self.acc, self.seen = {}, {}, {}     # [cheesecake] per source: (x, y, yaw), summed yaw
            self.scans, self.imu, self.gt_pitch, self.front = [], [], None, None
            self.tf = tf2_ros.Buffer()
            self.tfl = tf2_ros.TransformListener(self.tf, self)
            self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
            self.create_subscription(Odometry, 'odom', lambda m: self.on_pose('odom', m), 50)
            self.create_subscription(Odometry, 'ground_truth/odom', lambda m: self.on_pose('gt', m), 50)
            self.create_subscription(Imu, 'imu/data', self.on_imu, qos_profile_sensor_data)
            self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

        def on_pose(self, key, m):
            p = m.pose.pose
            new = (p.position.x, p.position.y, yaw_of(p.orientation))
            if key in self.pose:
                self.acc[key] += math.remainder(new[2] - self.pose[key][2], math.tau)
            else:
                self.acc[key] = 0.0
            self.pose[key], self.seen[key] = new, time.monotonic()
            if key == 'gt':
                self.gt_pitch = pitch_of(p.orientation)

        def on_imu(self, m):
            g = m.angular_velocity
            self.imu.append((pitch_of(m.orientation), g.x, g.y, g.z,
                             m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, self.gt_pitch))
            self.imu = self.imu[-20000:]
            self.seen['imu'] = time.monotonic()

        def on_scan(self, s):
            self.scans.append(s)
            self.scans = self.scans[-10:]
            front = [r for i, r in enumerate(s.ranges) if s.range_min < r < s.range_max and
                     abs(math.remainder(s.angle_min + i * s.angle_increment + self.laser_yaw, math.tau)) < 0.35]
            self.front = min(front, default=None)

        laser_yaw = 0.0

        def twist(self, v, w):
            m = Twist()
            m.linear.x, m.angular.z = float(v), float(w)
            self.pub.publish(m)

        def spin(self, dt=0.05):
            end = time.monotonic() + dt
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.01)

        def guard(self):
            now = time.monotonic()
            for k in ('odom', 'imu'):
                if now - self.seen.get(k, 0) > 2:
                    sys.exit(f'ABORT: no /{k} data')
            if abs(self.imu[-1][0]) > 40:
                sys.exit('ABORT: robot has fallen')

        def drive(self, v, w, done):
            end = time.monotonic() + 240
            while not done():
                self.guard()
                if v > 0 and self.front is not None and self.front < 0.35:
                    sys.exit(f'ABORT: obstacle {self.front:.2f} m ahead')
                if time.monotonic() > end:
                    sys.exit('ABORT: move timed out (is something else publishing /cmd_vel?)')
                # [cheesecake] w may be a function (heading hold)
                self.twist(v, w() if callable(w) else w)
                self.spin()
            self.settle()

        def settle(self, sim_s=3.0):
            # [cheesecake] zero until stopped, timed by the IMU stamps
            start, end = self.imu[-1][4], time.monotonic() + 60
            while self.imu[-1][4] - start < sim_s and time.monotonic() < end:
                self.guard()
                self.twist(0, 0)
                self.spin()

        def snap(self):
            # [cheesecake] median of 10 standing scans per beam
            self.scans = []
            end = time.monotonic() + 60
            while len(self.scans) < 10:
                if time.monotonic() > end:
                    sys.exit('ABORT: no /scan data')
                self.spin()
            s = self.scans[0]
            n = len(s.ranges)
            r = np.array([x.ranges for x in self.scans if len(x.ranges) == n], float)
            r[~((r > s.range_min) & (r < s.range_max))] = np.nan
            keep = np.isfinite(r).sum(0) > len(r) / 2
            med = np.nanmedian(r[:, keep], axis=0)
            ang = s.angle_min + np.flatnonzero(keep) * s.angle_increment
            return np.column_stack((med * np.cos(ang), med * np.sin(ang))) @ self.mount.T

        def laser_tf(self):
            end = time.monotonic() + 15
            while time.monotonic() < end:
                self.spin()
                if self.scans and self.tf.can_transform('base_link', self.scans[-1].header.frame_id, Time()):
                    t = self.tf.lookup_transform('base_link', self.scans[-1].header.frame_id, Time()).transform
                    q = t.rotation
                    # [cheesecake] 2x2 part of the full rotation, so an upside-down mount mirrors correctly
                    self.mount = np.array([
                        [1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w)],
                        [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z)]])
                    self.laser_yaw = yaw_of(q)
                    return np.array([t.translation.x, t.translation.y])
            sys.exit('ABORT: no /scan or no TF base_link -> laser')

    def ask(prompt, default=None):
        while True:
            try:
                text = input(f'{prompt}' + (f' [Enter = LiDAR says {default:.3f}]' if default is not None else '') + ': ')
            except EOFError:
                sys.exit('ABORT: no /ground_truth/odom and no terminal to ask on')
            if not text.strip() and default is not None:
                return default
            try:
                v = float(text)
                if math.isfinite(v) and v > 0:
                    return v
            except ValueError:
                pass
            print('enter a positive number')

    def measure(node, dist):
        p_tf = node.laser_tf()
        print('waiting for /odom and /imu/data ...', flush=True)
        end = time.monotonic() + 30
        while not ('odom' in node.pose and node.imu):
            if time.monotonic() > end:
                sys.exit('ABORT: no /odom or /imu/data')
            node.spin()
        node.spin(2.0)
        sim = 'gt' in node.pose
        print('truth: /ground_truth/odom' if sim else 'truth: your tape measure (no /ground_truth/odom)')

        print('1/4 IMU: standing 10 s ...', flush=True)
        node.settle()
        node.imu = node.imu[-1:]
        node.settle(10.0)
        imu = np.array([r[:4] for r in node.imu])
        pitch, gyro = imu[:, 0].mean(), imu[:, 1:4].mean(0)
        true_pitch = np.mean([r[5] for r in node.imu if r[5] is not None]) if sim else None

        print(f'2/4 straight {dist} m ...', flush=True)
        a, o0, g0 = node.snap(), node.pose['odom'], node.pose.get('gt')
        head = o0[2]
        node.drive(V, lambda: max(-0.1, min(0.1, 1.5 * math.remainder(head - node.pose['odom'][2], math.tau))),
                   lambda: math.hypot(node.pose['odom'][0] - o0[0], node.pose['odom'][1] - o0[1]) >= dist)
        b, o1, g1 = node.snap(), node.pose['odom'], node.pose.get('gt')
        d_odom, th_odom = relative(o0, o1)
        if sim:
            d, th = relative(g0, g1)
            true_dist = float(np.linalg.norm(d))
        else:
            seen = match(a, b, th_odom, d_odom + (rot(th_odom) - np.eye(2)) @ p_tf)
            true_dist = ask('tape-measured distance driven (m)', float(np.linalg.norm(seen[1])) if seen[2] else None)
            d, th = d_odom * true_dist / np.linalg.norm(d_odom), th_odom
        scale = true_dist / float(np.linalg.norm(d_odom))
        yaw, yaw_ok = lidar_yaw(a, b, d, th, p_tf)

        ratios, xy, xy_ok = [], None, False
        for sign, label in ((1, 'left'), (-1, 'right')):
            print(f'{3 if sign > 0 else 4}/4 turn 360 deg {label} ...', flush=True)
            o_acc, g_acc = node.acc['odom'], node.acc.get('gt')
            start = node.snap()
            if sign > 0:
                # [cheesecake] stop half way for the LiDAR x/y scan
                ob, gb = node.pose['odom'], node.pose.get('gt')
                node.drive(0, W, lambda: node.acc['odom'] - o_acc >= math.pi)
                half = node.snap()
                d_t, th_t = relative(gb, node.pose['gt']) if sim else relative(ob, node.pose['odom'])
                xy, xy_ok = lidar_xy(start, half, d_t, th_t, p_tf, yaw)
            node.drive(0, sign * W, lambda: sign * (node.acc['odom'] - o_acc) >= math.tau)
            turned = sign * (node.acc['odom'] - o_acc)
            if sim:
                true = sign * (node.acc['gt'] - g_acc)
            else:
                th_s, _, ok = match(start, node.snap(), 0.0, (0, 0))
                hint = 360 + math.degrees(sign * th_s) if ok and abs(th_s) < math.radians(60) else None
                true = math.radians(ask(f'angle the robot ACTUALLY turned {label} (deg, ~360)', hint))
            ratios.append((label, true, turned))

        radius = f'wheel radius x {scale:.4f}'
        rows = [('distance factor', scale, 1.0, radius, TOL_DIST)]
        for label, true, turned in ratios:
            f = track_factor(scale, true, turned)
            print(f'turn {label}: odom {math.degrees(turned):.1f} deg, true {math.degrees(true):.1f} deg')
            rows.append((f'track factor {label}', f, 1.0, f'wheel track x {f:.4f}', TOL_TRACK))
        deg = math.degrees(yaw)
        rows += [
            ('LiDAR yaw err (deg)', deg, 0.0, f'add {deg:+.2f} deg to base_laser yaw' + ('' if yaw_ok else ' (scan match poor)'),
             TOL_LYAW, yaw_ok),
            ('LiDAR x (m)', xy[0], p_tf[0], f'set base_laser x = {xy[0]:.3f}' + ('' if xy_ok else ' (scan match poor)'),
             TOL_LXY, xy_ok),
            ('LiDAR y (m)', xy[1], p_tf[1], f'set base_laser y = {xy[1]:.3f}', TOL_LXY, xy_ok),
            ('IMU pitch (deg)', pitch, true_pitch, f'subtract {pitch - true_pitch:+.2f} deg', TOL_PITCH) if sim else
            ('IMU pitch (deg)', pitch, 0.0, 'standing lean; check IMU is level', TOL_LEVEL),
        ]
        rows += [(f'gyro bias {n} (rad/s)', gyro[i], 0.0, f'subtract {gyro[i]:+.4f}', TOL_GYRO) for i, n in enumerate('xyz')]
        return rows

    dist = float(sys.argv[sys.argv.index('--distance') + 1]) if '--distance' in sys.argv else 1.5
    if not 1.0 <= dist <= 2.0:
        sys.exit('--distance must be 1.0 to 2.0 m')
    # [cheesecake] handle signals here so the context survives long enough to send zero
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    def quit_(*_):
        raise KeyboardInterrupt
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, quit_)
    node = Cal()
    try:
        return 1 if judge(measure(node, dist)) else 0
    except KeyboardInterrupt:
        print('\ninterrupted')
        return 130
    finally:
        for _ in range(5):
            node.twist(0, 0)
            time.sleep(0.05)


def selftest():
    rng = np.random.default_rng(1)
    # [cheesecake] the spawn corridor plus a doorway jog, as wall segments
    walls = [(-3.95, -0.92, 1, -0.92), (1, -0.92, 1, -2), (2, -2, 2, -0.92), (2, -0.92, 5.9, -0.92),
             (5.9, -0.92, 5.9, 0.92), (5.9, 0.92, -3.95, 0.92), (-3.95, 0.92, -3.95, -0.92), (3, 0.92, 3, 0.5)]

    def scan(pose, p, yaw):
        o = np.add(pose[:2], rot(pose[2]) @ p)
        ang = np.linspace(-math.pi, math.pi, 500, endpoint=False)
        dirs = np.column_stack((np.cos(ang + pose[2] + yaw), np.sin(ang + pose[2] + yaw)))
        best = np.full(len(ang), np.inf)
        for x0, y0, x1, y1 in walls:
            e, w = np.array([x1 - x0, y1 - y0]), np.array([x0, y0]) - o
            den = dirs[:, 0] * e[1] - dirs[:, 1] * e[0]
            with np.errstate(divide='ignore', invalid='ignore'):
                r = (w[0] * e[1] - w[1] * e[0]) / den
                u = (w[0] * dirs[:, 1] - w[1] * dirs[:, 0]) / den
            best = np.where((r > 0) & (u >= 0) & (u <= 1) & (r < best), r, best)
        best += rng.normal(0, 0.003, len(ang))
        keep = np.isfinite(best)
        return np.column_stack((best * np.cos(ang), best * np.sin(ang)))[keep]

    nominal = np.array([0.045, 0.0])
    # [cheesecake] correct mounting, then injected yaw and offset errors
    for p, yaw in ((nominal, 0.0), (np.array([0.095, 0.04]), math.radians(3))):
        start, end, half = (0, 0, 0), (1.5, 0.02, 0.01), (1.51, 0.03, 0.01 + math.pi + 0.03)
        got_yaw, ok = lidar_yaw(scan(start, p, yaw), scan(end, p, yaw), *relative(start, end), p)
        assert ok and abs(got_yaw - yaw) < math.radians(0.3), math.degrees(got_yaw)
        got_p, ok = lidar_xy(scan(end, p, yaw), scan(half, p, yaw), *relative(end, half), nominal, got_yaw)
        assert ok and np.abs(got_p - p).max() < 0.012, got_p
    # [cheesecake] the yaw estimate must survive a wrong x/y in TF
    got_yaw, ok = lidar_yaw(scan((0, 0, 0), np.array([0.1, 0.04]), 0), scan((1.5, 0, 0), np.array([0.1, 0.04]), 0),
                            np.array([1.5, 0]), 0, nominal)
    assert ok and abs(got_yaw) < math.radians(0.3)
    # [cheesecake] radius 10 % big: true = 1.1 odom in distance and angle, track is fine
    assert abs(track_factor(1.1, 1.1, 1.0) - 1) < 1e-9
    # [cheesecake] track 5 % wider than assumed: robot turns less than odom says
    assert abs(track_factor(1.0, math.tau / 1.05, math.tau) - 1.05) < 1e-9
    assert judge([('good', 1.01, 1.0, '', 0.02)]) == 0
    assert judge([('radius', 1.1, 1.0, '', 0.02), ('nan', math.nan, 0, '', 1), ('poor', 0, 0, '', 1, False)]) == 3
    print('selftest ok (the CHECK lines above are injected errors)')


if __name__ == '__main__':
    selftest() if '--selftest' in sys.argv else sys.exit(run())
