#!/usr/bin/env python3
# [cheesecake] sim stand-in for ESP32 balancer + vendor wl_base_node (/cmd_vel in, /odom + TF out)
import functools
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.linalg import solve_continuous_are

# [cheesecake] robot: five-bar legs, numbers from model/legs.json (bake_meshes.py)
_DIR = Path(__file__).parent / "model"
RADIUS = R = 0.0925              # [cheesecake] wheel radius
TRACK = 0.4118                   # [cheesecake] vendor WheelTrack, LeggedRobot.ino:362
MW = 2 * 0.842                   # [cheesecake] both wheels
JW = 2 * 0.004744
G = 9.81
HIP_X, THIGH, SHANK = 0.0425, 0.15, 0.24  # [cheesecake] LeggedRobot.ino:363-365
H_MIN, H_MAX, H_DEF = 0.13, 0.37, 0.25   # [cheesecake] hip axis to wheel axle, LeggedRobot.ino:353-356
H_RATE, H_ACC = 0.05, 0.1        # [cheesecake] height ramp m/s, m/s2
LEG_HZ, LEG_KP = 100, 10.0       # [cheesecake] leg velocity command rate, position correction 1/s
ROLL_MAX, ROLL_M_PER_DEG = 15.0, 0.0034   # [cheesecake] LeggedRobot.ino:352, inverse_kinematics_task
JOINTS = [f"{s}_{j}" for s in ("left", "right") for j in ("back_hip", "back_knee", "front_hip", "front_knee")]


def ik(h, sx):
    # [cheesecake] thigh, shank angle in x-z (CCW from +x); sx +1 front, -1 back; knee outward
    d = math.hypot(HIP_X, h)
    a_t = math.atan2(-h, -sx * HIP_X) + sx * math.acos((THIGH**2 + d**2 - SHANK**2) / (2 * THIGH * d))
    a_s = math.atan2(-h - THIGH * math.sin(a_t), -sx * HIP_X - THIGH * math.cos(a_t))
    return a_t, a_s


ZERO = {"front": ik(H_DEF, 1), "back": ik(H_DEF, -1)}


def joint_targets(h):
    # [cheesecake] one side: back hip, back knee, front hip, front knee (rad, +y)
    out = []
    for chain, sx in (("back", -1), ("front", 1)):
        a_t, a_s = ik(h, sx)
        q_hip = math.remainder(ZERO[chain][0] - a_t, math.tau)
        out += [q_hip, math.remainder(ZERO[chain][1] - a_s, math.tau) - q_hip]
    return out


def height(q_hip, q_knee):
    # [cheesecake] measured from the load-bearing back chain
    a_t, a_s = ZERO["back"][0] - q_hip, ZERO["back"][1] - q_hip - q_knee
    return -(THIGH * math.sin(a_t) + SHANK * math.sin(a_s))


def plant(h):
    # [cheesecake] everything but the wheels as one pendulum: mass, axle-com length, angle, Iyy
    d = json.loads((_DIR / "legs.json").read_text())
    b = d["base"]
    parts = [(b["m"], b["x"], b["z"], b["iyy"])]
    for chain, sx in (("back", -1), ("front", 1)):
        a_t, a_s = ik(h, sx)
        for name, a, x0, z0 in (("thigh", a_t, sx * HIP_X, 0.0),
                                ("shank", a_s, sx * HIP_X + THIGH * math.cos(a_t), THIGH * math.sin(a_t))):
            k = d["links"][f"{chain}_{name}"]
            parts.append((2 * k["m"], x0 + k["u"] * math.cos(a) - k["w"] * math.sin(a),
                          z0 + k["u"] * math.sin(a) + k["w"] * math.cos(a), 2 * k["iyy"]))
    m = sum(p[0] for p in parts)
    cx, cz = sum(p[0] * p[1] for p in parts) / m, sum(p[0] * p[2] for p in parts) / m
    iyy = sum(p[3] + p[0] * ((p[1] - cx)**2 + (p[2] - cz)**2) for p in parts)
    return m, math.hypot(cx, cz + h), math.atan2(cx, cz + h), iyy


# [cheesecake] limits
TAU_MAX = 11.0                   # [cheesecake] N m per wheel, LeggedRobot.ino:222
V_MAX, W_MAX = 2.0, 5.0          # [cheesecake] LeggedRobot.ino:349-350
AW_MAX = 2.0                     # [cheesecake] yaw ramp rad/s2
A_H, A_V = (H_MIN, H_DEF), (0.085, 0.15)  # [cheesecake] accel m/s2 by height: keeps |pitch| under 3 deg
CMD_TIMEOUT = 0.5
FALL = math.radians(40)
X_ERR_MAX = 0.3                  # [cheesecake] anti-windup if wheels blocked
KP_YAW, KI_YAW, TAU_YAW_MAX = 0.5, 1.5, 3.0  # [cheesecake] tuned for sim


def lqr_gain(M, L, IYY):
    # [cheesecake] state [pitch, pitch rate, x err, v err], input total wheel torque
    a11, a12, a22 = M + MW + JW / R**2, M * L, IYY + M * L**2
    Mi = np.linalg.inv([[a11, a12], [a12, a22]])
    dth = Mi @ [0.0, M * G * L]  # [cheesecake] [xdd, thdd] per rad
    du = Mi @ [1 / R, -1.0]      # [cheesecake] per N m
    A = np.array([[0, 1, 0, 0], [dth[1], 0, 0, 0], [0, 0, 0, 1], [dth[0], 0, 0, 0]])
    B = np.array([[0], [du[1]], [0], [du[0]]])
    Q, Rw = np.diag([10.0, 1.0, 20.0, 10.0]), np.array([[1.0]])
    P = solve_continuous_are(A, B, Q, Rw)
    return (B.T @ P / Rw[0, 0])[0]


@functools.lru_cache(maxsize=None)
def schedule():
    # [cheesecake] heights, plant rows, gain rows
    hs = np.linspace(H_MIN, H_MAX, 25)
    pl = np.array([plant(h) for h in hs])
    return hs, pl, np.array([lqr_gain(p[0], p[1], p[3]) for p in pl])


def at(h, table):
    return [float(np.interp(h, schedule()[0], col)) for col in table.T]


def clamp(v, lim):
    return max(-lim, min(lim, v))


class Controller:
    def __init__(self):
        self.t = None
        self.v = self.w = self.x_err = self.yaw_i = 0.0
        self.fallen = False
        self.h, self.hd, self.roll = H_DEF, 0.0, 0.0
        schedule()

    def posture(self, dt, h_cmd, roll_cmd):
        # [cheesecake] returns (left, right) leg height targets
        e = max(H_MIN, min(H_MAX, h_cmd)) - self.h
        want = math.copysign(min(H_RATE, math.sqrt(2 * H_ACC * abs(e))), e)
        self.hd += clamp(want - self.hd, H_ACC * dt)
        step = self.hd * dt
        if abs(e) < 2e-4 or (step * e > 0 and abs(step) > abs(e)):
            step, self.hd = e, 0.0
        self.h += step
        self.roll += clamp(clamp(roll_cmd, ROLL_MAX) - self.roll, H_RATE / ROLL_M_PER_DEG * dt)
        d = self.roll * ROLL_M_PER_DEG  # [cheesecake] +roll = left leg longer
        return (max(H_MIN, min(H_MAX, self.h + d)), max(H_MIN, min(H_MAX, self.h - d)))

    def step(self, t, pitch, q_rate, yaw_rate, wheel_rate, v_cmd, w_cmd, h=H_DEF):
        # [cheesecake] wheel_rate = mean joint velocity; returns (left, right) N m
        dt = 0.0 if self.t is None else min(t - self.t, 0.05)
        self.t = t
        if abs(pitch) > FALL:
            self.v = self.w = self.x_err = self.yaw_i = 0.0
            self.fallen = True
            return 0.0, 0.0
        self.fallen = False
        self.v += clamp(clamp(v_cmd, V_MAX) - self.v, float(np.interp(h, A_H, A_V)) * dt)
        self.w += clamp(clamp(w_cmd, W_MAX) - self.w, AW_MAX * dt)
        v_err = R * (wheel_rate + q_rate) - self.v
        self.x_err = clamp(self.x_err + v_err * dt, X_ERR_MAX)
        _, pl, ks = schedule()
        phi = at(h, pl)[2]  # [cheesecake] equilibrium pitch = -phi
        u = -float(np.dot(at(h, ks), [pitch + phi, q_rate, self.x_err, v_err]))
        e = self.w - yaw_rate
        self.yaw_i = clamp(self.yaw_i + KI_YAW * e * dt, TAU_YAW_MAX)
        d = clamp(KP_YAW * e + self.yaw_i, TAU_YAW_MAX)
        return clamp(u / 2 - d, TAU_MAX), clamp(u / 2 + d, TAU_MAX)


class Odometry:
    # [cheesecake] wheel odometry, yaw from wheel difference like vendor
    def __init__(self):
        self.x = self.y = self.yaw = 0.0
        self.prev = None

    def update(self, ql, qr, pitch):
        # [cheesecake] joint angles are body-relative, add pitch for ground roll
        now = (R * (ql + pitch), R * (qr + pitch))
        if self.prev:
            dl, dr = now[0] - self.prev[0], now[1] - self.prev[1]
            ds, dyaw = (dl + dr) / 2, (dr - dl) / TRACK
            self.x += ds * math.cos(self.yaw + dyaw / 2)
            self.y += ds * math.sin(self.yaw + dyaw / 2)
            self.yaw = math.remainder(self.yaw + dyaw, math.tau)
        self.prev = now


def run_node():
    import rclpy
    from geometry_msgs.msg import TransformStamped, Twist
    from nav_msgs.msg import Odometry as OdomMsg
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu, JointState
    from std_msgs.msg import Float64
    from tf2_ros import TransformBroadcaster

    class Balance(Node):
        def __init__(self):
            super().__init__("balance")
            latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.left = self.create_publisher(Float64, "/left_wheel_effort", 10)
            self.right = self.create_publisher(Float64, "/right_wheel_effort", 10)
            self.odom_pub = self.create_publisher(OdomMsg, "/odom", 10)
            self.tf = TransformBroadcaster(self)
            self.create_subscription(Imu, "/imu/data", self.on_imu, latest)
            self.create_subscription(JointState, "/joint_states", self.on_joints, latest)
            self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
            self.create_subscription(JointState, "/cmd_posture", self.on_posture, 10)
            self.legs = [self.create_publisher(Float64, f"/leg/{n}", 10) for n in JOINTS]
            self.height_pub = self.create_publisher(Float64, "/leg_height", 10)
            self.posture = (H_DEF, 0.0)  # [cheesecake] survives a sim reset
            self.reset()

        def reset(self):
            self.ctl, self.odom = Controller(), Odometry()
            self.joints = self.leg_ref = None
            self.cmd = (0.0, 0.0)
            self.cmd_t = self.pub_t = self.t = self.leg_t = self.h_t = None
            self.was_fallen = False

        def on_cmd(self, m):
            v, w = m.linear.x, m.angular.z
            if math.isfinite(v) and math.isfinite(w):
                self.cmd, self.cmd_t = (v, w), self.t

        def on_posture(self, m):
            try:
                h, roll, _ = (m.position[m.name.index(n)] for n in ("joint_height", "joint_roll", "joint_pitching"))
            except (ValueError, IndexError):
                self.get_logger().warn("/cmd_posture needs joint_height, joint_roll, joint_pitching")
                return
            if math.isfinite(h) and math.isfinite(roll):
                self.posture = (h, roll)  # [cheesecake] pitch ignored

        def on_joints(self, m):
            try:
                p, v = dict(zip(m.name, m.position)), dict(zip(m.name, m.velocity))
                wheel, rate, h = [], [], []
                for s in ("left", "right"):
                    chain = [f"{s}_{j}_joint" for j in ("wheel", "back_hip", "back_knee")]
                    # [cheesecake] wheel angle in the body = wheel + shank (hip + knee)
                    wheel.append(sum(p[n] for n in chain))
                    rate.append(sum(v[n] for n in chain))
                    h.append(height(p[chain[1]], p[chain[2]]))
                self.joints = (*wheel, *rate, (h[0] + h[1]) / 2)
                self.leg_q = [p[f"{n}_joint"] for n in JOINTS]
            except KeyError:
                self.get_logger().warn("bad /joint_states", once=True)

        def on_imu(self, m):
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if self.t is not None and t < self.t - 0.1:
                self.get_logger().info("time went backwards, reset")
                self.reset()
                return
            self.t = t
            if self.joints is None:
                return
            ql, qr, wl, wr, h = self.joints
            o = m.orientation
            pitch = math.asin(clamp(2 * (o.w * o.y - o.z * o.x), 1.0))
            roll = math.atan2(2 * (o.w * o.x + o.y * o.z), 1 - 2 * (o.x**2 + o.y**2))
            g = m.angular_velocity  # [cheesecake] body rates -> euler rates, matters when rolled
            q_rate = g.y * math.cos(roll) - g.z * math.sin(roll)
            yaw_rate = (g.y * math.sin(roll) + g.z * math.cos(roll)) / max(math.cos(pitch), 0.5)
            dt = 0.0 if self.ctl.t is None else min(t - self.ctl.t, 0.05)
            targets = self.ctl.posture(dt, *self.posture)
            if self.leg_t is None or t - self.leg_t >= 1 / LEG_HZ - 1e-6:
                # [cheesecake] velocity = ramp feedforward + correction; smooth, so wheels keep grip
                q_ref = joint_targets(targets[0]) + joint_targets(targets[1])
                step = 0.0 if self.leg_t is None else t - self.leg_t
                prev = self.leg_ref or q_ref
                for pub, q, q0, now in zip(self.legs, q_ref, prev, self.leg_q):
                    ff = (q - q0) / step if step else 0.0
                    pub.publish(Float64(data=clamp(ff + LEG_KP * (q0 - now), 2.0)))
                self.leg_t, self.leg_ref = t, q_ref
            if self.h_t is None or t - self.h_t >= 0.1 - 1e-6:
                self.h_t = t
                self.height_pub.publish(Float64(data=h))
            stale = self.cmd_t is None or t - self.cmd_t > CMD_TIMEOUT
            v, w = (0.0, 0.0) if stale else self.cmd
            tl, tr = self.ctl.step(t, pitch, q_rate, yaw_rate, (wl + wr) / 2, v, w, h)
            self.left.publish(Float64(data=tl))
            self.right.publish(Float64(data=tr))
            if self.ctl.fallen and not self.was_fallen:
                self.get_logger().error("fallen (|pitch| > 40 deg), effort off")
            self.was_fallen = self.ctl.fallen
            self.odom.update(ql, qr, pitch)
            if self.pub_t is None or t - self.pub_t >= 0.02 - 1e-6:
                # [cheesecake] fixed 50 Hz grid, no drift
                self.pub_t = t if self.pub_t is None or t - self.pub_t > 0.04 else self.pub_t + 0.02
                vx = R * ((wl + wr) / 2 + q_rate)
                self.publish_odom(m.header.stamp, vx, R * (wr - wl) / TRACK)

        def publish_odom(self, stamp, vx, wz):
            msg = OdomMsg()
            msg.header.stamp = stamp
            msg.header.frame_id, msg.child_frame_id = "odom", "base_link"
            p = msg.pose.pose
            p.position.x, p.position.y = self.odom.x, self.odom.y
            p.orientation.z = math.sin(self.odom.yaw / 2)
            p.orientation.w = math.cos(self.odom.yaw / 2)
            msg.twist.twist.linear.x, msg.twist.twist.angular.z = vx, wz
            # [cheesecake] vendor covariances
            for i, (pc, tc) in enumerate(zip((0.05, 0.05, 0.1, 0.1, 0.1, 0.03),
                                             (0.1, 0.1, 0.1, 0.1, 0.1, 0.05))):
                msg.pose.covariance[i * 7], msg.twist.covariance[i * 7] = pc, tc
            self.odom_pub.publish(msg)
            tf = TransformStamped()
            tf.header, tf.child_frame_id = msg.header, "base_link"
            tf.transform.translation.x, tf.transform.translation.y = self.odom.x, self.odom.y
            tf.transform.rotation = p.orientation
            self.tf.sendTransform(tf)

    rclpy.init(args=sys.argv)
    node = Balance()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


def simulate(delay_ms, seconds, cmd, posture=lambda t: H_DEF, h0=H_DEF):
    # [cheesecake] nonlinear planar pendulum + simple yaw, 1 ms steps, delayed torque, moving height
    dt = 0.001
    x = v = w = wz = 0.0
    th, thd = math.radians(5), 0.0
    ctl, odo = Controller(), Odometry()
    ctl.h = h0
    _, pl, _ = schedule()
    queue = [(0.0, 0.0)] * delay_ms
    out, log = (0.0, 0.0), []
    for n in range(int(seconds / dt)):
        t = n * dt
        M, L, phi, IYY = at(ctl.h, pl)
        iz = 0.11 + MW * (TRACK / 2)**2 + JW * (TRACK / 2 / R)**2
        if n % 2 == 0:
            ctl.posture(0.002, posture(t), 0.0)
            out = ctl.step(t, th, thd, wz, v / R - thd, *cmd(t), h=ctl.h)
            odo.update(x / R - th - TRACK / 2 * w / R, x / R - th + TRACK / 2 * w / R, th)
        queue.append(out)
        tl, tr = queue.pop(0)
        u = tl + tr
        c, s = math.cos(th + phi), math.sin(th + phi)
        a = np.array([[M + MW + JW / R**2, M * L * c], [M * L * c, IYY + M * L**2]])
        b = np.array([u / R + M * L * s * thd**2, M * G * L * s - u])
        xdd, thdd = np.linalg.solve(a, b)
        v += xdd * dt
        x += v * dt
        thd += thdd * dt
        th += thd * dt
        wz += (tr - tl) / 2 * TRACK / R / iz * dt
        w += wz * dt
        log.append((t, th, v, wz, x, th + phi, odo.x, max(abs(tl), abs(tr))))
    return np.array(log).T


def selftest():
    for h in np.linspace(H_MIN, H_MAX, 25):
        q = joint_targets(h)
        assert abs(height(q[0], q[1]) - h) < 1e-9, "ik"
        for sx in (1, -1):
            assert sx * math.cos(ik(h, sx)[0]) > 0, "knee must point outward"
    hs, pl, ks = schedule()
    for i in (0, 12, 24):
        print(f"h {hs[i]:.2f}: mass {pl[i][0]:.3f} axle-com {pl[i][1]:.4f} eq pitch {math.degrees(-pl[i][2]):.3f} deg "
              f"K {np.round(ks[i], 2)}")
    drive = lambda t: (0.15 if 5 < t < 20 else 0.0, 0.0)
    for h in (H_MIN, H_DEF, H_MAX):
        for delay in (2, 10, 20):
            t, th, v, wz, x, err, ox, tau = simulate(delay, 25, drive, lambda t: h, h)
            cruise = (t > 9) & (t < 20)
            print(f"h {h} delay {delay} ms: start/stop |pitch| {math.degrees(abs(th[t > 4]).max()):.2f} deg, "
                  f"v err {abs(v[cruise] - 0.15).max():.4f}")
            assert abs(th).max() < math.radians(15) and abs(v[-1]) < 0.01, "no recovery"
            assert abs(th[t > 4]).max() < math.radians(3.1), "scan pitch"
            assert abs(v[cruise] - 0.15).max() < 0.015, "tracking"
            assert abs(ox[-1] - x[-1]) < 0.002, "odom"
    ramp = lambda t: H_MIN if 3 < t < 10 else H_MAX if 10 < t < 17 else H_DEF
    for cmd in (lambda t: (0.0, 0.0), drive):
        t, th, v, wz, x, err, ox, tau = simulate(10, 25, cmd, ramp)
        print(f"height ramp: max pitch from equilibrium {math.degrees(abs(err[t > 3]).max()):.2f} deg")
        assert abs(err[t > 3]).max() < math.radians(3) and abs(ox[-1] - x[-1]) < 0.002
    t, th, v, wz, *_ = simulate(10, 10, lambda t: (0.0, 0.5))
    assert abs(wz[t > 4] - 0.5).max() < 0.02, "yaw"
    t, th, v, *_ = simulate(10, 36, lambda t: (9.0 if 3 < t < 18 else 0.0, 0.0))
    assert abs(th).max() < FALL and 1.8 < v.max() < 2.3 and abs(v[-1]) < 0.05, "max speed"
    c = Controller()
    for _ in range(10000):
        left, right = c.posture(0.002, 9.0, 99.0)
    assert c.h == H_MAX and left == H_MAX and abs(right - (H_MAX - ROLL_MAX * ROLL_M_PER_DEG)) < 1e-9
    # [cheesecake] odometry geometry: full turn in place, then 1 m straight
    o = Odometry()
    turn = math.pi * TRACK / R
    for i in range(101):
        o.update(-turn * i / 100, turn * i / 100, 0.0)
    assert abs(o.yaw) < 1e-6 and math.hypot(o.x, o.y) < 1e-6
    o.update(-turn + 1 / R, turn + 1 / R, 0.0)
    assert abs(o.x - 1) < 1e-6 and abs(o.y) < 1e-6
    print("selftest OK")


if __name__ == "__main__":
    selftest() if "--selftest" in sys.argv else run_node()
