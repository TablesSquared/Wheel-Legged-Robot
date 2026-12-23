#!/usr/bin/env python3
# [cheesecake] drives a loop through the house, checks and saves the SLAM map.
# [cheesecake] --goals: Nav2 goals on that saved map. Both run by: run_sim.sh test
import math
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan

V, W = 0.25, 0.5  # [cheesecake] m/s, rad/s
# [cheesecake] corridor, SW room, NW room, SE room, NE room, home
ROUTE = [(-1.0, 0), (-1.0, -1.6), (-1.2, -2.4), (-1.0, -1.6), (-1.0, 0), (-2.5, 0), (-2.5, 1.6), (-1.9, 1.9),
         (-2.5, 1.6), (-2.5, 0), (0, -0.25), (3.0, -0.25), (4.1, -0.2), (4.1, -1.5), (4.9, -2.2), (4.1, -1.5),
         (4.1, -0.2), (4.8, 0), (4.8, 1.5), (4.8, 0), (3.0, -0.25), (0, 0)]
# [cheesecake] thresholds, set before the first run
MAX_PITCH = 10.0                    # deg
POS_MEAN, POS_MAX, YAW_MAX = 0.10, 0.25, 5.0  # m, m, deg
NEAR, FAR = 0.10, 0.20              # m from a real surface
MIN_NEAR, MAX_FAR, MIN_SEEN = 95.0, 2.0, 70.0  # %
ARRIVE, CLEAR = 0.30, 0.02          # m: goal error vs truth, gap between robot and anything
# [cheesecake] autonomous goals: NE, NW, SW, SE rooms
GOALS = [(4.8, 1.6), (-2.2, 1.6), (-1.1, -1.8), (4.7, -1.8)]


def footprint():
    # [cheesecake] robot outline points: body+legs 0.43 x 0.362, tyres 0.185 x 0.476
    pts = []
    for hx, hy in ((0.215, 0.181), (0.0925, 0.238)):
        pts += [(x, s * hy) for x in np.arange(-hx, hx + 0.01, 0.02) for s in (-1, 1)]
        pts += [(s * hx, y) for y in np.arange(-hy, hy + 0.01, 0.02) for s in (-1, 1)]
    return np.array(pts)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def load_shapes():
    # [cheesecake] (cx, cy, half x, half y, radius); boxes are axis aligned
    sdf = ET.parse(Path(__file__).parent / "worlds" / "house.sdf")
    out = []
    for c in sdf.find(".//model[@name='house']").iter("collision"):
        x, y, _, roll, pitch, yaw = map(float, c.findtext("pose").split())
        assert roll == pitch == yaw == 0, "rotated shape"
        if (size := c.findtext(".//box/size")):
            sx, sy, _ = map(float, size.split())
            out.append((x, y, sx / 2, sy / 2, None))
        else:
            out.append((x, y, 0, 0, float(c.findtext(".//cylinder/radius"))))
    return out


def surface_dist(p, shapes):
    # [cheesecake] p: Nx2, returns (distance to nearest outline, depth inside any shape)
    best, depth = np.full(len(p), np.inf), np.zeros(len(p))
    for cx, cy, hx, hy, r in shapes:
        if r is None:
            dx, dy = np.abs(p[:, 0] - cx) - hx, np.abs(p[:, 1] - cy) - hy
            sd = np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)) + np.minimum(np.maximum(dx, dy), 0)
        else:
            sd = np.hypot(p[:, 0] - cx, p[:, 1] - cy) - r
        best, depth = np.minimum(best, np.abs(sd)), np.maximum(depth, -sd)
    return best, depth


def visible_points(shapes):
    # [cheesecake] outline points the route should see: inside the house, not the unvisited north-middle room
    pts = []
    for cx, cy, hx, hy, r in shapes:
        if r is None:
            for x in np.arange(-hx, hx, 0.05):
                pts += [(cx + x, cy - hy), (cx + x, cy + hy)]
            for y in np.arange(-hy, hy, 0.05):
                pts += [(cx - hx, cy + y), (cx + hx, cy + y)]
        else:
            pts += [(cx + r * math.cos(a), cy + r * math.sin(a)) for a in np.linspace(0, math.tau, 9)[:-1]]
    p = np.array(pts)
    x, y = p[:, 0], p[:, 1]
    keep = (x > -3.95) & (x < 5.95) & (np.abs(y) < 3.95) & ~((x > -0.75) & (x < 3.15) & (y > 1.1))
    keep &= surface_dist(p, shapes)[1] < 0.02
    return p[keep]


class Test(Node):
    def __init__(self):
        super().__init__("drive_test", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.gt = deque(maxlen=200)
        self.scan = self.odom = self.map = None
        self.pitch = self.max_pitch = 0.0
        self.min_z = math.inf
        self.errs, self.align, self.tries = [], None, 0
        self.shapes, self.foot, self.clear = load_shapes(), footprint(), math.inf
        self.goals = []
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tf, self)
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", lambda m: setattr(self, "map", m), latched)
        self.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "scan", m), qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", lambda m: setattr(self, "odom", m), 10)
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_gt, 10)
        self.create_subscription(Imu, "/imu/data", self.on_imu, qos_profile_sensor_data)

    def on_gt(self, m):
        p = m.pose.pose
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.gt.append((t, p.position.x, p.position.y, yaw_of(p.orientation), m.header.stamp))
        self.min_z = min(self.min_z, p.position.z)
        yaw = self.gt[-1][3]
        c, s = math.cos(yaw), math.sin(yaw)
        pts = self.foot @ np.array([[c, s], [-s, c]]) + (p.position.x, p.position.y)
        dist, depth = surface_dist(pts, self.shapes)
        self.clear = min(self.clear, -depth.max() if depth.max() > 0 else dist.min())

    def on_imu(self, m):
        o = m.orientation
        self.pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (o.w * o.y - o.z * o.x)))))
        self.max_pitch = max(self.max_pitch, abs(self.pitch))

    def sample(self):
        # [cheesecake] SLAM pose vs truth at the same stamp, 0.3 s back so TF has arrived
        now = self.gt[-1][0]
        old = next((g for g in reversed(self.gt) if g[0] <= now - 0.3), None)
        if old is None:
            return
        self.tries += 1
        try:
            tr = self.tf.lookup_transform("map", "base_link", Time.from_msg(old[4])).transform
        except tf2_ros.TransformException:
            return
        s = (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))
        if self.align is None:
            self.align = (s, old[1:4])
        x, y = self.to_world(np.array([s[:2]]))[0]
        dyaw = s[2] + self.align[1][2] - self.align[0][2] - old[3]
        self.errs.append((math.hypot(x - old[1], y - old[2]), abs(math.degrees(math.remainder(dyaw, math.tau)))))

    def to_world(self, p):
        # [cheesecake] map frame aligned to truth at the first sample only
        s, g = self.align
        a = g[2] - s[2]
        rot = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        return (p - s[:2]) @ rot.T + g[:2]

    def spin(self, v=0.0, w=0.0):
        # [cheesecake] v=None: publish nothing, Nav2 is driving
        if v is not None:
            m = Twist()
            m.linear.x, m.angular.z = float(v), float(w)
            self.pub.publish(m)
        end = time.monotonic() + 0.05
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
        if self.gt and self.map and self.gt[-1][0] - getattr(self, "last", 0) >= 0.2:
            self.last = self.gt[-1][0]
            self.sample()
        if abs(self.pitch) > 40 or self.min_z < 0.12:
            raise RuntimeError(f"robot fell (pitch {self.pitch:.1f} deg)")
        if time.monotonic() > self.deadline:
            raise RuntimeError("wall-clock timeout")

    def wait(self, sim_s):
        end = self.gt[-1][0] + sim_s
        while self.gt[-1][0] < end:
            self.spin()

    def ready(self):
        self.deadline = time.monotonic() + 120
        while not (self.gt and self.scan and self.odom and self.map
                   and self.tf.can_transform("map", "base_link", Time())):
            self.spin()
        print("got /scan /odom /map", flush=True)

    def drive(self):
        self.ready()
        self.deadline = time.monotonic() + 1200
        self.wait(3)
        self.t_start = self.gt[-1][0]
        for i, (tx, ty) in enumerate(ROUTE):
            t0 = self.gt[-1][0]
            while True:  # [cheesecake] steers by ground truth; SLAM is only measured
                t, x, y, yaw, _ = self.gt[-1]
                d = math.hypot(tx - x, ty - y)
                if d < 0.12:
                    break
                if t - t0 > 60:
                    raise RuntimeError(f"stuck before waypoint {i} {(tx, ty)} at ({x:.2f}, {y:.2f})")
                e = math.remainder(math.atan2(ty - y, tx - x) - yaw, math.tau)
                self.spin(0.0 if abs(e) > 0.2 else min(V, 0.6 * d + 0.05), max(-W, min(W, 1.5 * e)))
            print(f"waypoint {i + 1}/{len(ROUTE)} ({tx}, {ty}) pose err {self.errs[-1][0]:.3f} m", flush=True)
        self.wait(5)
        print(f"route done in {self.gt[-1][0] - self.t_start:.0f} sim s")

    def until(self, future, sim_s):
        end = self.gt[-1][0] + sim_s
        while not future.done() and self.gt[-1][0] < end:
            self.spin(None)
        return future.result() if future.done() else None

    def navigate(self):
        self.ready()
        for gx, gy in GOALS:
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.pose.position.x, goal.pose.pose.position.y = float(gx), float(gy)
            goal.pose.pose.orientation.w = 1.0
            self.deadline = time.monotonic() + 600
            handle, t0 = None, self.gt[-1][0]
            while not (handle and handle.accepted):  # [cheesecake] Nav2 rejects goals until active
                if self.gt[-1][0] - t0 > 60:
                    raise RuntimeError("Nav2 did not accept a goal in 60 s")
                if self.nav.server_is_ready():
                    handle = self.until(self.nav.send_goal_async(goal), 10)
                for _ in range(20):
                    if not (handle and handle.accepted):
                        self.spin(None)
            t0 = self.gt[-1][0]
            res = self.until(handle.get_result_async(), 240)
            if res is None:
                self.until(handle.cancel_goal_async(), 10)
            ok = res is not None and res.status == GoalStatus.STATUS_SUCCEEDED
            _, x, y, _, _ = self.gt[-1]
            self.goals.append((gx, gy, ok, math.hypot(gx - x, gy - y)))
            print(f"goal ({gx}, {gy}): {'succeeded' if ok else 'FAILED'}, {self.goals[-1][3]:.3f} m off, "
                  f"{self.gt[-1][0] - t0:.0f} sim s, min clearance {self.clear:.3f} m", flush=True)

    def check(self):
        info = self.map.info
        grid = np.array(self.map.data).reshape(info.height, info.width)
        rows, cols = np.nonzero(grid >= 65)
        cells = np.column_stack((cols, rows)) * info.resolution + info.resolution / 2
        cells = self.to_world(cells + (info.origin.position.x, info.origin.position.y))
        shapes = self.shapes
        dist = surface_dist(cells, shapes)[0]
        pts = visible_points(shapes)
        seen = 100 * np.mean([np.min(np.hypot(*(cells - p).T)) <= NEAR for p in pts])
        pos, ang = np.array(self.errs).T
        near, far = 100 * np.mean(dist <= NEAR), 100 * np.mean(dist > FAR)
        results = [
            ("max pitch (deg)", self.max_pitch, "<=", MAX_PITCH),
            ("pose samples with TF (%)", 100 * len(pos) / self.tries, ">=", 80.0),
            ("pose error mean (m)", pos.mean(), "<=", POS_MEAN),
            ("pose error max (m)", pos.max(), "<=", POS_MAX),
            ("yaw error max (deg)", ang.max(), "<=", YAW_MAX),
            (f"occupied cells within {NEAR} m of a surface (%)", near, ">=", MIN_NEAR),
            (f"occupied cells over {FAR} m from any surface (%)", far, "<=", MAX_FAR),
            (f"real surfaces seen within {NEAR} m (%)", seen, ">=", MIN_SEEN),
            ("min clearance to walls/furniture (m)", self.clear, ">=", CLEAR),
        ]
        print(f"map {info.width}x{info.height} @ {info.resolution:.3f} m, {len(cells)} occupied cells, "
              f"{int((dist > FAR).sum())} far")
        for c, d in list(zip(cells[dist > FAR], dist[dist > FAR]))[:10]:
            print(f"  far cell at ({c[0]:.2f}, {c[1]:.2f}), {d:.2f} m off")
        return report(results)

    def check_goals(self):
        return report([
            ("max pitch (deg)", self.max_pitch, "<=", MAX_PITCH),
            ("nav goals succeeded", sum(g[2] for g in self.goals), ">=", len(GOALS)),
            ("nav arrival error max (m)", max(g[3] for g in self.goals), "<=", ARRIVE),
            ("min clearance to walls/furniture (m)", self.clear, ">=", CLEAR),
        ])


def report(results):
    ok = True
    for name, val, op, lim in results:
        good = val <= lim if op == "<=" else val >= lim
        ok &= bool(good)
        print(f"{'PASS' if good else 'FAIL'}  {name}: {val:.3f} (need {op} {lim})")
    return ok


def main():
    rclpy.init()
    node = Test()
    try:
        if "--goals" in sys.argv:
            node.navigate()
            ok = node.check_goals()
        else:
            node.drive()
            ok = node.check()
            subprocess.run(["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", "/tmp/testmap",
                            "--ros-args", "-p", "use_sim_time:=true"], check=True, timeout=60)
    except RuntimeError as e:
        print(f"FAIL  {e}; max pitch {node.max_pitch:.1f} deg")
        ok = False
    node.pub.publish(Twist())
    print("TEST PASSED" if ok else "TEST FAILED", flush=True)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
