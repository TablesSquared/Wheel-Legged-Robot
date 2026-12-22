#!/usr/bin/env python3
# [cheesecake] labels people (leg-sized clusters) and walls (long straight clusters) in /scan.
# [cheesecake] publishes /scan_objects (visualization_msgs/MarkerArray) and /people_count (std_msgs/Int32).
# [cheesecake] obstacle avoidance does NOT depend on this node; Nav2 costmaps already avoid anything in /scan.
# [cheesecake] python3 scan_objects.py --config <file>   thresholds from the json's "detector" section
# [cheesecake] python3 scan_objects.py --selftest        runs the offline check, no ROS needed
import math
import sys

# [cheesecake] defaults (metres); --config replaces them with the json's "detector" section
GAP = 0.10               # range jump that starts a new cluster
LEG_MIN, LEG_MAX = 0.05, 0.25
PAIR_MAX = 0.50          # two legs closer than this = one person
WALL_MIN = 0.60
WALL_MAX_BEND = 0.05     # max point distance from the end-to-end line


def clusters(points, wrap=False):
    out, cur = [], []
    for p in points:
        if cur and math.dist(cur[-1], p) > GAP:
            out.append(cur)
            cur = []
        cur.append(p)
    if cur:
        out.append(cur)
    # [cheesecake] full 360 scan: an object across the start/end seam is one cluster
    if wrap and len(out) > 1 and math.dist(out[-1][-1], out[0][0]) <= GAP:
        out[0] = out.pop() + out[0]
    return out


def bend(c):
    (x1, y1), (x2, y2) = c[0], c[-1]
    length = math.dist(c[0], c[-1]) or 1e-9
    return max(abs((x2 - x1) * (y1 - y) - (x1 - x) * (y2 - y1)) / length for x, y in c)


def classify(points, wrap=False):
    """Return (people centres, wall segments) from (x, y) points in scan order."""
    legs, walls = [], []
    for c in clusters(points, wrap):
        width = math.dist(c[0], c[-1])
        if len(c) >= 3 and LEG_MIN <= width <= LEG_MAX:
            legs.append((sum(p[0] for p in c) / len(c), sum(p[1] for p in c) / len(c)))
        elif width >= WALL_MIN and bend(c) <= WALL_MAX_BEND:
            walls.append((c[0], c[-1]))
    # shortcut: greedy leg pairing, single legs count as a person; use a tracker if counts flicker
    people, used = [], set()
    for i, a in enumerate(legs):
        if i in used:
            continue
        j = next((j for j in range(i + 1, len(legs)) if j not in used and math.dist(a, legs[j]) < PAIR_MAX), None)
        if j is None:
            people.append(a)
        else:
            used.add(j)
            people.append(((a[0] + legs[j][0]) / 2, (a[1] + legs[j][1]) / 2))
    return people, walls


def selftest():
    wall = [(2.0, y / 20) for y in range(-20, 21)]                      # 2 m straight wall
    leg1 = [(1.0 + 0.04 * math.cos(t / 3), 0.5 + 0.04 * math.sin(t / 3)) for t in range(-4, 5)]
    leg2 = [(1.0 + 0.04 * math.cos(t / 3), 0.8 + 0.04 * math.sin(t / 3)) for t in range(-4, 5)]
    people, walls = classify(leg1 + leg2 + wall)
    assert len(people) == 1 and abs(people[0][1] - 0.65) < 0.05, people
    assert len(walls) == 1, walls
    # [cheesecake] wall straddling the scan seam: one wall with wrap, two halves without
    upper = [(2.0, y / 20) for y in range(0, 21)]
    lower = [(2.0, y / 20) for y in range(-20, 0)]
    seam = upper + leg1 + lower
    assert len(classify(seam, wrap=True)[1]) == 1
    assert len(classify(seam, wrap=False)[1]) == 2
    print("selftest ok")


def apply_config(path):
    global GAP, LEG_MIN, LEG_MAX, PAIR_MAX, WALL_MIN, WALL_MAX_BEND
    from config import load
    d = load(path)['detector']
    GAP, LEG_MIN, LEG_MAX = d['gap'], d['leg_min'], d['leg_max']
    PAIR_MAX, WALL_MIN, WALL_MAX_BEND = d['pair_max'], d['wall_min'], d['wall_max_bend']


def main():
    if '--config' in sys.argv:
        apply_config(sys.argv[sys.argv.index('--config') + 1])
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Int32
    from visualization_msgs.msg import Marker, MarkerArray
    from geometry_msgs.msg import Point

    class ScanObjects(Node):
        def __init__(self):
            super().__init__('scan_objects')
            self.markers = self.create_publisher(MarkerArray, 'scan_objects', 10)
            self.count = self.create_publisher(Int32, 'people_count', 10)
            self.create_subscription(LaserScan, 'scan', self.on_scan, 10)

        def on_scan(self, s):
            pts = [(r * math.cos(s.angle_min + i * s.angle_increment), r * math.sin(s.angle_min + i * s.angle_increment))
                   for i, r in enumerate(s.ranges) if s.range_min < r < s.range_max]
            full_turn = (s.angle_max - s.angle_min + s.angle_increment) >= 2 * math.pi - 0.01
            people, walls = classify(pts, wrap=full_turn)
            arr = MarkerArray()
            # [cheesecake] DELETEALL is safe: this node is the only publisher on /scan_objects
            clear = Marker(action=Marker.DELETEALL)
            clear.header = s.header
            arr.markers.append(clear)
            for i, (x, y) in enumerate(people):
                m = Marker(type=Marker.CYLINDER, id=i, ns='people')
                m.header = s.header
                m.pose.position.x, m.pose.position.y, m.pose.orientation.w = x, y, 1.0
                # [cheesecake] small flat disc so it marks a person without hiding the map
                m.scale.x = m.scale.y = 0.15
                m.scale.z = 0.02
                m.color.r, m.color.a = 1.0, 0.4
                arr.markers.append(m)
            for i, (a, b) in enumerate(walls):
                m = Marker(type=Marker.LINE_LIST, id=i, ns='walls')
                m.header = s.header
                m.pose.orientation.w = 1.0
                m.points = [Point(x=a[0], y=a[1]), Point(x=b[0], y=b[1])]
                m.scale.x = 0.02
                m.color.b, m.color.a = 1.0, 0.5
                arr.markers.append(m)
            self.markers.publish(arr)
            self.count.publish(Int32(data=len(people)))

    rclpy.init()
    rclpy.spin(ScanObjects())


if __name__ == '__main__':
    selftest() if '--selftest' in sys.argv else main()
