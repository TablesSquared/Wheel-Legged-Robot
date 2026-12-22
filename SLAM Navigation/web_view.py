#!/usr/bin/env python3
# [cheesecake] live web page of the SLAM map, LiDAR scan, robot pose, people/walls and Nav2 path
# [cheesecake] python3 web_view.py --port 8080 --base base_link   (run.sh starts it)
# [cheesecake] python3 web_view.py --selftest                      offline check, no ROS needed
# [cheesecake] read-only: the page only shows data, it cannot move the robot
import json
import math
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

MAX_SCAN_POINTS = 720

PAGE = b"""<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>RIG-BIPED SLAM view</title>
<style>
html,body{margin:0;height:100%;background:#1e1e1e;color:#ddd;font:14px sans-serif;overflow:hidden}
#bar{position:fixed;top:0;left:0;right:0;padding:6px 10px;background:#000a}
canvas{display:block;width:100%;height:100%}
.k{display:inline-block;width:10px;height:10px;margin:0 4px 0 12px}
</style></head><body>
<div id="bar"><b>RIG-BIPED</b> <span id="info">connecting...</span>
<span class="k" style="background:#3c3"></span>scan<span class="k" style="background:#f33"></span>person
<span class="k" style="background:#39f"></span>wall<span class="k" style="background:#fc0"></span>path</div>
<canvas id="c"></canvas>
<script>
const cv=document.getElementById('c'),g=cv.getContext('2d'),info=document.getElementById('info');
let st=null,mapVer=-1,mapImg=null,fails=0;
async function poll(){
  try{
    const r=await fetch('state.json',{cache:'no-store'});st=await r.json();fails=0;
    if(st.map&&st.map.ver!==mapVer){
      const b=new Uint8Array(await (await fetch('map.bin?v='+st.map.ver,{cache:'no-store'})).arrayBuffer());
      const w=st.map.w,h=st.map.h,off=document.createElement('canvas');off.width=w;off.height=h;
      const im=off.getContext('2d').createImageData(w,h);
      for(let y=0;y<h;y++)for(let x=0;x<w;x++){const v=b[(h-1-y)*w+x],i=(y*w+x)*4;im.data[i]=im.data[i+1]=im.data[i+2]=v;im.data[i+3]=255;}
      off.getContext('2d').putImageData(im,0,0);mapImg=off;mapVer=st.map.ver;
    }
    info.textContent='frame '+st.frame+' | people '+st.people.length+' | '+(st.map?'map '+st.map.w+'x'+st.map.h:'no map yet');
  }catch(e){if(++fails>2)info.textContent='lost connection to robot';}
  draw();setTimeout(poll,500);
}
function draw(){
  const W=cv.width=innerWidth,H=cv.height=innerHeight;g.fillStyle='#1e1e1e';g.fillRect(0,0,W,H);
  if(!st)return;
  let x0,y0,x1,y1;
  if(st.map&&mapImg){const m=st.map;x0=m.ox;y0=m.oy;x1=m.ox+m.w*m.res;y1=m.oy+m.h*m.res;}
  else{const c=st.robot||[0,0,0];x0=c[0]-5;x1=c[0]+5;y0=c[1]-5;y1=c[1]+5;}
  const k=Math.min(W/(x1-x0),(H-30)/(y1-y0))*0.95,cx=(x0+x1)/2,cy=(y0+y1)/2;
  const X=x=>W/2+(x-cx)*k,Y=y=>(H+30)/2-(y-cy)*k;
  if(st.map&&mapImg){g.imageSmoothingEnabled=false;g.drawImage(mapImg,X(x0),Y(y1),(x1-x0)*k,(y1-y0)*k);}
  g.fillStyle='#3c3';for(const p of st.scan)g.fillRect(X(p[0])-1,Y(p[1])-1,2,2);
  g.strokeStyle='rgba(60,150,255,.6)';g.lineWidth=1.5;for(const w of st.walls){g.beginPath();g.moveTo(X(w[0]),Y(w[1]));g.lineTo(X(w[2]),Y(w[3]));g.stroke();}
  g.strokeStyle='rgba(255,90,90,.6)';g.lineWidth=1.5;for(const p of st.people){g.beginPath();g.arc(X(p[0]),Y(p[1]),4,0,7);g.stroke();}
  if(st.path.length){g.strokeStyle='#fc0';g.lineWidth=2;g.beginPath();st.path.forEach((p,i)=>i?g.lineTo(X(p[0]),Y(p[1])):g.moveTo(X(p[0]),Y(p[1])));g.stroke();}
  if(st.robot){const [rx,ry,ra]=st.robot,s=Math.max(8,0.25*k);g.fillStyle='#fff';g.beginPath();
    g.moveTo(X(rx)+s*Math.cos(ra),Y(ry)-s*Math.sin(ra));
    g.lineTo(X(rx)+s*0.6*Math.cos(ra+2.5),Y(ry)-s*0.6*Math.sin(ra+2.5));
    g.lineTo(X(rx)+s*0.6*Math.cos(ra-2.5),Y(ry)-s*0.6*Math.sin(ra-2.5));g.fill();}
}
addEventListener('resize',draw);poll();
</script></body></html>"""


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def to_frame(pts, tx, ty, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [[round(tx + c * x - s * y, 3), round(ty + s * x + c * y, 3)] for x, y in pts]


def map_grey(data):
    # [cheesecake] occupancy -1 unknown -> mid grey, 0 free -> white, 100 occupied -> black
    return bytes(128 if v < 0 else 255 - min(v, 100) * 255 // 100 for v in data)


class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.json = b'{}'
        self.map_bin = b''

    def set(self, snapshot, map_bin=None):
        body = json.dumps(snapshot, separators=(',', ':')).encode()
        with self.lock:
            self.json = body
            if map_bin is not None:
                self.map_bin = map_bin

    def get(self):
        with self.lock:
            return self.json, self.map_bin


def make_server(port, state):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            js, mb = state.get()
            path = self.path.split('?')[0]
            body, kind = {'/': (PAGE, 'text/html; charset=utf-8'),
                          '/state.json': (js, 'application/json'),
                          '/map.bin': (mb, 'application/octet-stream')}.get(path, (None, None))
            if body is None:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *a):
            pass

    srv = ThreadingHTTPServer(('0.0.0.0', port), Handler)
    srv.daemon_threads = True
    return srv


def selftest():
    import urllib.request
    assert to_frame([(1, 0)], 1, 2, math.pi / 2) == [[1.0, 3.0]]
    class Q:
        x = y = 0.0
        z, w = math.sin(0.5), math.cos(0.5)
    assert abs(yaw_of(Q) - 1.0) < 1e-9
    assert map_grey([-1, 0, 100, 50]) == bytes([128, 255, 0, 128])
    st = State()
    st.set({'frame': 'map', 'robot': [0, 0, 0], 'scan': [], 'people': [], 'walls': [], 'path': [],
            'map': {'ver': 1, 'w': 2, 'h': 1, 'res': 0.05, 'ox': 0, 'oy': 0}}, b'\x00\xff')
    srv = make_server(0, st)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f'http://127.0.0.1:{srv.server_address[1]}'
    assert b'RIG-BIPED' in urllib.request.urlopen(base + '/').read()
    assert json.loads(urllib.request.urlopen(base + '/state.json').read())['frame'] == 'map'
    assert urllib.request.urlopen(base + '/map.bin?v=1').read() == b'\x00\xff'
    try:
        urllib.request.urlopen(base + '/x')
        raise AssertionError('404 expected')
    except urllib.error.HTTPError as e:
        assert e.code == 404
    srv.shutdown()
    print('selftest ok')


def main():
    port = int(sys.argv[sys.argv.index('--port') + 1]) if '--port' in sys.argv else 8080
    base = sys.argv[sys.argv.index('--base') + 1] if '--base' in sys.argv else 'base_link'
    state = State()
    try:
        srv = make_server(port, state)
    except OSError as e:
        sys.exit(f'ERROR: web view cannot use port {port} ({e.strerror}). Change display.web_port in the config')
    threading.Thread(target=srv.serve_forever, daemon=True).start()

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from nav_msgs.msg import OccupancyGrid, Path
    from sensor_msgs.msg import LaserScan
    from visualization_msgs.msg import MarkerArray
    import tf2_ros

    class WebView(Node):
        def __init__(self):
            super().__init__('web_view')
            self.tf = tf2_ros.Buffer()
            self.tfl = tf2_ros.TransformListener(self.tf, self)
            self.scan, self.people, self.walls, self.path = None, None, None, None
            self.map_meta, self.map_bin, self.map_ver = None, None, 0
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
            self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
            self.create_subscription(MarkerArray, 'scan_objects', self.on_objects, 10)
            self.create_subscription(Path, 'plan', self.on_path, 10)
            self.create_timer(0.5, self.tick)

        def on_map(self, m):
            i = m.info
            self.map_ver += 1
            self.map_meta = {'ver': self.map_ver, 'w': i.width, 'h': i.height, 'res': i.resolution,
                             'ox': i.origin.position.x, 'oy': i.origin.position.y}
            self.map_bin = map_grey(m.data)

        def on_scan(self, s):
            step = max(1, len(s.ranges) // MAX_SCAN_POINTS)
            pts = [(r * math.cos(s.angle_min + i * s.angle_increment), r * math.sin(s.angle_min + i * s.angle_increment))
                   for i, r in enumerate(s.ranges) if i % step == 0 and s.range_min < r < s.range_max]
            self.scan = (s.header.frame_id, pts)

        def on_objects(self, arr):
            people, walls = [], []
            for m in arr.markers:
                if m.ns == 'people':
                    people.append((m.header.frame_id, m.pose.position.x, m.pose.position.y))
                elif m.ns == 'walls' and len(m.points) == 2:
                    walls.append((m.header.frame_id, m.points[0], m.points[1]))
            self.people, self.walls = people, walls

        def on_path(self, p):
            self.path = (p.header.frame_id, [(q.pose.position.x, q.pose.position.y) for q in p.poses])

        def xf(self, fixed, frame):
            try:
                t = self.tf.lookup_transform(fixed, frame, Time()).transform
            except tf2_ros.TransformException:
                return None
            return t.translation.x, t.translation.y, yaw_of(t.rotation)

        def tick(self):
            # [cheesecake] fixed frame: map while SLAM/AMCL runs, else odom, else the robot itself (lidar mode)
            fixed = next((f for f in ('map', 'odom') if self.tf.can_transform(f, base, Time())), base)
            snap = {'frame': fixed, 'robot': None, 'scan': [], 'people': [], 'walls': [], 'path': [], 'map': None}
            r = self.xf(fixed, base)
            if r:
                snap['robot'] = [round(v, 3) for v in r]
            if self.scan and (t := self.xf(fixed, self.scan[0])):
                snap['scan'] = to_frame(self.scan[1], *t)
            for fr, x, y in self.people or []:
                if (t := self.xf(fixed, fr)):
                    snap['people'] += to_frame([(x, y)], *t)
            for fr, a, b in self.walls or []:
                if (t := self.xf(fixed, fr)):
                    (ax, ay), (bx, by) = to_frame([(a.x, a.y), (b.x, b.y)], *t)
                    snap['walls'].append([ax, ay, bx, by])
            if self.path and self.path[1] and (t := self.xf(fixed, self.path[0])):
                snap['path'] = to_frame(self.path[1], *t)
            if fixed == 'map' and self.map_meta:
                snap['map'] = self.map_meta
            state.set(snap, self.map_bin)

    rclpy.init()
    node = WebView()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        srv.shutdown()


if __name__ == '__main__':
    selftest() if '--selftest' in sys.argv else main()
