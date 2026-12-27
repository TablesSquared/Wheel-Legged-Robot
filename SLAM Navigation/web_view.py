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
:root{--bg:#16181d;--panel:#1f2229;--line:#2e333d;--fg:#e4e6eb;--muted:#8b919c;--accent:#4fb3bf;--ease:.15s ease}
html,body{margin:0;height:100%;background:var(--bg);color:var(--fg);font:14px system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;overflow:hidden}
#bar{position:fixed;top:0;left:0;right:0;display:flex;flex-wrap:wrap;align-items:center;gap:4px;padding:8px 12px;background:#1f2229e6;backdrop-filter:blur(4px);border-bottom:1px solid var(--line);color:var(--muted);z-index:1}
#bar>b{color:var(--fg);letter-spacing:.08em;margin-right:8px}
#bar button{background:#2a2e37;color:var(--fg);border:1px solid var(--line);border-radius:6px;padding:4px 12px;margin-right:2px;cursor:pointer;font:inherit;transition:background var(--ease),border-color var(--ease),color var(--ease)}
#bar button:hover{background:#333844}
#bar button.on{background:var(--accent);color:var(--bg);border-color:var(--accent)}
#bar button:focus-visible{outline:2px solid var(--accent);outline-offset:2px}
#info{margin:0 8px;color:var(--fg);font-variant-numeric:tabular-nums}
canvas{display:block;width:100%;height:100%;touch-action:none}
.k{display:inline-block;width:10px;height:10px;border-radius:50%;margin:0 4px 0 12px}
#hint{position:fixed;bottom:8px;left:12px;color:var(--muted);font-size:12px}
@media(prefers-reduced-motion:reduce){*{transition:none!important}}
</style></head><body>
<div id="bar"><b>RIG-BIPED</b>
<button data-v="2d">2D map</button><button data-v="blocks">Blocks</button><button data-v="cloud">Cloud</button>
<span id="info">connecting...</span>
<span class="k" style="background:#0ff"></span>LiDAR<span class="k" style="background:#3c3"></span>scan<span class="k" style="background:#f33"></span>person
<span class="k" style="background:#39f"></span>wall<span class="k" style="background:#fc0"></span>path</div>
<canvas id="c"></canvas><div id="hint"></div>
<script>
const cv=document.getElementById('c'),g=cv.getContext('2d'),info=document.getElementById('info'),hint=document.getElementById('hint');
let st=null,mapVer=-1,mapImg=null,fails=0,occ=[],blocks=[],blockSet=new Set(),floor=[],view='2d';
const BS=0.05,BH=0.5,FT=0.25;  // block size m, visual block height m (2D LiDAR has no height), floor tile m
const cam={yaw:-0.6,pitch:0.8,dist:0,tx:0,ty:0};
try{view=localStorage.getItem('view')||'2d';}catch(e){}
function setView(v){view=v;try{localStorage.setItem('view',v);}catch(e){}
  for(const b of document.querySelectorAll('#bar button'))b.className=b.dataset.v===v?'on':'';
  hint.textContent=v==='2d'?'':'drag to orbit, scroll or pinch to zoom'+(v==='blocks'?' (block height is visual only)':'');draw();}
for(const b of document.querySelectorAll('#bar button'))b.onclick=()=>setView(b.dataset.v);
function buildMap(b){
  const m=st.map,w=m.w,h=m.h,off=document.createElement('canvas');off.width=w;off.height=h;
  const im=off.getContext('2d').createImageData(w,h);occ=[];const bset=new Set(),fcount=new Map();
  for(let y=0;y<h;y++)for(let x=0;x<w;x++){const v=b[y*w+x],i=((h-1-y)*w+x)*4;im.data[i]=im.data[i+1]=im.data[i+2]=v;im.data[i+3]=255;
    const wx=m.ox+(x+0.5)*m.res,wy=m.oy+(y+0.5)*m.res;
    if(v<64){occ.push([wx,wy]);bset.add(Math.floor(wx/BS)+','+Math.floor(wy/BS));}
    else if(v>200){const key=Math.floor(wx/FT)+','+Math.floor(wy/FT);fcount.set(key,(fcount.get(key)||0)+1);}}
  off.getContext('2d').putImageData(im,0,0);mapImg=off;
  blockSet=bset;blocks=[...bset].map(s=>s.split(',').map(Number));
  const need=(FT/m.res)*(FT/m.res)*0.5;floor=[];for(const [key,n] of fcount)if(n>=need)floor.push(key.split(',').map(Number));
  if(!cam.dist){cam.tx=m.ox+w*m.res/2;cam.ty=m.oy+h*m.res/2;cam.dist=Math.max(w,h)*m.res*1.1;}
}
async function poll(){
  try{
    const r=await fetch('state.json',{cache:'no-store'});st=await r.json();fails=0;
    if(st.map&&st.map.ver!==mapVer){
      buildMap(new Uint8Array(await (await fetch('map.bin?v='+st.map.ver,{cache:'no-store'})).arrayBuffer()));mapVer=st.map.ver;}
    info.textContent='frame '+st.frame+' | people '+st.people.length+' | '+(st.map?'map '+st.map.w+'x'+st.map.h+' @ '+st.map.res+' m':'no map yet');
  }catch(e){if(++fails>2)info.textContent='lost connection to robot';}
  draw();setTimeout(poll,500);
}
function frame(){const d=devicePixelRatio||1,W=innerWidth,H=innerHeight;cv.width=W*d;cv.height=H*d;g.setTransform(d,0,0,d,0,0);return [W,H];}
function draw(){if(view==='2d')draw2d();else draw3d();}
function draw2d(){
  const [W,H]=frame();g.fillStyle='#16181d';g.fillRect(0,0,W,H);
  if(!st)return;
  let x0,y0,x1,y1;
  if(st.map&&mapImg){const m=st.map;x0=m.ox;y0=m.oy;x1=m.ox+m.w*m.res;y1=m.oy+m.h*m.res;}
  else{const c=st.lidar||st.robot||[0,0,0];x0=c[0]-5;x1=c[0]+5;y0=c[1]-5;y1=c[1]+5;}
  const k=Math.min(W/(x1-x0),(H-30)/(y1-y0))*0.95,cx=(x0+x1)/2,cy=(y0+y1)/2;
  const X=x=>W/2+(x-cx)*k,Y=y=>(H+30)/2-(y-cy)*k;
  if(st.map&&mapImg){g.imageSmoothingEnabled=false;g.drawImage(mapImg,X(x0),Y(y1),(x1-x0)*k,(y1-y0)*k);}
  g.fillStyle='#3c3';for(const p of st.scan)g.fillRect(X(p[0])-1,Y(p[1])-1,2,2);
  g.strokeStyle='rgba(60,150,255,.6)';g.lineWidth=1.5;for(const w of st.walls){g.beginPath();g.moveTo(X(w[0]),Y(w[1]));g.lineTo(X(w[2]),Y(w[3]));g.stroke();}
  g.strokeStyle='rgba(255,90,90,.6)';g.lineWidth=1.5;for(const p of st.people){g.beginPath();g.arc(X(p[0]),Y(p[1]),4,0,7);g.stroke();}
  if(st.path.length){g.strokeStyle='#fc0';g.lineWidth=2;g.beginPath();st.path.forEach((p,i)=>i?g.lineTo(X(p[0]),Y(p[1])):g.moveTo(X(p[0]),Y(p[1])));g.stroke();}
  if(st.lidar){const [lx,ly,la]=st.lidar,px=X(lx),py=Y(ly);g.strokeStyle='#0ff';g.lineWidth=2;g.beginPath();g.arc(px,py,7,0,7);g.stroke();
    g.beginPath();g.moveTo(px,py);g.lineTo(px+16*Math.cos(la),py-16*Math.sin(la));g.stroke();g.fillStyle='#0ff';g.font='12px sans-serif';g.fillText('LiDAR',px+10,py+18);}
  if(st.robot&&!st.lidar){const [rx,ry,ra]=st.robot,s=Math.max(8,0.25*k);g.fillStyle='#fff';g.beginPath();
    g.moveTo(X(rx)+s*Math.cos(ra),Y(ry)-s*Math.sin(ra));
    g.lineTo(X(rx)+s*0.6*Math.cos(ra+2.5),Y(ry)-s*0.6*Math.sin(ra+2.5));
    g.lineTo(X(rx)+s*0.6*Math.cos(ra-2.5),Y(ry)-s*0.6*Math.sin(ra-2.5));g.fill();}
}
// [cheesecake] 3D: orbit camera around (tx,ty), perspective projection onto the canvas
function projector(W,H){
  const c=Math.cos(cam.yaw),s=Math.sin(cam.yaw),cp=Math.cos(cam.pitch),sp=Math.sin(cam.pitch),F=H*0.9,d=cam.dist||10;
  const P=(x,y,z)=>{const dx=x-cam.tx,dy=y-cam.ty,x1=dx*c+dy*s,y1=-dx*s+dy*c,dep=y1*cp-z*sp+d;
    return dep<0.05?null:[W/2+F*x1/dep,(H+30)/2-F*(y1*sp+z*cp)/dep,dep];};
  return [P,cam.tx+d*cp*s,cam.ty-d*cp*c,F];
}
function poly(P,pts,fill){const q=pts.map(p=>P(...p));if(q.some(v=>!v))return;g.fillStyle=fill;g.beginPath();g.moveTo(q[0][0],q[0][1]);for(let i=1;i<q.length;i++)g.lineTo(q[i][0],q[i][1]);g.closePath();g.fill();}
function marker3d(P){
  if(st.path.length){g.strokeStyle='#fc0';g.lineWidth=2;g.beginPath();let on=false;for(const p of st.path){const q=P(p[0],p[1],0.02);if(!q)continue;on?g.lineTo(q[0],q[1]):g.moveTo(q[0],q[1]);on=true;}g.stroke();}
  g.fillStyle='rgba(255,90,90,.7)';for(const p of st.people){const q=P(p[0],p[1],0.05);if(q)g.fillRect(q[0]-2,q[1]-2,4,4);}
  if(st.lidar){const [lx,ly,la]=st.lidar,a=P(lx,ly,0),b=P(lx,ly,0.3),h=P(lx+0.3*Math.cos(la),ly+0.3*Math.sin(la),0.3);
    if(a&&b&&h){g.strokeStyle='#0ff';g.lineWidth=2;g.beginPath();g.moveTo(a[0],a[1]);g.lineTo(b[0],b[1]);g.lineTo(h[0],h[1]);g.stroke();
      g.fillStyle='#0ff';g.beginPath();g.arc(b[0],b[1],5,0,7);g.fill();g.font='12px sans-serif';g.fillText('LiDAR',b[0]+8,b[1]-6);}}
}
function hue(t){return 'hsl('+(190-190*Math.min(1,Math.max(0,t)))+',90%,55%)';}
function draw3d(){
  const [W,H]=frame();g.fillStyle=view==='cloud'?'#05070a':'#15181c';g.fillRect(0,0,W,H);
  if(!st||!st.map){g.fillStyle='#888';g.fillText('waiting for the SLAM map (./run.sh map)',20,60);return;}
  const [P,cx,cy,F]=projector(W,H),L=st.lidar||[cam.tx,cam.ty,0],m=st.map;
  // [cheesecake] 1 m floor grid
  g.strokeStyle=view==='cloud'?'rgba(0,200,255,.08)':'rgba(255,255,255,.06)';g.lineWidth=1;
  const gx0=Math.floor(m.ox),gy0=Math.floor(m.oy),gx1=Math.ceil(m.ox+m.w*m.res),gy1=Math.ceil(m.oy+m.h*m.res);
  for(let x=gx0;x<=gx1;x++){const a=P(x,gy0,0),b=P(x,gy1,0);if(a&&b){g.beginPath();g.moveTo(a[0],a[1]);g.lineTo(b[0],b[1]);g.stroke();}}
  for(let y=gy0;y<=gy1;y++){const a=P(gx0,y,0),b=P(gx1,y,0);if(a&&b){g.beginPath();g.moveTo(a[0],a[1]);g.lineTo(b[0],b[1]);g.stroke();}}
  if(view==='blocks'){
    for(const [i,j] of floor)poly(P,[[i*FT,j*FT,0],[(i+1)*FT,j*FT,0],[(i+1)*FT,(j+1)*FT,0],[i*FT,(j+1)*FT,0]],'#24303a');
    const far=Math.max(m.w,m.h)*m.res/2||5;
    const list=blocks.map(([i,j])=>{const x=(i+0.5)*BS,y=(j+0.5)*BS;return [i,j,(x-cx)**2+(y-cy)**2,Math.hypot(x-L[0],y-L[1])/far];}).sort((a,b)=>b[2]-a[2]);
    for(const [i,j,,t] of list){const x0=i*BS,x1=x0+BS,y0=j*BS,y1=y0+BS,hh=190-150*Math.min(1,t);
      if(cx<x0&&!blockSet.has((i-1)+','+j))poly(P,[[x0,y0,0],[x0,y1,0],[x0,y1,BH],[x0,y0,BH]],'hsl('+hh+',45%,30%)');
      if(cx>x1&&!blockSet.has((i+1)+','+j))poly(P,[[x1,y0,0],[x1,y1,0],[x1,y1,BH],[x1,y0,BH]],'hsl('+hh+',45%,30%)');
      if(cy<y0&&!blockSet.has(i+','+(j-1)))poly(P,[[x0,y0,0],[x1,y0,0],[x1,y0,BH],[x0,y0,BH]],'hsl('+hh+',45%,40%)');
      if(cy>y1&&!blockSet.has(i+','+(j+1)))poly(P,[[x0,y1,0],[x1,y1,0],[x1,y1,BH],[x0,y1,BH]],'hsl('+hh+',45%,40%)');
      poly(P,[[x0,y0,BH],[x1,y0,BH],[x1,y1,BH],[x0,y1,BH]],'hsl('+hh+',55%,58%)');}
  }else{
    const far=Math.max(m.w,m.h)*m.res/2||5;g.globalCompositeOperation='lighter';
    for(const p of occ){const q=P(p[0],p[1],0);if(!q)continue;const sz=Math.min(4,Math.max(1,F*0.012/q[2]));
      g.fillStyle=hue(Math.hypot(p[0]-L[0],p[1]-L[1])/far);g.fillRect(q[0]-sz/2,q[1]-sz/2,sz,sz);}
    g.fillStyle='rgba(255,255,255,.9)';for(const p of st.scan){const q=P(p[0],p[1],0.01);if(q)g.fillRect(q[0]-1,q[1]-1,2,2);}
    g.globalCompositeOperation='source-over';
  }
  marker3d(P);
}
// [cheesecake] orbit/zoom input (mouse and touch)
let drag=null,pinch=0,queued=false;
function redraw(){if(!queued){queued=true;requestAnimationFrame(()=>{queued=false;draw();});}}
cv.addEventListener('pointerdown',e=>{drag=[e.clientX,e.clientY];cv.setPointerCapture(e.pointerId);});
cv.addEventListener('pointerup',()=>drag=null);
cv.addEventListener('pointermove',e=>{if(!drag||view==='2d'||pinch)return;cam.yaw-=(e.clientX-drag[0])*0.008;
  cam.pitch=Math.min(1.5,Math.max(0.15,cam.pitch+(e.clientY-drag[1])*0.006));drag=[e.clientX,e.clientY];redraw();});
cv.addEventListener('wheel',e=>{if(view==='2d')return;e.preventDefault();cam.dist*=e.deltaY>0?1.12:1/1.12;redraw();},{passive:false});
cv.addEventListener('touchmove',e=>{if(e.touches.length!==2||view==='2d')return;const t=e.touches,dd=Math.hypot(t[0].clientX-t[1].clientX,t[0].clientY-t[1].clientY);
  if(pinch)cam.dist*=pinch/dd;pinch=dd;redraw();},{passive:true});
cv.addEventListener('touchend',()=>pinch=0);
addEventListener('resize',draw);setView(view);poll();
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
            self.map_meta = {'ver': self.map_ver, 'w': i.width, 'h': i.height, 'res': round(i.resolution, 4),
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
            snap = {'frame': fixed, 'robot': None, 'lidar': None, 'scan': [], 'people': [], 'walls': [], 'path': [], 'map': None}
            r = self.xf(fixed, base)
            if r:
                snap['robot'] = [round(v, 3) for v in r]
            if self.scan and (t := self.xf(fixed, self.scan[0])):
                snap['scan'] = to_frame(self.scan[1], *t)
                snap['lidar'] = [round(v, 3) for v in t]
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
