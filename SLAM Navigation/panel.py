#!/usr/bin/env python3
# [cheesecake] browser control panel: drive, height, map, goals, named places
# [cheesecake] python3 panel.py --port 8081 --config <slam_config.json>      real robot (run.sh starts it)
# [cheesecake]   --maps <dir>  --base <frame>  --height <min> <max> <default>  --no-pin (sim only)
# [cheesecake] python3 panel.py --print-pin    show the login PIN (made on first use)
# [cheesecake] python3 panel.py --selftest     offline check, no ROS needed
# [cheesecake] PIN login, one driver at a time. Plain HTTP: trusted LAN only
import hmac
import json
import math
import os
import re
import secrets
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

HERE = Path(__file__).resolve().parent
import config as cfg  # noqa: E402
from web_view import MAX_SCAN_POINTS, State, map_grey, to_frame, yaw_of  # noqa: E402

WATCHDOG = 0.4                       # [cheesecake] s without a command -> zero
ZEROS = 3                            # [cheesecake] zeros sent, then silence
HEIGHTS = (0.14, 0.36, 0.33)         # [cheesecake] vendor base: min, max, default (m)
DRIVER_TIMEOUT = 30.0                # [cheesecake] s of silence frees control
GOAL_SILENCE = 5.0                   # [cheesecake] s of silence cancels the driver's goal
TRIES_IP, TRIES_ALL, LOCK_S = 5, 20, 60.0   # [cheesecake] wrong PINs per window
PIN_PATH = HERE / '.panel_pin'
RAMP, HOLD_PERIOD = 0.05, 0.2        # [cheesecake] m/s height ramp; republish period (vendor times out at 1 s)
VENDOR_TIMEOUT = 1.0                 # [cheesecake] wl_base_node.cpp Timeout_threshold
BASE_LOST = 3.0                      # [cheesecake] s without the base before the height hold is dropped
OWN = 'panel'                        # [cheesecake] frame_id on our postures
NAME_RE = re.compile(r'[A-Za-z0-9][A-Za-z0-9 _-]{0,31}')


def number(data, key):
    v = data.get(key)
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or abs(v) > 1000:
        raise ValueError(f'"{key}" must be a finite number')
    return float(v)


def node_name(v):
    if not isinstance(v, str) or not NAME_RE.fullmatch(v.strip()):
        raise ValueError('name: 1-32 letters, numbers, spaces, _ or -')
    return v.strip()


def validate(path, data):
    # [cheesecake] returns clean args for a POST, raises ValueError
    if not isinstance(data, dict):
        raise ValueError('body must be a JSON object')
    if path == '/cmd':
        return {'v': number(data, 'v'), 'w': number(data, 'w')}
    if path == '/posture':
        return {'height': number(data, 'height')}
    if path in ('/stop', '/cancel', '/control'):
        return {}
    if path in ('/goal', '/initialpose'):
        return {'x': number(data, 'x'), 'y': number(data, 'y'), 'yaw': math.remainder(number(data, 'yaw'), math.tau)}
    if path == '/node':
        action = data.get('action')
        if action not in ('save', 'go', 'delete'):
            raise ValueError('action must be save, go or delete')
        out = {'action': action, 'name': node_name(data.get('name'))}
        if action == 'save' and any(k in data for k in ('x', 'y', 'yaw')):
            out['pose'] = [number(data, 'x'), number(data, 'y'), math.remainder(number(data, 'yaw'), math.tau)]
        return out
    raise ValueError('unknown command')


def origin_ok(origin, host):
    # [cheesecake] browsers send Origin on every POST; it must be this server
    if not origin or not host:
        return False
    u = urlsplit(origin)
    return u.scheme in ('http', 'https') and u.netloc == host


def load_pin(path):
    try:
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    except FileExistsError:
        os.chmod(path, 0o600)
    else:
        with os.fdopen(fd, 'w') as f:
            f.write(f'{secrets.randbelow(10 ** 6):06d}\n')
    pin = Path(path).read_text().strip()
    if not re.fullmatch(r'[0-9]{6}', pin):
        raise ValueError(f'{path} must hold 6 digits; delete it to get a new PIN')
    return pin


class Auth:
    # [cheesecake] pin None = no login (sim). Lockout only blocks new logins, never live sessions
    def __init__(self, pin):
        self.pin, self.lock, self.tokens, self.fails = pin, threading.Lock(), {}, deque()

    def new(self):
        token = secrets.token_urlsafe(24)
        with self.lock:
            self.tokens[token] = True
            while len(self.tokens) > 200:
                del self.tokens[next(iter(self.tokens))]
        return token

    def session(self, header):
        for part in (header or '').split(';'):
            k, _, v = part.strip().partition('=')
            if k == 'rig' and v in self.tokens:
                return v
        return None

    def login(self, pin, ip, now):
        # [cheesecake] (status, error, token)
        with self.lock:
            while self.fails and now - self.fails[0][0] > LOCK_S:
                self.fails.popleft()
            if len(self.fails) >= TRIES_ALL or sum(f[1] == ip for f in self.fails) >= TRIES_IP:
                return 429, 'too many wrong PINs, wait a minute', None
            if not (isinstance(pin, str) and hmac.compare_digest(pin.encode(), self.pin.encode())):
                self.fails.append((now, ip))
                return 401, 'wrong PIN', None
        return 200, None, self.new()


class Refused(Exception):
    pass


class Nodes:
    # [cheesecake] named places {name: [x, y, yaw]} in the map frame
    def __init__(self, path):
        self.path, self.data, self.broken = Path(path), {}, False
        try:
            raw = json.loads(self.path.read_text())
            self.data = {node_name(k): [float(a) for a in v][:3] for k, v in raw.items()}
            assert all(len(v) == 3 for v in self.data.values())
        except FileNotFoundError:
            pass
        except Exception as e:
            self.data, self.broken = {}, True      # [cheesecake] never overwrite a bad file
            print(f'WARNING: cannot read {self.path}: {e}', file=sys.stderr)

    def write(self, data):
        if self.broken:
            raise ValueError(f'{self.path.name} is unreadable; fix it first')
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.path.with_suffix('.tmp')
            tmp.write_text(json.dumps(data, indent=1))
            os.replace(tmp, self.path)
        except OSError as e:
            raise ValueError(f'cannot save places: {e.strerror}')
        self.data = data


class Control:
    # [cheesecake] shared command state; HTTP threads write, the ROS timer reads
    def __init__(self, max_v, max_w, nodes, heights=HEIGHTS):
        self.h_min, self.h_max, h_def = heights
        self.driver, self.seen, self.linked = None, 0.0, False
        self.lock = threading.RLock()
        self.max_v, self.max_w, self.nodes = max_v, max_w, nodes
        self.v = self.w = self.cmd_t = 0.0
        self.active, self.zeros = False, 0
        self.h_def = self.height = h_def      # [cheesecake] height = target
        self.hold, self.sent, self.pub_h, self.pub_t = False, False, h_def, 0.0
        self.picked_t, self.ok_t = -1e9, -1e9
        self.heard, self.leg = (h_def, -1e9), None   # [cheesecake] (height, time): last posture from anyone
        self.foreign_t = -1e9
        self.localised = True                 # [cheesecake] False = map exists, robot not placed on it
        self.goal, self.gen, self.status, self.remaining = None, 0, 'idle', None
        self.actions = deque(maxlen=20)
        self.pose = None                      # [cheesecake] robot pose, map frame only

    def cancel(self):
        self.gen += 1
        self.goal, self.remaining = None, None
        self.actions.append(('cancel',))

    def release(self):
        if self.active:
            self.active, self.zeros = False, ZEROS
        self.v = self.w = 0.0

    def drive(self, v, w, now):
        with self.lock:
            v = max(-self.max_v, min(self.max_v, v))
            w = max(-self.max_w, min(self.max_w, w))
            if not v and not w:
                self.release()
                return
            if not self.active or self.goal:
                self.cancel()                 # [cheesecake] manual beats autonomous
                self.status = 'canceled by manual drive' if self.status in ('sending', 'navigating') else self.status
            self.v, self.w, self.cmd_t, self.active, self.zeros = v, w, now, True, 0

    def stop(self):
        with self.lock:
            self.release()
            self.zeros = ZEROS
            if self.hold:                     # [cheesecake] freeze the ramp here
                self.height = self.clamp(self.current_height(time.monotonic())) if self.pub_h is None else self.pub_h
            if self.status in ('sending', 'navigating'):
                self.status = 'canceled'
            self.cancel()

    def go(self, x, y, yaw):
        with self.lock:
            self.release()
            self.gen += 1
            self.goal, self.status, self.remaining = [x, y, yaw], 'sending', None
            self.actions.append(('goal', x, y, yaw, self.gen))

    def owner(self, now):
        with self.lock:
            if self.driver and now - self.seen > DRIVER_TIMEOUT:
                self.driver = None
            return self.driver

    def touch(self, who, now):
        with self.lock:
            if who == self.owner(now):
                self.seen = now

    def role(self, who, now):
        d = self.owner(now)
        return 'free' if d is None else 'you' if d == who else 'other'

    def set_linked(self, ok, now):
        with self.lock:
            if self.linked and not ok:
                self.stop()
            self.linked = ok
            if ok:
                self.ok_t = now
            elif now - self.ok_t > BASE_LOST:
                self.hold = False             # [cheesecake] a restarted base must not get a jump

    def clamp(self, h):
        return min(self.h_max, max(self.h_min, h))

    def current_height(self, now):
        # [cheesecake] measured, else what we hold, else last heard (< 1 s), else the base default
        with self.lock:
            if self.leg and now - self.leg[1] < 2.0:
                return self.leg[0]
            if self.hold and self.pub_h is not None:
                return self.pub_h
            return self.heard[0] if now - self.heard[1] < VENDOR_TIMEOUT else self.h_def

    def height_source(self, now):
        with self.lock:
            if self.leg and now - self.leg[1] < 2.0:
                return 'measured'
            if self.hold:
                return 'commanded'
            if now - self.foreign_t < VENDOR_TIMEOUT:
                return 'another node'
            return 'default' if self.sent else 'default, not sent'

    def posture(self, now):
        # [cheesecake] height to publish now, or None. Keeps going without any browser
        with self.lock:
            dt = now - self.pub_t
            if not self.hold or dt < HOLD_PERIOD - 0.01:
                return None
            step = RAMP * HOLD_PERIOD             # [cheesecake] fixed 0.01 m per message
            if self.pub_h is None:                # [cheesecake] start is read at first publish, not at the click
                self.hold = False
                self.pub_h = self.clamp(self.current_height(now))
                self.hold = True
            self.pub_h += max(-step, min(step, self.height - self.pub_h))
            self.pub_t, self.sent, self.heard = now, True, (self.pub_h, now)
            return self.pub_h

    def foreign_posture(self, h, now):
        with self.lock:
            if not math.isfinite(h):
                return
            # [cheesecake] a message in flight right after our pick: ignore (same rule as Cerebro)
            if self.hold and now - self.picked_t < 0.5:
                if self.pub_h is None:
                    self.heard = (self.clamp(h), now)
                return
            self.heard, self.foreign_t, self.hold = (self.clamp(h), now), now, False

    def tick(self, now):
        # [cheesecake] (v, w) to publish, or None for silence
        with self.lock:
            if self.goal and now - self.seen > GOAL_SILENCE:
                self.stop()
                self.status = 'canceled: driver connection lost'
            if self.active and now - self.cmd_t > WATCHDOG:
                self.release()
            if self.active:
                return self.v, self.w
            if self.zeros:
                self.zeros -= 1
                return 0.0, 0.0
            return None

    def command(self, path, a, now, who=None):
        with self.lock:
            owner = self.owner(now)
            motion = path in ('/cmd', '/posture', '/goal') or (path == '/node' and a['action'] == 'go')
            if motion or path == '/initialpose':
                if who != owner:
                    raise Refused('another device has control: press "Take control"' if owner
                                  else 'press "Take control" first')
                if motion and not self.linked:
                    raise Refused('robot base not connected')
                if motion and path in ('/goal', '/node') and not self.localised:
                    raise Refused('robot position unknown: use "Set position" first')
                self.seen = now
            if path == '/control':
                if who != owner:
                    self.stop()                   # [cheesecake] zero first, then hand over
                self.driver, self.seen = who, now
            elif path == '/cmd':
                self.drive(a['v'], a['w'], now)
            elif path == '/posture':
                if not self.hold:
                    self.pub_h, self.pub_t, self.hold = None, now - HOLD_PERIOD, True
                self.height, self.picked_t = self.clamp(a['height']), now
            elif path == '/initialpose':
                self.stop()
                self.actions.append(('pose', a['x'], a['y'], a['yaw']))
            elif path in ('/stop', '/cancel'):
                self.stop()
                if path == '/stop' and who != owner:
                    self.driver = None            # [cheesecake] or a held joystick would restart it
            elif path == '/goal':
                self.go(**a)
            elif a['action'] == 'go':
                if a['name'] not in self.nodes.data:
                    raise ValueError('no such place')
                self.go(*self.nodes.data[a['name']])
            elif a['action'] == 'delete':
                self.nodes.write({k: v for k, v in self.nodes.data.items() if k != a['name']})
            else:
                pose = a.get('pose') or self.pose
                if not pose:
                    raise ValueError('no map position yet')
                self.nodes.write({**self.nodes.data, a['name']: [round(v, 3) for v in pose]})


PAGE = b"""<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot control</title>
<style>
*{box-sizing:border-box}
:root{--bg:#16181d;--panel:#1f2229;--line:#2e333d;--fg:#e4e6eb;--muted:#8b919c;--accent:#4fb3bf;--danger:#d9675f;--warn:#e0a458;--ease:.15s ease}
html,body{margin:0;height:100%;background:var(--bg);color:var(--fg);font:14px system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}
body{display:grid;grid-template-columns:1fr 340px;grid-template-rows:auto 1fr}
header{grid-column:1/3;display:flex;flex-wrap:wrap;gap:4px 16px;padding:8px 12px;background:var(--panel);border-bottom:1px solid var(--line);align-items:center;color:var(--muted)}
header>b{color:var(--fg);letter-spacing:.08em}
header span b{font-variant-numeric:tabular-nums;color:var(--fg);font-weight:600}
#alert{display:none;background:var(--danger);color:#fff;padding:2px 10px;border-radius:999px;font-weight:600}
#mapbox{position:relative;min-height:0}
canvas{position:absolute;inset:0;width:100%;height:100%;touch-action:none;cursor:crosshair}
#navinfo{position:absolute;left:10px;bottom:8px;right:10px;font-size:12px;color:#cfd3da;pointer-events:none;text-shadow:0 0 3px #000,0 0 3px #000}
aside{overflow-y:auto;padding:12px 14px;background:var(--panel);border-left:1px solid var(--line)}
h2{font-size:11px;font-weight:600;letter-spacing:.08em;text-transform:uppercase;color:var(--muted);margin:18px 0 8px}
#drive{display:flex;gap:16px;align-items:center;justify-content:center;padding:4px 0}
#joy{width:150px;height:150px;border-radius:50%;background:radial-gradient(circle,#262a32 0,#1b1e24 70%);border:1px solid var(--line);position:relative;touch-action:none;flex:none;user-select:none;transition:opacity var(--ease)}
#knob{width:56px;height:56px;border-radius:50%;background:var(--accent);box-shadow:0 2px 10px #0008;position:absolute;left:45px;top:45px;pointer-events:none}
#stop{width:110px;height:110px;border-radius:50%;background:var(--danger);color:#fff;border:0;box-shadow:0 0 0 4px #d9675f40;font:700 22px system-ui,sans-serif;letter-spacing:.05em;cursor:pointer;flex:none;touch-action:manipulation;transition:transform var(--ease),box-shadow var(--ease)}
#stop:hover{box-shadow:0 0 0 6px #d9675f55}
#stop:active{transform:scale(.95)}
button{background:#2a2e37;color:var(--fg);border:1px solid var(--line);border-radius:6px;padding:6px 12px;cursor:pointer;font:inherit;transition:background var(--ease),border-color var(--ease),color var(--ease),transform var(--ease)}
button:hover{background:#333844}
button:active{transform:scale(.97)}
button.on{background:var(--accent);color:var(--bg);border-color:var(--accent)}
button:focus-visible,input:focus-visible{outline:2px solid var(--accent);outline-offset:2px}
label{display:grid;grid-template-columns:70px 1fr 70px;gap:8px;align-items:center;margin:8px 0;color:var(--muted)}
label output{text-align:right;font-variant-numeric:tabular-nums;color:var(--fg)}
input[type=range]{width:100%;accent-color:var(--accent);min-width:0}
input[type=text]{background:var(--bg);color:var(--fg);border:1px solid var(--line);border-radius:6px;padding:6px 8px;min-width:0;flex:1;font:inherit;transition:border-color var(--ease)}
input[type=text]:focus{border-color:var(--accent)}
.row{display:flex;gap:6px;margin:6px 0;align-items:center}
.row span{flex:1;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
#take.on{cursor:default}
#nobase{display:none;background:var(--warn);color:var(--bg);padding:2px 10px;border-radius:999px;font-weight:600}
#tools{position:absolute;right:10px;top:10px;display:flex;gap:6px}
#tools button{background:#1f2229e6;backdrop-filter:blur(4px)}
.locked #joy,.locked #h{opacity:.35}
#login{display:none;position:fixed;inset:0;z-index:5;background:var(--bg);flex-direction:column;gap:14px;align-items:center;justify-content:center;padding:16px;text-align:center;color:var(--muted);animation:fade .25s ease}
#login b{color:var(--fg);font-size:18px}
#login input{font-size:28px;width:9em;flex:none;text-align:center;letter-spacing:6px}
#login button{font-size:16px;padding:8px 30px;background:var(--accent);color:var(--bg);border-color:var(--accent)}
@keyframes fade{from{opacity:0;transform:translateY(6px)}to{opacity:1;transform:none}}
kbd{background:#2a2e37;border:1px solid var(--line);border-radius:4px;padding:0 5px;font:12px ui-monospace,monospace;color:var(--fg)}
.keys{line-height:1.9;color:var(--muted);font-size:13px}
#msg{color:var(--warn);min-height:1.2em;font-size:13px}
@media(prefers-reduced-motion:reduce){*{transition:none!important;animation:none!important}}
@media(max-width:760px){
 body{display:block;height:auto}
 header{position:sticky;top:0;z-index:1;font-size:13px}
 #mapbox{height:42vh}
 aside{overflow:visible;border:0}}
</style></head><body>
<form id="login"><b>Robot control</b><span>Enter the 6-digit PIN shown by run.sh</span>
<input type="text" id="pin" inputmode="numeric" maxlength="6" autocomplete="off"><button>Log in</button><span id="pinmsg" style="color:var(--warn)"></span></form>
<header><b>ROBOT</b><button id="take">Take control</button><span id="nobase">robot base not connected: driving disabled</span>
<span>speed <b id="sv">-</b></span><span>turn <b id="sw">-</b></span><span>height <b id="sh">-</b></span>
<span>pitch <b id="sp">-</b></span><span>mode <b id="sm">-</b></span><span>link <b id="sl">connecting</b></span>
<span id="alert">FALLEN</span></header>
<div id="mapbox"><canvas id="c"></canvas><div id="tools"><button id="v3d">3D view</button><button id="reset">Reset view</button></div><div id="navinfo"></div></div>
<aside>
<div id="drive"><div id="joy"><div id="knob"></div></div><button id="stop">STOP</button></div>
<div id="msg"></div>
<label>Height<input type="range" id="h" step="0.005"><output id="ho"></output></label>
<label>Speed<input type="range" id="mv" min="0.02" step="0.01"><output id="mvo"></output></label>
<label>Turn<input type="range" id="mw" min="0.1" step="0.05"><output id="mwo"></output></label>
<h2>Autonomous</h2>
<div class="row"><button id="mgo" class="on">Click map: go</button><button id="msave">Click map: save place</button><button id="mpose" style="display:none">Set position</button></div>
<div class="row"><input type="text" id="name" maxlength="32" placeholder="place name, e.g. kitchen"><button id="here">Save here</button></div>
<div id="nodes"></div>
<div class="row"><button id="cancel">Cancel goal</button></div>
<h2>Keys (hold to move)</h2>
<div class="keys"><kbd>W</kbd> <kbd>S</kbd> / <kbd>&uarr;</kbd> <kbd>&darr;</kbd> forward, back<br>
<kbd>A</kbd> <kbd>D</kbd> / <kbd>&larr;</kbd> <kbd>&rarr;</kbd> turn left, right<br>
<kbd>R</kbd> <kbd>F</kbd> raise, lower<br><kbd>Space</kbd> stop and cancel goal<br>
Gamepad: left stick drive, RB/LB raise/lower, B stop</div>
</aside>
<script>
const $=id=>document.getElementById(id),cv=$('c'),g=cv.getContext('2d');
let st=null,mapVer=-1,mapImg=null,fails=0,view=null,click=null,mode='go';
let d3=false,Z=1,panX=0,panY=0,blocks=[],blockSet=new Set(),floor=[];
const ptrs=new Map(),cam={yaw:-0.6,pitch:0.8,dist:0,tx:0,ty:0},BS=0.05,BH=0.5,FT=0.25;
const keys=new Set();let joy=null,moving=false,busy=false,hTouch=0,hDirty=false,padLock=false,inited=false,nodeSig='';
async function post(path,body,keep){
  try{const r=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body||{}),
      keepalive:!!keep,signal:AbortSignal.timeout(1000)});
    if(r.status===401){needLogin();return false;}
    const j=await r.json();if(path!=='/cmd'||!r.ok)$('msg').textContent=j.error||'';return r.ok;
  }catch(e){$('msg').textContent='command not delivered';return false;}
}
const canDrive=()=>!!(st&&st.control==='you'&&st.base_ok);
function needLogin(){if($('login').style.display==='flex')return;st=null;mapVer=-1;mapImg=null;moving=false;
  g.clearRect(0,0,cv.width,cv.height);$('login').style.display='flex';$('pin').focus();}
$('login').onsubmit=async e=>{e.preventDefault();
  try{const r=await fetch('/login',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({pin:$('pin').value.trim()})});
    $('pin').value='';if(r.ok){$('login').style.display='none';$('pinmsg').textContent='';}else $('pinmsg').textContent=(await r.json()).error;
  }catch(x){$('pinmsg').textContent='robot not reachable';}};
$('take').onclick=()=>{keys.clear();joy=null;knob(0,0);post('/control');};
// [cheesecake] drive input -> (-1..1 forward, -1..1 left)
const KEYMAP={KeyW:[1,0],ArrowUp:[1,0],KeyS:[-1,0],ArrowDown:[-1,0],KeyA:[0,1],ArrowLeft:[0,1],KeyD:[0,-1],ArrowRight:[0,-1]};
const lim=v=>Math.max(-1,Math.min(1,v));
function pad(){
  const p=navigator.getGamepads&&[...navigator.getGamepads()].find(x=>x);if(!p||!document.hasFocus())return null;
  const dz=v=>Math.abs(v)<0.15?0:v,b=i=>p.buttons[i]&&p.buttons[i].pressed;
  return {f:-dz(p.axes[1]||0),t:-dz(p.axes[0]||0),h:(b(5)?1:0)-(b(4)?1:0),stop:b(1)};
}
function input(){
  let f=0,t=0,h=(keys.has('KeyR')?1:0)-(keys.has('KeyF')?1:0);
  for(const k of keys)if(KEYMAP[k]){f+=KEYMAP[k][0];t+=KEYMAP[k][1];}
  if(joy){f+=joy[0];t+=joy[1];}
  const p=pad();
  if(p){if(p.stop&&!padLock){stopAll();padLock=true;}
    if(!p.f&&!p.t&&!p.stop)padLock=false;
    if(!padLock){f+=p.f;t+=p.t;h+=p.h;}}
  return [lim(f),lim(t),lim(h)];
}
function send(){
  const [f,t,h]=input(),v=f*+$('mv').value,w=t*+$('mw').value;
  if(!canDrive()){moving=false;hDirty=false;return;}
  if(h){setHeight(+$('h').value+h*0.006);}
  if(hDirty){hDirty=false;post('/posture',{height:+$('h').value});}
  if(v||w){moving=true;if(!busy){busy=true;post('/cmd',{v,w}).then(()=>busy=false);}}
  else if(moving){moving=false;post('/cmd',{v:0,w:0});}
}
setInterval(send,100);
function release(){keys.clear();joy=null;knob(0,0);if(moving){moving=false;post('/cmd',{v:0,w:0},true);}}
function stopAll(){keys.clear();joy=null;knob(0,0);moving=false;post('/stop',{},true);}
function setHeight(v){$('h').value=v;$('ho').textContent=(+$('h').value).toFixed(3)+' m';hDirty=true;hTouch=Date.now();}
$('h').oninput=()=>setHeight(+$('h').value);
for(const [id,out,u] of [['mv','mvo',' m/s'],['mw','mwo',' rad/s']])$(id).oninput=()=>$(out).textContent=(+$(id).value).toFixed(2)+u;
const typing=e=>e.target.matches('input[type=text],textarea,select');
addEventListener('keydown',e=>{
  if($('login').style.display==='flex'||typing(e)||e.ctrlKey||e.metaKey||e.altKey)return;
  if(e.code==='Space'){e.preventDefault();if(!e.repeat)stopAll();return;}
  if(KEYMAP[e.code]||e.code==='KeyR'||e.code==='KeyF'){e.preventDefault();if(!e.repeat)keys.add(e.code);}
});
addEventListener('keyup',e=>{if(keys.delete(e.code)||e.code==='Space')e.preventDefault();send();});
addEventListener('blur',release);addEventListener('pagehide',release);
document.addEventListener('visibilitychange',()=>{if(document.hidden)release();});
$('stop').addEventListener('pointerdown',stopAll);$('stop').onclick=e=>{if(!e.detail)stopAll();};
$('cancel').onclick=()=>post('/cancel');
function knob(x,y){$('knob').style.transform='translate('+x*47+'px,'+y*47+'px)';}
function joyMove(e){if(!canDrive()){$('msg').textContent=st&&!st.base_ok?'robot base not connected':'press "Take control" first';return;}const r=$('joy').getBoundingClientRect();let x=(e.clientX-r.left-r.width/2)/60,y=(e.clientY-r.top-r.height/2)/60;
  const n=Math.hypot(x,y);if(n>1){x/=n;y/=n;}knob(x,y);const dz=v=>Math.abs(v)<0.15?0:v;joy=[-dz(y),-dz(x)];}
$('joy').addEventListener('pointerdown',e=>{$('joy').setPointerCapture(e.pointerId);joyMove(e);send();});
$('joy').addEventListener('pointermove',e=>{if(joy)joyMove(e);});
for(const ev of ['pointerup','pointercancel','lostpointercapture'])$('joy').addEventListener(ev,()=>{joy=null;knob(0,0);send();});
function setMode(m){mode=m;for(const k of ['go','save','pose'])$('m'+k).className=k===m?'on':'';}
for(const k of ['go','save','pose'])$('m'+k).onclick=()=>setMode(k);
$('here').onclick=()=>post('/node',{action:'save',name:$('name').value});
function drawNodes(){
  const sig=JSON.stringify(st.nodes);if(sig===nodeSig)return;nodeSig=sig;$('nodes').textContent='';
  for(const n of Object.keys(st.nodes).sort()){
    const d=document.createElement('div'),s=document.createElement('span');d.className='row';s.textContent=n;d.append(s);
    for(const [label,action] of [['Go','go'],['Delete','delete']]){const b=document.createElement('button');b.textContent=label;
      b.onclick=()=>{if(action==='go'||confirm('Delete place "'+n+'"?'))post('/node',{action,name:n});};d.append(b);}
    $('nodes').append(d);}
}
// [cheesecake] map view
function fit(){
  const d=devicePixelRatio||1,W=cv.clientWidth,H=cv.clientHeight;
  if(cv.width!==Math.round(W*d)||cv.height!==Math.round(H*d)){cv.width=Math.round(W*d);cv.height=Math.round(H*d);}
  g.setTransform(d,0,0,d,0,0);
  let x0,y0,x1,y1;
  if(st&&st.map&&mapImg){const m=st.map;x0=m.ox;y0=m.oy;x1=m.ox+m.w*m.res;y1=m.oy+m.h*m.res;}
  else{const c=(st&&st.robot)||[0,0,0];x0=c[0]-5;x1=c[0]+5;y0=c[1]-5;y1=c[1]+5;}
  const k=Math.min(W/(x1-x0),H/(y1-y0))*0.95*Z,cx=(x0+x1)/2,cy=(y0+y1)/2,ox=W/2+panX,oy=H/2+panY;
  return {W,H,k,X:x=>ox+(x-cx)*k,Y:y=>oy-(y-cy)*k,x:px=>(px-ox)/k+cx,y:py=>(oy-py)/k+cy};
}
function arrow(x,y,a,len,col){g.strokeStyle=g.fillStyle=col;g.lineWidth=2;g.beginPath();g.arc(x,y,5,0,7);g.fill();
  g.beginPath();g.moveTo(x,y);g.lineTo(x+len*Math.cos(a),y-len*Math.sin(a));g.stroke();}
function draw(){
  if(d3)return draw3d();
  const V=view=click?click.view:fit(),{W,H,k,X,Y}=V;
  g.fillStyle='#16181d';g.fillRect(0,0,W,H);if(!st)return;
  if(st.map&&mapImg){const m=st.map;g.imageSmoothingEnabled=false;g.drawImage(mapImg,X(m.ox),Y(m.oy+m.h*m.res),m.w*m.res*k,m.h*m.res*k);}
  g.fillStyle='#3c3';for(const p of st.scan)g.fillRect(X(p[0])-1,Y(p[1])-1,2,2);
  if(st.path.length){g.strokeStyle='#fc0';g.lineWidth=2;g.beginPath();st.path.forEach((p,i)=>i?g.lineTo(X(p[0]),Y(p[1])):g.moveTo(X(p[0]),Y(p[1])));g.stroke();}
  g.font='12px sans-serif';
  if(st.frame==='map')for(const [n,p] of Object.entries(st.nodes)){arrow(X(p[0]),Y(p[1]),p[2],12,'#c6f');g.fillText(n,X(p[0])+7,Y(p[1])+15);}
  if(st.goal)arrow(X(st.goal[0]),Y(st.goal[1]),st.goal[2],22,'#f60');
  if(click)arrow(X(click.x),Y(click.y),click.yaw,26,'#fff');
  if(st.robot){const [x,y,a]=st.robot,s=Math.max(10,0.25*k);g.fillStyle='#0ff';g.beginPath();
    g.moveTo(X(x)+s*Math.cos(a),Y(y)-s*Math.sin(a));
    for(const d of [2.5,-2.5])g.lineTo(X(x)+s*0.7*Math.cos(a+d),Y(y)-s*0.7*Math.sin(a+d));g.fill();}
}
// [cheesecake] 3D: orbit camera and perspective projection, same method as web_view.py
function draw3d(){
  const d=devicePixelRatio||1,W=cv.clientWidth,H=cv.clientHeight;cv.width=Math.round(W*d);cv.height=Math.round(H*d);g.setTransform(d,0,0,d,0,0);
  g.fillStyle='#15181c';g.fillRect(0,0,W,H);if(!st)return;
  const m=st.map,R=st.robot||[0,0,0];
  if(!cam.dist){cam.tx=m?m.ox+m.w*m.res/2:R[0];cam.ty=m?m.oy+m.h*m.res/2:R[1];cam.dist=m?Math.max(m.w,m.h)*m.res*1.2:8;}
  const c=Math.cos(cam.yaw),s=Math.sin(cam.yaw),cp=Math.cos(cam.pitch),sp=Math.sin(cam.pitch),F=Math.min(H,W)*0.9;
  const P=(x,y,z)=>{const dx=x-cam.tx,dy=y-cam.ty,x1=dx*c+dy*s,y1=-dx*s+dy*c,dep=y1*cp-z*sp+cam.dist;
    return dep<0.05?null:[W/2+F*x1/dep,H/2-F*(y1*sp+z*cp)/dep];};
  const path2d=pts=>{const q=pts.map(p=>P(...p));if(q.some(v=>!v))return false;g.beginPath();q.forEach((v,i)=>i?g.lineTo(v[0],v[1]):g.moveTo(v[0],v[1]));return true;};
  const poly=(pts,col)=>{if(path2d(pts)){g.closePath();g.fillStyle=col;g.fill();}};
  const line=(pts,col,w)=>{if(path2d(pts)){g.strokeStyle=col;g.lineWidth=w;g.stroke();}};
  if(m){const cx=cam.tx+cam.dist*cp*s,cy=cam.ty-cam.dist*cp*c;
    for(const [i,j] of floor){const x=i*FT,y=j*FT;poly([[x,y,0],[x+FT,y,0],[x+FT,y+FT,0],[x,y+FT,0]],'#2b3945');}
    const list=blocks.map(([i,j])=>[i,j,((i+0.5)*BS-cx)**2+((j+0.5)*BS-cy)**2]).sort((a,b)=>b[2]-a[2]);
    for(const [i,j] of list){const x0=i*BS,x1=x0+BS,y0=j*BS,y1=y0+BS,has=(a,b)=>blockSet.has(a+','+b);
      if(cx<x0&&!has(i-1,j))poly([[x0,y0,0],[x0,y1,0],[x0,y1,BH],[x0,y0,BH]],'#24556a');
      if(cx>x1&&!has(i+1,j))poly([[x1,y0,0],[x1,y1,0],[x1,y1,BH],[x1,y0,BH]],'#24556a');
      if(cy<y0&&!has(i,j-1))poly([[x0,y0,0],[x1,y0,0],[x1,y0,BH],[x0,y0,BH]],'#2f7089');
      if(cy>y1&&!has(i,j+1))poly([[x0,y1,0],[x1,y1,0],[x1,y1,BH],[x0,y1,BH]],'#2f7089');
      poly([[x0,y0,BH],[x1,y0,BH],[x1,y1,BH],[x0,y1,BH]],'#4fb3c9');}
  }else{g.fillStyle='#888';g.font='13px sans-serif';g.fillText('no map yet',10,20);}
  g.fillStyle='#3c3';for(const p of st.scan){const q=P(p[0],p[1],0.18);if(q)g.fillRect(q[0]-1.5,q[1]-1.5,3,3);}
  if(st.path.length>1)line(st.path.map(p=>[p[0],p[1],0.02]),'#fc0',2);
  if(st.goal)line([[st.goal[0],st.goal[1],0],[st.goal[0],st.goal[1],0.6]],'#f60',4);
  if(st.robot){const [x,y,a]=st.robot,z=st.height,pt=(da,r)=>[x+r*Math.cos(a+da),y+r*Math.sin(a+da),z];
    line([[x,y,0],[x,y,z]],'#fff',3);poly([pt(0,0.3),pt(2.5,0.2),pt(-2.5,0.2)],'#ff0');}
}
function buildBlocks(b){
  const m=st.map,set=new Set(),free=new Map();
  for(let y=0;y<m.h;y++)for(let x=0;x<m.w;x++){const v=b[y*m.w+x],wx=m.ox+(x+0.5)*m.res,wy=m.oy+(y+0.5)*m.res;
    if(v<64)set.add(Math.floor(wx/BS)+','+Math.floor(wy/BS));
    else if(v>200){const k=Math.floor(wx/FT)+','+Math.floor(wy/FT);free.set(k,(free.get(k)||0)+1);}}
  blockSet=set;blocks=[...set].map(k=>k.split(',').map(Number));
  const need=(FT/m.res)**2*0.5;floor=[...free].filter(e=>e[1]>=need).map(e=>e[0].split(',').map(Number));
}
$('v3d').onclick=()=>{d3=!d3;click=null;$('v3d').className=d3?'on':'';draw();};
$('reset').onclick=()=>{Z=1;panX=panY=0;cam.dist=0;cam.yaw=-0.6;cam.pitch=0.8;draw();};
// [cheesecake] one finger: goal (2D) or orbit (3D). Two fingers or wheel: zoom. Two fingers or right-drag: pan
function zoomAt(px,py,f){
  if(d3){cam.dist=Math.min(80,Math.max(0.5,cam.dist/f));return;}
  const n=Math.min(12,Math.max(0.5,Z*f)),dx=px-cv.clientWidth/2,dy=py-cv.clientHeight/2;f=n/Z;Z=n;
  panX=dx-(dx-panX)*f;panY=dy-(dy-panY)*f;
}
const at=e=>{const r=cv.getBoundingClientRect();return [e.clientX-r.left,e.clientY-r.top];};
const two=()=>{const [a,b]=[...ptrs.values()];return [(a[0]+b[0])/2,(a[1]+b[1])/2,Math.hypot(a[0]-b[0],a[1]-b[1])||1];};
cv.addEventListener('contextmenu',e=>e.preventDefault());
cv.addEventListener('wheel',e=>{e.preventDefault();zoomAt(...at(e),e.deltaY>0?1/1.15:1.15);draw();},{passive:false});
cv.addEventListener('pointerdown',e=>{
  const [px,py]=at(e);cv.setPointerCapture(e.pointerId);ptrs.set(e.pointerId,[px,py]);
  if(ptrs.size>1||d3||e.button!==0){click=null;draw();return;}
  if(!st||st.frame!=='map'){$('msg').textContent='no map yet: start SLAM or localisation first';return;}
  click={view,px,py,x:view.x(px),y:view.y(py),yaw:st.robot?Math.atan2(view.y(py)-st.robot[1],view.x(px)-st.robot[0]):0};draw();
});
cv.addEventListener('pointermove',e=>{
  const old=ptrs.get(e.pointerId);if(!old)return;const p=at(e),was=ptrs.size===2?two():null;ptrs.set(e.pointerId,p);
  if(was){const now=two();zoomAt(now[0],now[1],now[2]/was[2]);if(!d3){panX+=now[0]-was[0];panY+=now[1]-was[1];}}
  else if(d3){cam.yaw-=(p[0]-old[0])*0.008;cam.pitch=Math.min(1.5,Math.max(0.15,cam.pitch+(p[1]-old[1])*0.006));}
  else if(click){const dx=p[0]-click.px,dy=p[1]-click.py;if(Math.hypot(dx,dy)>10)click.yaw=Math.atan2(-dy,dx);}
  else if(e.buttons&6){panX+=p[0]-old[0];panY+=p[1]-old[1];}
  draw();});
cv.addEventListener('pointercancel',e=>{ptrs.delete(e.pointerId);click=null;draw();});
cv.addEventListener('pointerup',e=>{ptrs.delete(e.pointerId);if(!click)return;const {x,y,yaw}=click;click=null;
  if(mode==='save')post('/node',{action:'save',name:$('name').value,x,y,yaw});
  else if(mode==='pose'){if(st.control==='you'){post('/initialpose',{x,y,yaw});setMode('go');}else $('msg').textContent='press "Take control" first';}
  else if(!st.localised)$('msg').textContent='robot position unknown: press "Set position" first';
  else if(!canDrive())$('msg').textContent=st&&!st.base_ok?'robot base not connected':'press "Take control" first';
  else if(st.nav.ready)post('/goal',{x,y,yaw});else $('msg').textContent='autonomous mode not running';
  draw();});
function show(){
  $('sv').textContent=st.v===null?'-':st.v.toFixed(2)+' m/s';$('sw').textContent=st.w===null?'-':st.w.toFixed(2)+' rad/s';
  $('sh').textContent=st.height.toFixed(3)+' m'+(st.height_src==='measured'?'':' ('+st.height_src+')');
  $('sp').textContent=st.pitch===null?'-':st.pitch.toFixed(1)+'\\u00b0';
  $('sm').textContent=st.mode;$('sl').textContent=st.robot_link?'ok':'NO ROBOT DATA';$('sl').style.color=st.robot_link?'#3c3':'#f66';
  $('alert').style.display=st.fallen?'inline':'none';
  $('nobase').style.display=st.base_ok?'none':'inline';
  const mine=st.control==='you';$('take').textContent=mine?'You have control':st.control==='other'?'Take control (another device driving)':'Take control';
  $('take').className=mine?'on':'';document.body.classList.toggle('locked',!canDrive());$('h').disabled=!canDrive();
  $('mpose').style.display=st.can_set_pose?'':'none';if(!st.can_set_pose&&mode==='pose')setMode('go');
  $('navinfo').textContent=!st.localised?'position unknown: press Set position, then tap where the robot is and drag to its heading':st.nav.ready?'goal: '+st.nav.status+(st.nav.remaining!==null?', '+st.nav.remaining.toFixed(2)+' m to go':'')+' | click to send, drag for heading':'autonomous mode not running';
  if(!inited){inited=true;for(const [id,m,d] of [['mv',st.limits.max_v,st.limits.v],['mw',st.limits.max_w,st.limits.w]]){$(id).max=m;$(id).value=d;$(id).oninput();}
    $('h').min=st.limits.h_min;$('h').max=st.limits.h_max;hTouch=0;}
  if(Date.now()-hTouch>1500){$('h').value=st.height_cmd;$('ho').textContent=st.height_cmd.toFixed(3)+' m';}
  drawNodes();
}
async function poll(){
  try{
    const r=await fetch('state.json',{cache:'no-store',signal:AbortSignal.timeout(1500)});
    if(r.status===401){needLogin();setTimeout(poll,1000);return;}
    st=await r.json();fails=0;$('login').style.display='none';
    if(st.map&&st.map.ver!==mapVer){
      const b=new Uint8Array(await (await fetch('map.bin?v='+st.map.ver,{cache:'no-store'})).arrayBuffer()),{w,h,ver}=st.map;
      if(b.length===w*h){const off=document.createElement('canvas');off.width=w;off.height=h;const im=off.getContext('2d').createImageData(w,h);
        for(let y=0;y<h;y++)for(let x=0;x<w;x++){const v=b[y*w+x],i=((h-1-y)*w+x)*4;im.data[i]=im.data[i+1]=im.data[i+2]=v;im.data[i+3]=255;}
        off.getContext('2d').putImageData(im,0,0);mapImg=off;mapVer=ver;buildBlocks(b);}}
    if(st.v!==undefined)show();
  }catch(e){if(++fails>2){$('sl').textContent='LOST';$('sl').style.color='#f66';release();}}
  if(st&&st.v!==undefined)draw();setTimeout(poll,300);
}
addEventListener('resize',draw);poll();
</script></body></html>"""


def make_server(port, state, control, auth):
    class Handler(BaseHTTPRequestHandler):
        timeout = 10
        protocol_version = 'HTTP/1.1'   # [cheesecake] reuse connections: new ones can cost 200 ms

        def reply(self, code, body, kind='application/json', token=None):
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Frame-Options', 'DENY')   # [cheesecake] no clickjacking
            if token:
                self.send_header('Set-Cookie', f'rig={token}; HttpOnly; SameSite=Strict; Path=/')
            self.end_headers()
            self.wfile.write(body)

        def session(self):
            # [cheesecake] (token or None, token to set as cookie)
            token = auth.session(self.headers.get('Cookie'))
            if token or auth.pin:
                return token, None
            token = auth.new()
            return token, token

        def do_GET(self):
            path = self.path.split('?')[0]
            if path == '/':
                return self.reply(200, PAGE, 'text/html; charset=utf-8')
            if path not in ('/state.json', '/map.bin'):
                return self.send_error(404)
            token, fresh = self.session()
            if not token:
                return self.reply(401, b'{"error":"login required"}')
            now = time.monotonic()
            control.touch(token, now)
            js, mb = state.get()
            if path == '/map.bin':
                return self.reply(200, mb, 'application/octet-stream', fresh)
            if len(js) > 2:                       # [cheesecake] per-device field on the shared snapshot
                js = js[:-1] + f',"control":"{control.role(token, now)}"}}'.encode()
            self.reply(200, js, token=fresh)

        def do_POST(self):
            code, error, cookie = 200, None, None
            keep = False
            try:
                n = int(self.headers.get('Content-Length') or 0)
                if not 0 <= n <= 1024:
                    raise ValueError('body too large')
                raw = self.rfile.read(n)
                keep = True
                if not origin_ok(self.headers.get('Origin'), self.headers.get('Host')):
                    code, error = 403, 'cross-origin request refused'
                elif self.headers.get_content_type() != 'application/json':
                    code, error = 415, 'JSON only'
                elif self.path == '/login':
                    data = json.loads(raw)
                    if auth.pin:
                        pin = data.get('pin') if isinstance(data, dict) else None
                        code, error, cookie = auth.login(pin, self.client_address[0], time.monotonic())
                else:
                    token, cookie = self.session()
                    if not token:
                        code, error = 401, 'login required'
                    else:
                        now = time.monotonic()
                        control.touch(token, now)
                        control.command(self.path, validate(self.path, json.loads(raw)), now, token)
            except Refused as e:
                code, error = 409, str(e)
            except (ValueError, RecursionError) as e:
                code, error = 400, str(e)
            if not keep:
                self.close_connection = True   # [cheesecake] unread body left on the socket
            self.reply(code, json.dumps({'error': error} if error else {'ok': True}).encode(), token=cookie)

        def log_message(self, *a):
            pass

    srv = ThreadingHTTPServer(('0.0.0.0', port), Handler)
    srv.daemon_threads = True
    return srv


def arg(name, default):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else default


def main():
    if '--print-pin' in sys.argv:
        try:
            return print(load_pin(PIN_PATH))
        except (OSError, ValueError) as e:
            sys.exit(f'ERROR: PIN: {e}')
    port = int(arg('--port', 8081))
    base = arg('--base', 'base_link')
    try:
        c = cfg.load(arg('--config', cfg.DEFAULT_PATH))
    except cfg.ConfigError as e:
        sys.exit(f'ERROR: config: {e}')
    speed = c['speed']
    heights = HEIGHTS
    if '--height' in sys.argv:
        i = sys.argv.index('--height')
        heights = tuple(float(x) for x in sys.argv[i + 1:i + 4])
    maps = Path(arg('--maps', str(HERE / os.path.expanduser(c['paths']['maps_dir']))))
    ctl = Control(speed['nav_max_vx'], speed['nav_max_wz'], Nodes(maps / 'nodes.json'), heights)
    try:
        auth = Auth(None if '--no-pin' in sys.argv else load_pin(PIN_PATH))
    except (OSError, ValueError) as e:
        sys.exit(f'ERROR: PIN: {e}')
    state = State()
    try:
        srv = make_server(port, state, ctl, auth)
    except OSError as e:
        sys.exit(f'ERROR: panel cannot use port {port} ({e.strerror}). Change display.panel_port in the config')

    import rclpy
    import tf2_ros
    from action_msgs.srv import CancelGoal
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
    from rclpy.action import ActionClient
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from sensor_msgs.msg import Imu, JointState, LaserScan
    from std_msgs.msg import Float64

    class Panel(Node):
        def __init__(self):
            super().__init__('panel')
            self.tf = tf2_ros.Buffer()
            self.tfl = tf2_ros.TransformListener(self.tf, self)
            self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
            self.posture_pub = self.create_publisher(JointState, 'cmd_posture', 10)
            self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
            self.create_subscription(JointState, 'cmd_posture', self.on_posture, 10)
            self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
            self.cancel_all = self.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')
            self.scan = self.path = self.map_meta = None
            self.map_bin, self.map_ver = None, 0
            self.odom = self.pitch = None               # [cheesecake] (value, wall time)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
            self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
            self.create_subscription(NavPath, 'plan', self.on_path, 10)
            self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
            self.create_subscription(Imu, 'imu/data', self.on_imu, qos_profile_sensor_data)
            self.create_subscription(Float64, 'leg_height', self.on_leg, 10)
            # [cheesecake] wall clock: the watchdog must run even if sim time stops
            steady = Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(0.05, self.control_tick, clock=steady)
            self.create_timer(0.2, self.snapshot, clock=steady)

        def twist(self, v, w):
            m = Twist()
            m.linear.x, m.angular.z = float(v), float(w)
            self.cmd_pub.publish(m)

        def control_tick(self):
            out = ctl.tick(time.monotonic())
            with ctl.lock:
                actions = list(ctl.actions)
                ctl.actions.clear()
            height = ctl.posture(time.monotonic())
            for a in actions:
                if a[0] == 'cancel':
                    if self.cancel_all.service_is_ready():
                        self.cancel_all.call_async(CancelGoal.Request())   # [cheesecake] empty = all goals
                elif a[0] == 'pose':
                    self.set_pose(*a[1:])
                else:
                    self.send_goal(*a[1:])
            if out:
                self.twist(*out)
            if height is not None:
                m = JointState()
                m.header.stamp = self.get_clock().now().to_msg()
                m.header.frame_id = OWN
                m.name = ['joint_height', 'joint_roll', 'joint_pitching']
                m.position = [float(height), 0.0, 0.0]
                self.posture_pub.publish(m)

        def on_posture(self, m):
            if m.header.frame_id == OWN:
                return
            try:
                h = [m.position[m.name.index(n)] for n in ('joint_height', 'joint_roll', 'joint_pitching')][0]
            except (ValueError, IndexError):
                return
            ctl.foreign_posture(h, time.monotonic())

        def set_pose(self, x, y, yaw):
            m = PoseWithCovarianceStamped()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.pose.pose.position.x, m.pose.pose.position.y = x, y
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            m.pose.covariance[0] = m.pose.covariance[7] = 0.25      # [cheesecake] RViz2 defaults
            m.pose.covariance[35] = 0.0685
            self.pose_pub.publish(m)

        def set_status(self, gen, status, done=False):
            with ctl.lock:
                if gen == ctl.gen:
                    ctl.status = status
                    if done:
                        ctl.goal, ctl.remaining, self.path = None, None, None

        def send_goal(self, x, y, yaw, gen):
            if gen != ctl.gen:
                return
            if not self.nav.server_is_ready():
                return self.set_status(gen, 'autonomous mode not running', True)
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)

            def feedback(f):
                with ctl.lock:
                    if gen == ctl.gen:
                        ctl.remaining = round(f.feedback.distance_remaining, 2)

            def result(f):
                status = {4: 'succeeded', 5: 'canceled', 6: 'aborted'}.get(f.result().status, 'ended')
                self.set_status(gen, status, True)

            def accepted(f):
                h = f.result()
                if not h.accepted:
                    return self.set_status(gen, 'rejected', True)
                if gen != ctl.gen:
                    return h.cancel_goal_async()      # [cheesecake] stopped while it was in flight
                self.set_status(gen, 'navigating')
                h.get_result_async().add_done_callback(result)

            self.path = None
            self.nav.send_goal_async(goal, feedback_callback=feedback).add_done_callback(accepted)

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
            self.scan = (s.header.frame_id, pts, time.monotonic())

        def on_path(self, p):
            self.path = (p.header.frame_id, [(q.pose.position.x, q.pose.position.y) for q in p.poses])

        def on_odom(self, m):
            t = m.twist.twist
            self.odom = ((t.linear.x, t.angular.z), time.monotonic())

        def on_imu(self, m):
            o = m.orientation
            s = 2 * (o.w * o.y - o.z * o.x)
            self.pitch = (math.degrees(math.asin(max(-1.0, min(1.0, s)))), time.monotonic())

        def on_leg(self, m):
            if math.isfinite(m.data):
                ctl.leg = (m.data, time.monotonic())

        def xf(self, fixed, frame):
            try:
                t = self.tf.lookup_transform(fixed, frame, Time()).transform
            except tf2_ros.TransformException:
                return None
            return t.translation.x, t.translation.y, yaw_of(t.rotation)

        def snapshot(self):
            now = time.monotonic()
            fresh = lambda x, age=1.0: x[0] if x and now - x[1] < age else None
            fixed = next((f for f in ('map', 'odom') if self.tf.can_transform(f, base, Time())), base)
            # [cheesecake] saved map before localisation: still show the map, without a robot on it
            lost = self.map_meta is not None and fixed != 'map'
            if lost:
                fixed = 'map'
            robot = self.xf(fixed, base)
            ctl.localised = not lost
            scan, path = [], []
            if self.scan and now - self.scan[2] < 1.0 and (t := self.xf(fixed, self.scan[0])):
                scan = to_frame(self.scan[1], *t)
            if self.path and self.path[1] and (t := self.xf(fixed, self.path[0])):
                path = to_frame(self.path[1], *t)
            odom, pitch = fresh(self.odom), fresh(self.pitch)
            ready = self.nav.server_is_ready()
            # [cheesecake] base present = odometry arriving and someone listening to cmd_vel
            ctl.set_linked(odom is not None and self.cmd_pub.get_subscription_count() > 0, now)
            # [cheesecake] also offered while AMCL runs, so a wrong tap can be corrected
            can_set = self.map_meta is not None and fixed == 'map' and (lost or 'amcl' in self.get_node_names())
            with ctl.lock:
                ctl.pose = list(robot) if robot and fixed == 'map' else None
                if not ready and ctl.status in ('sending', 'navigating'):
                    ctl.status, ctl.goal, ctl.remaining = 'autonomous mode not running', None, None
                snap = {
                    'frame': fixed, 'robot': [round(v, 3) for v in robot] if robot else None, 'scan': scan,
                    'path': path if ctl.goal else [], 'map': self.map_meta if fixed == 'map' else None,
                    'goal': ctl.goal, 'nav': {'ready': ready, 'status': ctl.status, 'remaining': ctl.remaining},
                    'v': round(odom[0], 3) if odom else None, 'w': round(odom[1], 3) if odom else None,
                    'pitch': round(pitch, 1) if pitch is not None else None,
                    'fallen': pitch is not None and abs(pitch) > 40,
                    'height': round(ctl.current_height(now), 3),
                    'height_cmd': ctl.height if ctl.hold else round(ctl.current_height(now), 3),
                    'height_src': ctl.height_source(now), 'localised': not lost, 'can_set_pose': can_set,
                    'mode': 'manual' if ctl.active else 'autonomous' if ctl.status in ('sending', 'navigating') else 'idle',
                    'robot_link': odom is not None, 'base_ok': ctl.linked,
                    'limits': {'max_v': ctl.max_v, 'max_w': ctl.max_w, 'h_min': ctl.h_min, 'h_max': ctl.h_max,
                               'v': speed['teleop_speed'], 'w': speed['teleop_turn']},
                    'nodes': ctl.nodes.data,
                }
            state.set(snap, self.map_bin)

    # [cheesecake] keep the context alive on Ctrl+C so the last zero can be sent
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    import signal

    def quit_(*_):
        raise KeyboardInterrupt
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, quit_)
    node = Panel()
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f'panel: http://localhost:{port}', flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        srv.shutdown()
        if rclpy.ok() and ctl.active:
            node.twist(0, 0)


def selftest():
    import tempfile
    import urllib.error
    import urllib.request
    nan, inf = float('nan'), float('inf')
    # [cheesecake] validation
    for path, bad in [('/cmd', {'v': nan, 'w': 0}), ('/cmd', {'v': 0, 'w': inf}), ('/cmd', {'v': '1', 'w': 0}),
                      ('/cmd', {'v': True, 'w': 0}), ('/cmd', {'v': 0}), ('/cmd', [1, 2]), ('/posture', {'height': None}),
                      ('/goal', {'x': 1, 'y': 2}), ('/goal', {'x': 1e9, 'y': 0, 'yaw': 0}), ('/nope', {}),
                      ('/node', {'action': 'run', 'name': 'a'}), ('/node', {'action': 'save', 'name': 'a', 'x': 1})]:
        try:
            validate(path, bad)
            raise AssertionError(f'accepted {path} {bad}')
        except ValueError:
            pass
    # [cheesecake] node names
    assert node_name(' kitchen 2 ') == 'kitchen 2'
    for bad in ('', ' ', '../x', 'a/b', '<b>', 'x' * 33, 5, None):
        try:
            node_name(bad)
            raise AssertionError(f'accepted name {bad!r}')
        except ValueError:
            pass
    tmp = Path(tempfile.mkdtemp()) / 'nodes.json'
    ctl = Control(0.15, 0.5, Nodes(tmp))
    ctl.linked = True
    ctl.command('/node', validate('/node', {'action': 'save', 'name': 'a', 'x': 1, 'y': 2, 'yaw': 0}), 0)
    assert Nodes(tmp).data == {'a': [1, 2, 0]}
    tmp.write_text('{broken')
    try:
        Nodes(tmp).write({})
        raise AssertionError('overwrote a broken file')
    except ValueError:
        assert tmp.read_text() == '{broken'
    # [cheesecake] watchdog
    ctl = Control(0.15, 0.5, Nodes(tmp.with_name('none.json')))
    assert ctl.tick(0) is None
    ctl.drive(9, -9, 10.0)
    assert ctl.tick(10.3) == (0.15, -0.5)
    assert [ctl.tick(10.41 + i * 0.05) for i in range(5)] == [(0, 0)] * ZEROS + [None] * 2
    ctl.drive(0.1, 0, 20)
    ctl.drive(0, 0, 20.1)
    assert ctl.tick(20.15) == (0, 0), 'release'
    # [cheesecake] manual and stop override goals
    ctl.seen = 30.0
    ctl.go(1, 1, 0)
    ctl.actions.clear()
    gen = ctl.gen
    ctl.drive(0.1, 0, 30)
    assert ctl.goal is None and ctl.gen > gen and list(ctl.actions) == [('cancel',)]
    ctl.go(1, 1, 0)
    assert ctl.tick(30.1) == (0, 0) and not ctl.active
    ctl.stop()
    assert ctl.goal is None and ctl.status == 'canceled'
    # [cheesecake] Origin check, over real HTTP
    assert origin_ok('http://pi:8081', 'pi:8081')
    for o in (None, '', 'null', 'http://evil', 'http://pi:8080', 'file://pi:8081'):
        assert not origin_ok(o, 'pi:8081'), o
    # [cheesecake] one driver, takeover, viewer STOP, bench, silence
    ctl = Control(0.15, 0.5, Nodes(tmp.with_name('none.json')))
    drive = {'v': 0.1, 'w': 0.0}

    def refused(path, a, now, who):
        try:
            ctl.command(path, a, now, who)
        except Refused as e:
            return str(e)
        raise AssertionError(f'{who} allowed {path}')
    assert 'Take control' in refused('/cmd', drive, 0, 'a')
    ctl.command('/control', {}, 0, 'a')
    assert 'not connected' in refused('/cmd', drive, 0, 'a') and not ctl.active
    ctl.set_linked(True, 0)
    ctl.command('/cmd', drive, 1, 'a')
    assert 'another device' in refused('/cmd', drive, 1, 'b') and 'another' in refused('/posture', {'height': 0.2}, 1, 'b')
    ctl.command('/control', {}, 1.1, 'b')
    assert not ctl.active and ctl.tick(1.15) == (0, 0), 'takeover sends zero'
    ctl.command('/cmd', drive, 2, 'b')
    ctl.command('/stop', {}, 2.1, 'a')
    assert ctl.tick(2.15) == (0, 0) and ctl.driver is None and refused('/cmd', drive, 2.2, 'b')
    ctl.command('/control', {}, 3, 'a')
    assert ctl.role('b', 32) == 'other' and ctl.role('b', 34) == 'free'
    ctl.command('/control', {}, 40, 'a')
    ctl.command('/goal', {'x': 1, 'y': 1, 'yaw': 0}, 40, 'a')
    ctl.tick(40 + GOAL_SILENCE + 1)
    assert ctl.goal is None and 'lost' in ctl.status
    # [cheesecake] height: silent until asked, ramp, hold, STOP freeze, yield
    lo, hi, h0 = HEIGHTS
    ctl = Control(0.15, 0.5, Nodes(tmp.with_name('none.json')))
    ctl.set_linked(True, 0)
    ctl.command('/control', {}, 0, 'a')

    def run(t0, t1):
        out = [ctl.posture(t0 + i * 0.05) for i in range(int((t1 - t0) / 0.05))]
        return [h for h in out if h is not None]
    assert run(0, 5) == [] and ctl.height_source(5) == 'default, not sent'
    ctl.command('/posture', {'height': 0.14}, 10, 'a')
    out = run(10, 12)
    assert 9 <= len(out) <= 11 and abs(out[0] - (h0 - 0.01)) < 1e-6 and 0.21 <= out[-1] <= 0.25, out
    assert max(abs(x - y) for x, y in zip(out, out[1:])) <= 0.011
    ctl.stop()
    assert set(run(12, 100)) == {out[-1]}, 'STOP freezes; hold outlives the driver'
    ctl.command('/control', {}, 100, 'a')
    ctl.command('/posture', {'height': 9}, 100, 'a')
    assert ctl.height == hi and run(100, 110)[-1] == hi
    ctl.foreign_posture(0.2, 111)
    assert not ctl.hold and run(111, 112) == [] and ctl.current_height(111.5) == 0.2
    assert ctl.height_source(111.5) == 'another node' and ctl.current_height(113) == h0
    ctl.command('/control', {}, 120, 'a')
    ctl.command('/posture', {'height': 0.2}, 120, 'a')
    ctl.foreign_posture(0.3, 120.2)
    assert ctl.hold, 'message in flight right after a pick'
    ctl.leg = (0.3, 130)
    ctl.hold = False
    ctl.command('/control', {}, 130, 'a')
    ctl.command('/posture', {'height': 0.2}, 130, 'a')
    assert abs(run(130, 130.1)[0] - 0.29) < 1e-6, 'ramp starts at the measured height'
    ctl.hold, ctl.leg = False, None
    ctl.foreign_posture(0.2, 130.5)
    ctl.command('/posture', {'height': 0.3}, 130.6, 'a')
    assert abs(run(130.6, 130.7)[0] - 0.21) < 1e-6, 'ramp starts at the last height heard'
    ctl.set_linked(False, 131)
    assert not ctl.hold, 'lost for more than BASE_LOST'
    ctl.set_linked(False, 140)
    assert not ctl.hold and run(140, 141) == []
    # [cheesecake] initial pose: driver only, goals wait for it
    ctl.set_linked(True, 150)
    ctl.localised = False
    goal = {'x': 1.0, 'y': 1.0, 'yaw': 0.0}
    assert 'another' in refused('/initialpose', goal, 131, 'b')
    ctl.command('/control', {}, 150, 'a')
    assert 'Set position' in refused('/goal', goal, 150, 'a')
    ctl.actions.clear()
    ctl.command('/initialpose', goal, 150, 'a')
    assert ctl.actions[-1] == ('pose', 1.0, 1.0, 0.0)
    # [cheesecake] PIN file and lockout
    pf = tmp.with_name('pin')
    pin = load_pin(pf)
    assert re.fullmatch(r'[0-9]{6}', pin) and load_pin(pf) == pin
    assert os.name == 'nt' or pf.stat().st_mode & 0o777 == 0o600
    wrong = f'{(int(pin) + 1) % 10 ** 6:06d}'
    au = Auth(pin)
    assert [au.login(wrong, 'x', 0)[0] for _ in range(TRIES_IP + 1)] == [401] * TRIES_IP + [429]
    assert au.login(pin, 'x', 1)[0] == 429 and au.login(pin, 'y', 1)[0] == 200
    assert au.login(pin, 'x', LOCK_S + 2)[0] == 200
    for i in range(TRIES_ALL):
        au.login(wrong, str(i), 100)
    assert au.login(pin, 'z', 101)[0] == 429
    # [cheesecake] Origin, login and cookie, over real HTTP
    assert origin_ok('http://pi:8081', 'pi:8081')
    for o in (None, '', 'null', 'http://evil', 'http://pi:8080', 'file://pi:8081'):
        assert not origin_ok(o, 'pi:8081'), o
    ctl = Control(0.15, 0.5, Nodes(tmp.with_name('none.json')))
    ctl.linked = True
    st = State()
    st.set({'frame': 'map'})
    srv = make_server(0, st, ctl, Auth(pin))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f'http://127.0.0.1:{srv.server_address[1]}'

    def send(path, body=None, origin=base, kind='application/json', cookie=None):
        headers = {'Content-Type': kind, **({'Origin': origin} if origin else {}), **({'Cookie': cookie} if cookie else {})}
        try:
            r = urllib.request.urlopen(urllib.request.Request(base + path, body.encode() if body else None, headers))
            return r.status, r.read(), r.headers.get('Set-Cookie') or ''
        except urllib.error.HTTPError as e:
            return e.code, e.read(), ''
    for path in ('/state.json', '/map.bin'):
        assert send(path)[0] == 401
    for path in ('/cmd', '/stop', '/control'):
        assert send(path, '{"v":0.1,"w":0}')[0] == 401
    assert send('/login', json.dumps({'pin': pin}), 'http://evil')[0] == 403
    assert send('/login', json.dumps({'pin': wrong}))[0] == 401
    code, _, sc = send('/login', json.dumps({'pin': pin}))
    assert code == 200 and 'HttpOnly' in sc and 'SameSite=Strict' in sc
    ck = 'other=1; ' + sc.split(';')[0]
    assert json.loads(send('/state.json', cookie=ck)[1])['control'] == 'free'
    assert send('/cmd', '{"v":0.1,"w":0}', cookie=ck)[0] == 409
    assert send('/control', '{}', cookie=ck)[0] == 200
    assert send('/cmd', '{"v":0.1,"w":0}', cookie=ck)[0] == 200 and ctl.active
    ctl.release()
    assert send('/cmd', '{"v":0.1,"w":0}', 'http://evil.example', cookie=ck)[0] == 403
    assert send('/cmd', '{"v":0.1,"w":0}', None, cookie=ck)[0] == 403
    assert send('/cmd', '{"v":0.1,"w":0}', kind='text/plain', cookie=ck)[0] == 415
    for bad in ('{"v":NaN,"w":0}', 'junk', 'x' * 2000):
        assert send('/cmd', bad, cookie=ck)[0] == 400
    assert not ctl.active
    assert b'Robot control' in send('/')[1]
    srv.shutdown()
    print('selftest ok')


if __name__ == '__main__':
    selftest() if '--selftest' in sys.argv else main()
