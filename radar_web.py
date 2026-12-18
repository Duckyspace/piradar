import argparse, json, math, threading, time
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

R_MEAS = 14000.0      # measurement noise variance mm^2 (~118mm std) - higher = calmer
SIGMA_A = 2200.0      # process accel std mm/s^2 (higher = snappier)
P0_V = 4000000.0      # initial velocity variance
MAX_SPEED = 10000.0   # mm/s gate (~10 m/s): reject teleport jumps
MATCH = 900
TTL = 0.45
MIN_HITS = 3
MOVE_THRESH = 220     # mm/s: below this a contact reads as still (no fake motion)
STATIC_SECONDS = 25
TRAIL_LEN = 34
RANGE = 8000
FOV_LIMIT = 60.0
MIN_R = 700.0
ENGINE_HZ = 25.0

@dataclass
class Target:
    x: float
    y: float

HEADER = b"\xaa\xff\x03\x00"
TAIL = b"\x55\xcc"
CFG_HEAD = b"\xfd\xfc\xfb\xfa"
CFG_TAIL = b"\x04\x03\x02\x01"

def _dec(l, h):
    v = ((h & 0x7F) << 8) | l
    return v if (h & 0x80) else -v

def _cfg_frame(cmd, data=b""):
    payload = cmd.to_bytes(2, "little") + data
    return CFG_HEAD + len(payload).to_bytes(2, "little") + payload + CFG_TAIL

class LD2450:
    def __init__(self, port="/dev/ttyUSB0", baud=256000, zone=None):
        import serial
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.t = []
        self.lock = threading.Lock()
        self.run = True
        if zone is not None:
            try:
                self.set_zone(zone)
            except Exception as e:
                print("zone config failed (continuing without it):", e)
        threading.Thread(target=self.loop, daemon=True).start()
    def _cmd(self, cmd, data=b""):
        self.ser.write(_cfg_frame(cmd, data))
        time.sleep(0.06)
        self.ser.reset_input_buffer()
    def set_zone(self, regions):
        # regions: [] -> disable filtering; otherwise up to 3 (x1,y1,x2,y2) mm boxes, detect-only.
        self._cmd(0x00FF, (1).to_bytes(2, "little"))      # enter config
        mode = 1 if regions else 0
        data = mode.to_bytes(2, "little")
        for i in range(3):
            x1, y1, x2, y2 = regions[i] if i < len(regions) else (0, 0, 0, 0)
            for v in (x1, y1, x2, y2):
                data += int(v).to_bytes(2, "little", signed=True)
        self._cmd(0x0079, data)                           # set region filter
        self._cmd(0x00FE)                                 # exit config
        print("zone filter set:", "disabled" if not regions else regions)
    def loop(self):
        buf = bytearray()
        while self.run:
            n = self.ser.in_waiting
            d = self.ser.read(n if n and n > 0 else 1)
            if not d:
                continue
            buf.extend(d)
            if len(buf) > 4096:
                del buf[:-1024]
            while True:
                i = buf.find(HEADER)
                if i < 0:
                    if len(buf) > 3: del buf[:-3]
                    break
                if len(buf) < i + 30:
                    del buf[:i]; break
                f = bytes(buf[i:i+30])
                if f[28:30] != TAIL:
                    del buf[:i+4]; continue
                ts = []
                for k in range(3):
                    o = 4 + k*8
                    x = _dec(f[o], f[o+1]); y = _dec(f[o+2], f[o+3])
                    if x == 0 and y == 0: continue
                    ts.append(Target(float(x), float(y)))
                with self.lock: self.t = ts
                del buf[:i+30]
    def get(self):
        with self.lock: return list(self.t)
    def close(self): self.run = False

class Demo:
    def __init__(self, n=3):
        self.t0 = time.time(); self.n = n
    def get(self):
        import random
        t = time.time() - self.t0; o = []
        for k in range(self.n):
            b = math.radians(-50 + 100*(0.5 + 0.5*math.sin(t*(0.2+0.09*k)+k*1.3)))
            r = 900 + 5200*(0.5 + 0.5*math.sin(t*0.16 + k*1.9))
            o.append(Target(r*math.sin(b)+random.uniform(-70,70), r*math.cos(b)+random.uniform(-70,70)))
        return o
    def close(self): pass

def _kf(p, v, p00, p01, p11, z, dt):
    # One step of a 1D constant-velocity Kalman filter. Returns updated state+cov.
    pp = p + v*dt
    sa = SIGMA_A*SIGMA_A
    q00 = sa*dt*dt*dt*dt/4.0
    q01 = sa*dt*dt*dt/2.0
    q11 = sa*dt*dt
    pp00 = p00 + 2.0*dt*p01 + dt*dt*p11 + q00
    pp01 = p01 + dt*p11 + q01
    pp11 = p11 + q11
    s = pp00 + R_MEAS
    k0 = pp00/s
    k1 = pp01/s
    innov = z - pp
    return (pp + k0*innov, v + k1*innov,
            (1.0-k0)*pp00, (1.0-k0)*pp01, pp11 - k1*pp01)

class Tracker:
    def __init__(self):
        self.tracks = {}
        self.nid = 1
    def update(self, dets):
        now = time.time()
        pred = {}
        for tid, tr in self.tracks.items():
            dt = max(1e-3, now - tr["t"])
            pred[tid] = (tr["x"] + tr["vx"]*dt, tr["y"] + tr["vy"]*dt, dt)
        pairs = []
        for tid, tr in self.tracks.items():
            px, py, dt = pred[tid]
            gate = min(MATCH, MAX_SPEED*dt)   # speed gate: no teleport jumps
            g2 = gate*gate
            for i, (x, y) in enumerate(dets):
                d2 = (x-px)*(x-px) + (y-py)*(y-py)
                if d2 <= g2: pairs.append((d2, tid, i))
        pairs.sort(key=lambda p: p[0])
        ut, ud = set(), set()
        for d2, tid, i in pairs:
            if tid in ut or i in ud: continue
            mx, my = dets[i]; tr = self.tracks[tid]
            dt = pred[tid][2]
            tr["x"], tr["vx"], tr["px00"], tr["px01"], tr["px11"] = _kf(
                tr["x"], tr["vx"], tr["px00"], tr["px01"], tr["px11"], mx, dt)
            tr["y"], tr["vy"], tr["py00"], tr["py01"], tr["py11"] = _kf(
                tr["y"], tr["vy"], tr["py00"], tr["py01"], tr["py11"], my, dt)
            tr["t"] = now; tr["last"] = now
            tr["hits"] = min(tr["hits"]+1, 999)
            if math.hypot(tr["vx"], tr["vy"]) > MOVE_THRESH:
                tr["moved"] = now
            tr["trail"].append((round(tr["x"]), round(tr["y"])))
            if len(tr["trail"]) > TRAIL_LEN: tr["trail"].pop(0)
            ut.add(tid); ud.add(i)
        for i, (x, y) in enumerate(dets):
            if i not in ud:
                self.tracks[self.nid] = {"x": x, "y": y, "vx": 0.0, "vy": 0.0,
                    "px00": R_MEAS, "px01": 0.0, "px11": P0_V,
                    "py00": R_MEAS, "py01": 0.0, "py11": P0_V,
                    "t": now, "last": now, "moved": now,
                    "hits": 1, "trail": [(round(x), round(y))]}
                self.nid += 1
        for tid in [k for k, v in self.tracks.items() if now-v["last"] > TTL]:
            del self.tracks[tid]
        out = []
        for tid, tr in self.tracks.items():
            if tr["hits"] < MIN_HITS: continue
            static = (now - tr["moved"]) > STATIC_SECONDS
            sp = math.hypot(tr["vx"], tr["vy"])
            vx = round(tr["vx"]) if sp >= MOVE_THRESH else 0
            vy = round(tr["vy"]) if sp >= MOVE_THRESH else 0
            out.append({"id": tid, "x": round(tr["x"]), "y": round(tr["y"]),
                        "vx": vx, "vy": vy,
                        "static": static, "trail": tr["trail"]})
        return out

class Engine:
    def __init__(self, reader):
        self.reader = reader; self.tracker = Tracker()
        self.latest = []; self.lock = threading.Lock(); self.run = True
        threading.Thread(target=self.loop, daemon=True).start()
    def loop(self):
        while self.run:
            raw = []
            for t in self.reader.get():
                r = math.hypot(t.x, t.y)
                if r < MIN_R or r > RANGE:
                    continue
                if abs(math.degrees(math.atan2(t.x, t.y))) > FOV_LIMIT:
                    continue
                raw.append((t.x, t.y))
            tr = self.tracker.update(raw)
            with self.lock: self.latest = tr
            time.sleep(1.0/ENGINE_HZ)
    def get(self):
        with self.lock: return list(self.latest)
    def close(self):
        self.run = False; self.reader.close()

engine = None

MANIFEST = json.dumps({
    "name": "Pi Radar", "short_name": "Radar", "display": "standalone",
    "background_color": "#010406", "theme_color": "#010406", "start_url": "/"
})

PAGE = r"""<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">
<meta name="theme-color" content="#010406">
<link rel="manifest" href="/manifest.json">
<title>Pi Radar</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
html,body{height:100%;background:#010406;overflow:hidden;
 font-family:'Courier New',ui-monospace,monospace;-webkit-user-select:none;user-select:none}
#c{position:fixed;inset:0;display:block;width:100vw;height:100vh}
.ov{position:fixed;inset:0;pointer-events:none}
.bg{position:fixed;inset:0;pointer-events:none;background:
 radial-gradient(circle at 50% 56%, rgba(16,74,98,.42), rgba(2,8,12,0) 60%),
 radial-gradient(circle at 50% 50%, #020a10 0%, #010406 80%);}
.scan{background:repeating-linear-gradient(to bottom,rgba(0,0,0,0) 0,rgba(0,0,0,0) 2px,rgba(0,0,0,.10) 3px,rgba(0,0,0,0) 4px);opacity:.5}
.vig{box-shadow:inset 0 0 180px 50px rgba(0,0,0,.85)}
.brk{position:fixed;width:30px;height:30px;border:1.5px solid rgba(56,224,255,.5);pointer-events:none;filter:drop-shadow(0 0 6px rgba(56,224,255,.5))}
.tl{top:16px;left:16px;border-right:0;border-bottom:0;border-radius:10px 0 0 0}
.tr{top:16px;right:16px;border-left:0;border-bottom:0;border-radius:0 10px 0 0}
.bl{bottom:16px;left:16px;border-right:0;border-top:0;border-radius:0 0 0 10px}
.br{bottom:16px;right:16px;border-left:0;border-top:0;border-radius:0 0 10px 0}
.panel{position:fixed;background:rgba(10,34,46,.28);
 -webkit-backdrop-filter:blur(13px) saturate(140%);backdrop-filter:blur(13px) saturate(140%);
 border:1px solid rgba(56,224,255,.28);border-radius:15px;
 box-shadow:0 0 22px rgba(56,224,255,.12),inset 0 0 20px rgba(56,224,255,.06);
 color:#bdeeff;letter-spacing:1.5px;pointer-events:none}
.topbar{top:22px;left:16px;right:16px;display:flex;align-items:center;justify-content:space-between;gap:10px;padding:10px 15px}
.brand{display:flex;align-items:center;gap:11px;min-width:0}
.brand .hx{font-size:21px;color:#4fe6ff;filter:drop-shadow(0 0 10px rgba(79,230,255,.9));animation:spin 7s linear infinite}
@keyframes spin{to{transform:rotate(360deg)}}
.brand .t{font-size:16px;color:#e6fbff;letter-spacing:3px;text-shadow:0 0 12px rgba(79,230,255,.6)}
.brand .sub{font-size:9px;color:#6fc9e0;letter-spacing:2.5px;margin-top:3px;opacity:.85;white-space:nowrap}
.clk{display:flex;align-items:center;gap:8px;font-size:13px;letter-spacing:1.5px;color:#bdeeff;white-space:nowrap}
.clk .dot{width:8px;height:8px;border-radius:50%;background:#4fe6ff;box-shadow:0 0 10px #4fe6ff;animation:pulse 1.6s ease-in-out infinite}
@keyframes pulse{0%,100%{opacity:1;transform:scale(1)}50%{opacity:.35;transform:scale(.7)}}
.dock{left:50%;transform:translateX(-50%);bottom:28px;max-width:92vw;padding:12px 18px;text-align:center}
.dock .hd{font-size:11px;color:#8fd9ef;letter-spacing:2.5px;margin-bottom:9px;white-space:nowrap}
.dock .hd b{color:#eafcff;text-shadow:0 0 10px rgba(79,230,255,.7)}
.chips{display:flex;gap:8px;justify-content:center;flex-wrap:wrap}
.chip{display:flex;align-items:center;gap:6px;font-size:11px;color:#ffd7d7;letter-spacing:1px;
 background:rgba(255,70,70,.10);border:1px solid rgba(255,70,70,.32);border-radius:9px;padding:5px 9px;white-space:nowrap}
.chip b{color:#fff;text-shadow:0 0 8px rgba(255,90,90,.7)}
.chip i{opacity:.72;font-style:normal;font-size:10px}
.chip .cd{width:7px;height:7px;border-radius:50%;background:#ff5a5a;box-shadow:0 0 8px #ff5a5a}
.chip.idle{opacity:.62;color:#ffe0b0;background:rgba(244,182,60,.09);border-color:rgba(244,182,60,.3)}
.chip.idle .cd{background:#f4b63c;box-shadow:0 0 7px #f4b63c}
.chip.idle b{color:#ffd98a;text-shadow:0 0 8px rgba(244,182,60,.6)}
.updbtn{margin-top:10px;padding:6px 14px;border-radius:9px;pointer-events:auto;font-family:inherit;
 background:rgba(56,224,255,.08);border:1px solid rgba(56,224,255,.28);color:#9fe8ff;font-size:11px;letter-spacing:2px;cursor:pointer}
.updbtn:active{background:rgba(56,224,255,.2)}
.alertbox{position:fixed;inset:0;pointer-events:none;z-index:5}
.alertbox.on{animation:alarm .7s ease-in-out infinite}
@keyframes alarm{0%,100%{box-shadow:inset 0 0 70px 6px rgba(255,30,30,.35)}50%{box-shadow:inset 0 0 130px 18px rgba(255,30,30,.72)}}
.abar{position:fixed;top:132px;left:50%;transform:translateX(-50%);padding:8px 18px;border-radius:12px;white-space:nowrap;
 background:rgba(120,10,10,.5);-webkit-backdrop-filter:blur(10px);backdrop-filter:blur(10px);
 border:1px solid rgba(255,70,70,.6);color:#ffd7d7;letter-spacing:3px;font-size:13px;display:none;z-index:6;
 box-shadow:0 0 24px rgba(255,40,40,.4);text-shadow:0 0 10px rgba(255,80,80,.8);pointer-events:none}
.abar.on{display:block;animation:apulse .7s ease-in-out infinite}
@keyframes apulse{0%,100%{opacity:1}50%{opacity:.5}}
.actl{display:inline-flex;align-items:center;gap:8px;margin:0 auto 9px;padding:6px 11px;font-size:12px;pointer-events:auto;
 background:rgba(56,224,255,.08);border:1px solid rgba(56,224,255,.3);border-radius:10px;color:#bdeeff;letter-spacing:1px}
.actl button{width:28px;height:28px;border-radius:7px;border:1px solid rgba(56,224,255,.4);
 background:rgba(56,224,255,.12);color:#cdefff;font-size:17px;line-height:1;cursor:pointer}
.actl b{color:#eafcff;min-width:54px;text-align:center}
</style></head>
<body>
<div class="bg"></div>
<canvas id="c"></canvas>
<div class="ov scan"></div><div class="ov vig"></div>
<div class="brk tl"></div><div class="brk tr"></div><div class="brk bl"></div><div class="brk br"></div>
<div class="panel topbar">
 <div class="brand"><div class="hx">&#9670;</div><div><div class="t">PI RADAR</div><div class="sub">HOLOGRAPHIC TRACKING</div></div></div>
 <div class="clk"><span class="dot"></span><span id="clk">--:--:--</span></div></div>
<div class="panel dock"><div class="hd"><b id="cnt">0</b> TRACKING &middot; 120&deg; FOV &middot; 8M</div>
 <div class="actl"><button id="am">&minus;</button><b>ALERT &lt; <span id="ar">1.5</span>m</b><button id="ap">+</button></div>
 <div id="list" class="chips"></div>
 <button id="upd" class="updbtn">&#8635; update</button></div>
<div class="alertbox" id="alert"></div>
<div class="abar" id="abar">&#9888; PROXIMITY ALERT</div>
<script>
const RANGE=__RANGE__,FOV=60,CY='56,224,255';
const cv=document.getElementById('c'),x=cv.getContext('2d'),D=Math.PI/180;
let W,H,P=Math.min(devicePixelRatio||1,2),AX,AY,Rpx,SC;
function rs(){W=cv.width=innerWidth*P;H=cv.height=innerHeight*P;AX=W/2;AY=H*0.58;Rpx=Math.min(W*0.55,H*0.62);SC=Rpx/RANGE;}
addEventListener('resize',rs);rs();
let T=[];
let ALERT_R=1.5;try{const v=localStorage.getItem('alertR');if(v)ALERT_R=parseFloat(v);}catch(e){}
document.getElementById('ar').textContent=ALERT_R.toFixed(1);
function setAR(d){ALERT_R=Math.max(0.5,Math.min(8,Math.round((ALERT_R+d)*2)/2));document.getElementById('ar').textContent=ALERT_R.toFixed(1);try{localStorage.setItem('alertR',ALERT_R);}catch(e){}}
document.getElementById('am').onclick=function(){setAR(-0.5);};
document.getElementById('ap').onclick=function(){setAR(0.5);};
var _ub=document.getElementById('upd');
_ub.onclick=async function(){
 var o=_ub.textContent;_ub.textContent='updating...';_ub.disabled=true;
 try{var r=await(await fetch('/update')).json();
  if(r.ok&&!/up to date/i.test(r.msg)){_ub.textContent='\u2713 updated';setTimeout(function(){location.reload(true);},3500);}
  else if(r.ok){_ub.textContent='up to date';setTimeout(function(){_ub.textContent=o;_ub.disabled=false;},2000);}
  else{_ub.textContent='\u2717 failed';setTimeout(function(){_ub.textContent=o;_ub.disabled=false;},2500);}
 }catch(e){_ub.textContent='\u2717';setTimeout(function(){_ub.textContent=o;_ub.disabled=false;},2500);}
};
function renderList(){
 const arr=[...T].sort((a,b)=>Math.hypot(a.x,a.y)-Math.hypot(b.x,b.y));
 document.getElementById('list').innerHTML=arr.map(function(t){
  const d=(Math.hypot(t.x,t.y)/1000).toFixed(1);
  const sp=(Math.hypot(t.vx,t.vy)/1000).toFixed(1);
  const st=t.static?'IDLE':sp+' m/s';
  return '<div class="chip'+(t.static?' idle':'')+'"><span class="cd"></span>#'+t.id+' <b>'+d+'m</b> <i>'+st+'</i></div>';
 }).join('');
 document.getElementById('cnt').textContent=arr.filter(function(t){return !t.static}).length;
}
async function poll(){try{T=await(await fetch('/data')).json();renderList();}catch(e){}setTimeout(poll,60)}poll();
function proj(wx,wy){return [AX+wx*SC, AY-wy*SC];}
function pol(b,r){return [AX+Math.sin(b*D)*r, AY-Math.cos(b*D)*r];}
function grid(){
 for(let m=1;m*1000<=RANGE;m++){const r=m*1000*SC;
  x.beginPath();for(let b=-FOV;b<=FOV;b+=4){const q=pol(b,r);b===-FOV?x.moveTo(q[0],q[1]):x.lineTo(q[0],q[1]);}
  x.strokeStyle='rgba('+CY+',0.10)';x.lineWidth=P;x.stroke();
  const l=pol(0,r);x.fillStyle='rgba('+CY+',0.28)';x.font=(10*P)+'px monospace';x.fillText(m+'m',l[0]+5*P,l[1]+13*P);}
 for(const b of [-60,-30,0,30,60]){const q=pol(b,Rpx);
  x.beginPath();x.moveTo(AX,AY);x.lineTo(q[0],q[1]);
  x.strokeStyle=b===0?'rgba('+CY+',0.16)':'rgba('+CY+',0.07)';x.lineWidth=P;x.stroke();}
 x.beginPath();for(let b=-FOV;b<=FOV;b+=2){const q=pol(b,Rpx);b===-FOV?x.moveTo(q[0],q[1]):x.lineTo(q[0],q[1]);}
 x.strokeStyle='rgba('+CY+',0.34)';x.lineWidth=1.6*P;x.shadowColor='rgba('+CY+',0.6)';x.shadowBlur=10*P;x.stroke();x.shadowBlur=0;
 [-60,60].forEach(function(b){const q=pol(b,Rpx);x.beginPath();x.moveTo(AX,AY);x.lineTo(q[0],q[1]);x.strokeStyle='rgba('+CY+',0.3)';x.lineWidth=1.3*P;x.stroke();});
}
function draw(){
 x.fillStyle='rgba(2,8,12,0.22)';x.fillRect(0,0,W,H);
 grid();
 const ar=ALERT_R*1000*SC;
 x.beginPath();x.moveTo(AX,AY);
 for(let b=-FOV;b<=FOV;b+=4){const q=pol(b,ar);x.lineTo(q[0],q[1]);}
 x.closePath();
 x.fillStyle='rgba(255,45,45,0.09)';x.fill();
 x.strokeStyle='rgba(255,80,80,0.4)';x.lineWidth=1.2*P;x.stroke();
 const t=performance.now()/1000;
 const sweep=FOV*Math.sin(t*0.8);
 const vel=Math.cos(t*0.8),tr=vel>=0?-1:1;
 for(let i=16;i>=1;i--){const b=sweep+tr*i*1.4;if(Math.abs(b)>FOV)continue;const q=pol(b,Rpx);
  x.beginPath();x.moveTo(AX,AY);x.lineTo(q[0],q[1]);
  x.strokeStyle='rgba('+CY+','+(0.16*(1-i/17))+')';x.lineWidth=2*P;x.stroke();}
 const s=pol(sweep,Rpx);
 x.beginPath();x.moveTo(AX,AY);x.lineTo(s[0],s[1]);
 x.strokeStyle='rgba(200,250,255,0.85)';x.lineWidth=2*P;x.shadowColor='rgba('+CY+',1)';x.shadowBlur=14*P;x.stroke();x.shadowBlur=0;
 const now=performance.now();
 for(const c of T){
  const q=proj(c.x,c.y),sx=q[0],sy=q[1];
  const dist=Math.hypot(c.x,c.y)/1000;
  const spd=Math.hypot(c.vx,c.vy);
  const col=c.static?'244,182,60':'255,70,70';
  if(c.trail&&c.trail.length>1){
   for(let i=1;i<c.trail.length;i++){const a=proj(c.trail[i-1][0],c.trail[i-1][1]),b=proj(c.trail[i][0],c.trail[i][1]);
    x.beginPath();x.moveTo(a[0],a[1]);x.lineTo(b[0],b[1]);
    x.strokeStyle='rgba('+col+','+(0.33*i/c.trail.length)+')';x.lineWidth=2*P;x.stroke();}
  }
  let bear=Math.atan2(c.x,c.y)/D;
  const dif=Math.abs(bear-sweep);const lit=Math.max(0,1-dif/38);
  const base=c.static?0.45:1;
  const ping=(now/1300)%1;
  x.beginPath();x.arc(sx,sy,(7+ping*24)*P,0,2*Math.PI);
  x.strokeStyle='rgba('+col+','+(0.4*base*(1-ping))+')';x.lineWidth=2*P;x.stroke();
  if(spd>180&&!c.static){
   const L=Math.min(46,spd/22)*P,nx=c.vx/spd,ny=c.vy/spd,ex=sx+nx*L,ey=sy-ny*L;
   x.beginPath();x.moveTo(sx,sy);x.lineTo(ex,ey);
   x.strokeStyle='rgba(255,220,220,0.9)';x.lineWidth=2*P;x.stroke();
   const ah=5*P,aa=Math.atan2(-ny,nx);
   x.beginPath();x.moveTo(ex,ey);
   x.lineTo(ex-ah*Math.cos(aa-0.4),ey-ah*Math.sin(aa-0.4));
   x.moveTo(ex,ey);x.lineTo(ex-ah*Math.cos(aa+0.4),ey-ah*Math.sin(aa+0.4));
   x.strokeStyle='rgba(255,220,220,0.9)';x.stroke();
  }
  x.beginPath();x.arc(sx,sy,(5+lit*2)*P,0,2*Math.PI);
  x.fillStyle='rgba('+col+','+base+')';x.shadowColor='rgba('+col+',1)';x.shadowBlur=(12+lit*22)*P*base;x.fill();x.shadowBlur=0;
  x.beginPath();x.arc(sx,sy,2*P,0,2*Math.PI);x.fillStyle='rgba(255,255,255,'+base+')';x.fill();
  x.fillStyle='rgba('+col+','+(0.65+0.35*lit)*base+')';x.font=(11*P)+'px monospace';
  x.fillText((c.static?dist.toFixed(1)+'m':'#'+c.id+' '+dist.toFixed(1)+'m'),sx+10*P,sy+4*P);
 }
 x.beginPath();x.moveTo(AX,AY-3*P);x.lineTo(AX-7*P,AY+9*P);x.lineTo(AX+7*P,AY+9*P);x.closePath();
 x.fillStyle='#8af2ff';x.shadowColor='rgba('+CY+',1)';x.shadowBlur=13*P;x.fill();x.shadowBlur=0;
 let breach=false;
 for(const c of T){if(!c.static && Math.hypot(c.x,c.y)/1000<=ALERT_R){breach=true;break;}}
 document.getElementById('alert').classList.toggle('on',breach);
 document.getElementById('abar').classList.toggle('on',breach);
 requestAnimationFrame(draw);
}
draw();
setInterval(function(){document.getElementById('clk').textContent=new Date().toLocaleTimeString();},500);
</script></body></html>"""

class Hd(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def do_GET(self):
        if self.path.startswith("/data"):
            body = json.dumps(engine.get()).encode(); ct = "application/json"
        elif self.path.startswith("/update"):
            import os, subprocess
            repo = os.path.dirname(os.path.abspath(__file__))
            try:
                r = subprocess.run(["git", "-C", repo, "pull", "--ff-only"],
                                   capture_output=True, text=True, timeout=30)
                msg = (r.stdout + r.stderr).strip()
                ok = r.returncode == 0
                if ok and "Already up to date" not in msg:
                    subprocess.Popen("sleep 1 && sudo systemctl restart radar.service", shell=True)
                body = json.dumps({"ok": ok, "msg": msg}).encode()
            except Exception as e:
                body = json.dumps({"ok": False, "msg": str(e)}).encode()
            ct = "application/json"
        elif self.path.startswith("/manifest.json"):
            body = MANIFEST.encode(); ct = "application/manifest+json"
        else:
            body = PAGE.replace("__RANGE__", str(RANGE)).encode(); ct = "text/html;charset=utf-8"
        self.send_response(200)
        self.send_header("Content-Type", ct)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
        self.end_headers()
        self.wfile.write(body)

def main():
    global engine
    ap = argparse.ArgumentParser()
    ap.add_argument("--demo", action="store_true")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--http", type=int, default=8000)
    ap.add_argument("--zone", default=None,
                    help="hardware zone filter: 'off' to clear, or 'x1,y1,x2,y2' mm (e.g. -3000,200,3000,6000)")
    a = ap.parse_args()
    zone = None
    if a.zone is not None:
        if a.zone.strip().lower() == "off":
            zone = []
        else:
            nums = [int(v) for v in a.zone.replace(" ", "").split(",")]
            zone = [tuple(nums[i:i+4]) for i in range(0, len(nums), 4)]
    reader = Demo() if a.demo else LD2450(a.port, zone=zone)
    engine = Engine(reader)
    srv = ThreadingHTTPServer(("0.0.0.0", a.http), Hd)
    print("Radar running. Open http://<pi-ip>:%d on your phone. Ctrl+C to stop." % a.http)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        engine.close()

if __name__ == "__main__":
    main()
