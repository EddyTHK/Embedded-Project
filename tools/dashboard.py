#!/usr/bin/env python3
"""Live browser dashboard for the CSC12 car over MQTT.

    python tools/dashboard.py --broker 10.82.144.22
    then open http://localhost:8080

Subscribes to robot/telemetry + robot/status, decodes the binary frames with
telem_decode.py (same folder), and serves one self-contained page that shows
mission/nav state, speeds, obstacle range, IR sensors, faults, link health,
delivery % and a state-change log. Buttons publish the same robot/cmd frames
as `telem_decode.py --cmd`. Needs only paho-mqtt (any version).
"""
import argparse
import json
import os
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from telem_decode import REMOTE_CMD, Unwrapper, decode, encode_command  # noqa: E402

HISTORY_S = 30
MOVEMENTS = ("Left", "Right", "Straight", "U-turn")


def valid_mapping(letters):
    return len(letters) == 4 and len(set(letters)) == 4 and all("A" <= c <= "Z" for c in letters)

lock = threading.Lock()
state = {
    "broker": "", "broker_ok": False, "telem": None, "hb": None,
    "t_telem": 0.0, "t_hb": 0.0, "received": 0, "dropped": 0,
    "rate_hz": 0.0, "events": [], "hist": [], "cmd_seq": 0, "last_cmd": "",
    "map_requested": "", "map_applied": "",
}
_rate_win = deque()
_unwrap = Unwrapper()
_prev = {"mission": None, "nav": None, "faults": None}
_client = None


# CR1: the mapping travels as 3 bytes, four 5-bit letter codes (A=1..Z=26)
# for left, right, straight, U-turn, MSB first, then 4 zero bits.
def pack_mapping(letters):
    bits = 0
    for ch in letters:
        bits = (bits << 5) | (ord(ch) - ord("A") + 1)
    return (bits << 4).to_bytes(3, "big")


def unpack_mapping(payload):
    """Status frame -> letters, "" for unconfigured, None if malformed."""
    if len(payload) != 3:
        return None
    bits = int.from_bytes(payload, "big")
    if bits == 0:
        return ""
    if bits & 0xF:
        return None
    codes = [(bits >> (19 - 5 * i)) & 0x1F for i in range(4)]
    if not all(1 <= c <= 26 for c in codes):
        return None
    letters = "".join(chr(ord("A") - 1 + c) for c in codes)
    return letters if valid_mapping(letters) else None


def _event(text):
    state["events"].insert(0, [time.strftime("%H:%M:%S"), text])
    del state["events"][60:]


def on_message(_c, _u, msg):
    if msg.topic == "robot/barcode/map/status":
        letters = unpack_mapping(msg.payload)
        if letters is None:
            return
        with lock:
            state["map_applied"] = letters
            _event("Car applied mapping: " + (", ".join(f"{c}={m}" for c, m in zip(letters, MOVEMENTS))
                   if letters else "unconfigured"))
        return
    try:
        d = decode(msg.payload)
    except ValueError as e:
        with lock:
            _event(f"undecodable frame on {msg.topic}: {e}")
        return
    now = time.time()
    with lock:
        if d["type"] == "telemetry":
            last = state["telem"]
            if last is not None and d["time_ms"] + 1000 < last["time_ms"]:
                _reset_locked()                      # car rebooted: seq restarts
                _event("car restarted - delivery counter reset")
            d = _unwrap.feed(d)
            state["telem"], state["t_telem"] = d, now
            state["received"], state["dropped"] = _unwrap.received, _unwrap.dropped
            _rate_win.append(now)
            while _rate_win and now - _rate_win[0] > 2.0:
                _rate_win.popleft()
            state["rate_hz"] = len(_rate_win) / 2.0
            state["hist"].append([now, d["speed_l_mm_s"], d["speed_r_mm_s"],
                                  d["obstacle_cm"]])
            while state["hist"] and now - state["hist"][0][0] > HISTORY_S:
                state["hist"].pop(0)
            for k in ("mission", "nav"):
                if d[k] != _prev[k]:
                    if _prev[k] is not None:
                        _event(f"{k}: {_prev[k]} -> {d[k]}")
                    _prev[k] = d[k]
            if d["faults"] != _prev["faults"]:
                if _prev["faults"] is not None:
                    _event("faults: " + ", ".join(d["fault_names"]))
                _prev["faults"] = d["faults"]
        elif d["type"] == "heartbeat":
            state["hb"], state["t_hb"] = d, now


def on_connect(_c, _u, _f, rc, *_):
    with lock:
        state["broker_ok"] = (rc == 0)
        _event(f"laptop connected to broker (rc={rc})")
    _c.subscribe([("robot/telemetry", 0), ("robot/status", 0), ("robot/barcode/map/status", 1)])


def on_disconnect(_c, _u, *a):
    with lock:
        state["broker_ok"] = False
        state["map_applied"] = ""
        _event("laptop lost the broker - retrying")


def make_client(broker, port):
    import paho.mqtt.client as mqtt
    try:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1)  # paho >= 2
    except AttributeError:
        c = mqtt.Client()                                  # paho 1.x
    c.on_message, c.on_connect, c.on_disconnect = on_message, on_connect, on_disconnect
    c.reconnect_delay_set(1, 5)
    c.connect_async(broker, port, keepalive=10)
    c.loop_start()
    return c


def send_cmd(name):
    with lock:
        state["cmd_seq"] = (state["cmd_seq"] + 1) & 0xFF
        seq = state["cmd_seq"]
    info = _client.publish("robot/cmd", encode_command(name, seq), qos=0)
    with lock:
        ok = info.rc == 0
        state["last_cmd"] = f"{name} (seq {seq})" + ("" if ok else " FAILED")
        _event(f"sent {name} (seq {seq})" + ("" if ok else f" - publish rc={info.rc}"))
    return ok


def send_mapping(letters):
    if not valid_mapping(letters):
        raise ValueError("mapping needs four distinct uppercase A-Z letters")
    info = _client.publish("robot/barcode/map", pack_mapping(letters), qos=1, retain=False)
    with lock:
        ok = info.rc == 0
        if ok:
            state["map_requested"] = letters
        _event("Mapping " + letters + (" published; waiting for car confirmation" if ok else " FAILED"))
    return ok


def snapshot():
    now = time.time()
    with lock:
        tot = state["received"] + state["dropped"]
        return {
            "broker": state["broker"], "broker_ok": state["broker_ok"],
            "telem": state["telem"], "hb": state["hb"],
            "telem_age": (now - state["t_telem"]) if state["t_telem"] else None,
            "hb_age": (now - state["t_hb"]) if state["t_hb"] else None,
            "received": state["received"], "dropped": state["dropped"],
            "delivery": (100.0 * state["received"] / tot) if tot else None,
            "rate_hz": state["rate_hz"] if state["t_telem"] and now - state["t_telem"] < 2 else 0.0,
            "events": state["events"][:25], "last_cmd": state["last_cmd"],
            "map_requested": state["map_requested"], "map_applied": state["map_applied"],
            "hist": [[round(h[0] - now, 2), h[1], h[2], h[3]] for h in state["hist"]],
        }


def _reset_locked():
    global _unwrap
    _unwrap = Unwrapper()
    state["received"] = state["dropped"] = 0
    state["hist"].clear()


def reset_stats():
    with lock:
        _reset_locked()
        _event("delivery counter reset")


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype):
        b = body.encode() if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        p = urlparse(self.path).path
        if p == "/":
            self._send(200, PAGE, "text/html; charset=utf-8")
        elif p == "/state":
            self._send(200, json.dumps(snapshot()), "application/json")
        else:
            self._send(404, "not found", "text/plain")

    def do_POST(self):
        u = urlparse(self.path)
        if u.path == "/mapping":
            letters = parse_qs(u.query).get("c", [""])[0]
            if not valid_mapping(letters):
                return self._send(400, "use four distinct A-Z letters in left/right/straight/U-turn order", "text/plain")
            ok = send_mapping(letters)
            return self._send(200 if ok else 503, json.dumps({"ok": ok}), "application/json")
        if u.path == "/cmd":
            name = parse_qs(u.query).get("c", [""])[0]
            if name not in REMOTE_CMD[1:]:
                return self._send(400, "unknown command", "text/plain")
            ok = send_cmd(name)
            return self._send(200 if ok else 503, json.dumps({"ok": ok}), "application/json")
        if u.path == "/reset":
            reset_stats()
            return self._send(200, "{}", "application/json")
        self._send(404, "not found", "text/plain")


PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>CSC12 Car Dashboard</title>
<style>
:root{--bg:#f4f5f7;--card:#fff;--ink:#1c2230;--mute:#6b7385;--line:#e2e5eb;
--ok:#1f9d55;--warn:#c98500;--bad:#d64545;--acc:#2f6fde;--l:#2f6fde;--r:#e0703a;--o:#7a52cc}
@media (prefers-color-scheme:dark){:root{--bg:#12151b;--card:#1b1f27;--ink:#e6e9ef;--mute:#9aa3b5;
--line:#2a303b;--acc:#6b9cff;--l:#6b9cff;--r:#ff9a62;--o:#b38cff}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);
font:14px/1.4 system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
header{display:flex;flex-wrap:wrap;gap:12px;align-items:center;justify-content:space-between;
padding:14px 16px;border-bottom:1px solid var(--line);background:var(--card)}
h1{font-size:17px;margin:0}.pill{display:inline-flex;gap:6px;align-items:center;padding:3px 10px;
border-radius:99px;border:1px solid var(--line);font-size:12.5px;color:var(--mute)}
.dot{width:9px;height:9px;border-radius:50%;background:var(--mute)}
main{padding:16px;display:grid;gap:14px;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));max-width:1280px;margin:auto}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px}
.card h2{font-size:12px;letter-spacing:.06em;text-transform:uppercase;color:var(--mute);margin:0 0 10px}
.big{font-size:24px;font-weight:650}.row{display:flex;justify-content:space-between;padding:4px 0;
border-bottom:1px dashed var(--line)}.row:last-child{border:0}.k{color:var(--mute)}
.v{font-variant-numeric:tabular-nums;font-weight:600}.wide{grid-column:1/-1}
.btns{display:flex;flex-wrap:wrap;gap:8px}button{font:inherit;font-weight:600;padding:10px 14px;
border-radius:8px;border:1px solid var(--line);background:var(--bg);color:var(--ink);cursor:pointer;flex:1;min-width:110px}
button:hover{border-color:var(--acc)}button.stop{background:var(--bad);color:#fff;border-color:var(--bad)}
button.go{background:var(--ok);color:#fff;border-color:var(--ok)}
.ir{display:flex;gap:10px}.irb{flex:1;text-align:center;padding:10px 0;border-radius:8px;
border:1px solid var(--line);font-weight:600}.irb.on{background:var(--ink);color:var(--bg)}
canvas{width:100%;height:190px;display:block}.legend{display:flex;gap:14px;font-size:12px;color:var(--mute);margin-top:6px}
.sw{display:inline-block;width:12px;height:3px;margin-right:5px;vertical-align:middle}
.log{max-height:230px;overflow:auto;font:12.5px/1.5 ui-monospace,Consolas,monospace}
.log div{padding:2px 0;border-bottom:1px solid var(--line)}.log span{color:var(--mute);margin-right:8px}
.faults span{display:inline-block;margin:2px 4px 2px 0;padding:2px 8px;border-radius:6px;font-size:12px;font-weight:600}
.fok{background:color-mix(in srgb,var(--ok) 15%,transparent);color:var(--ok)}
.fbad{background:color-mix(in srgb,var(--bad) 15%,transparent);color:var(--bad)}
#stale{display:none;background:var(--bad);color:#fff;text-align:center;padding:8px;font-weight:600}
.bar{height:8px;border-radius:4px;background:var(--line);overflow:hidden;margin-top:8px}
.bar i{display:block;height:100%;background:var(--o)}
</style></head><body>
<div id="stale">No telemetry from the car for <b id="staleS"></b> s - check the car is powered and on Wi-Fi</div>
<header><h1>CSC12 Car - live MQTT dashboard</h1>
<div style="display:flex;gap:8px;flex-wrap:wrap">
<span class="pill"><span class="dot" id="dBroker"></span>broker <b id="broker"></b></span>
<span class="pill"><span class="dot" id="dCar"></span>car <b id="carLink">waiting</b></span>
<span class="pill"><b id="rate">0</b>&nbsp;Hz</span></div></header>
<main>
<section class="card"><h2>Mission</h2><div class="big" id="mission">-</div>
<div class="row"><span class="k">Navigation</span><span class="v" id="nav">-</span></div>
<div class="row"><span class="k">Terrain</span><span class="v" id="terrain">-</span></div>
<div class="row"><span class="k">Last nav command</span><span class="v" id="navcmd">-</span></div>
<div class="row"><span class="k">Barcode</span><span class="v" id="barcode">-</span></div></section>

<section class="card"><h2>Motion</h2>
<div class="row"><span class="k">Speed L / R (mm/s)</span><span class="v" id="speed">-</span></div>
<div class="row"><span class="k">Encoders L / R</span><span class="v" id="enc">-</span></div>
<div class="row"><span class="k">Distance</span><span class="v" id="dist">-</span></div>
<div class="row"><span class="k">Hump peak</span><span class="v" id="hump">-</span></div></section>

<section class="card"><h2>Sensors</h2>
<div class="row"><span class="k">Obstacle (ultrasonic)</span><span class="v" id="obst">-</span></div>
<div class="bar"><i id="obstBar" style="width:0"></i></div>
<div style="margin-top:12px" class="k">IR sensors</div>
<div class="ir" style="margin-top:6px"><div class="irb" id="ir0">bit0</div><div class="irb" id="ir1">bit1</div><div class="irb" id="ir2">bit2</div></div>
<div style="margin-top:12px" class="k">Faults</div><div class="faults" id="faults"></div></section>

<section class="card"><h2>Link health</h2>
<div class="row"><span class="k">Delivery</span><span class="v" id="deliv">-</span></div>
<div class="row"><span class="k">Frames received / lost</span><span class="v" id="frames">-</span></div>
<div class="row"><span class="k">Car uptime</span><span class="v" id="uptime">-</span></div>
<div class="row"><span class="k">Car comms state</span><span class="v" id="comms">-</span></div>
<div class="row"><span class="k">Heartbeat age</span><span class="v" id="hbage">-</span></div>
<div style="margin-top:10px"><button onclick="post('/reset')">Reset delivery counter</button></div></section>

<section class="card wide"><h2>Remote commands</h2><div class="btns">
<button class="go" onclick="cmd('START_RUN')">Start run</button>
<button onclick="cmd('PAUSE')">Pause</button><button onclick="cmd('RESUME')">Resume</button>
<button class="stop" onclick="cmd('EMERGENCY_STOP')">EMERGENCY STOP</button>
<button onclick="cmd('CLEAR_FAULT')">Clear fault</button></div>
<h2 style="margin-top:16px">Configure barcode movements</h2>
<form onsubmit="sendMapping(event)"><div class="btns">
<label>Left <input id="map0" aria-label="Left barcode" maxlength="1" pattern="[A-Z]" size="2" required></label>
<label>Right <input id="map1" aria-label="Right barcode" maxlength="1" pattern="[A-Z]" size="2" required></label>
<label>Straight <input id="map2" aria-label="Straight barcode" maxlength="1" pattern="[A-Z]" size="2" required></label>
<label>U-turn <input id="map3" aria-label="U-turn barcode" maxlength="1" pattern="[A-Z]" size="2" required></label>
<button type="submit">Apply mapping via MQTT</button></div></form>
<div class="k" style="margin-top:8px" id="mapstatus">Car mapping: awaiting confirmation</div>
<div class="k" id="mapfeedback" role="status"></div>
<div class="k" style="margin-top:8px">Configure the instructor's four letters and wait for car confirmation before starting.
Unassigned letters cause no turn.
The Barcode display shows the physical sensor.</div>
<div class="k" style="margin-top:8px">Last sent: <b id="lastcmd">-</b> &nbsp; (keyboard: Space = E-stop)</div></section>

<section class="card wide"><h2>Last 30 s</h2><canvas id="chart"></canvas>
<div class="legend"><span><i class="sw" style="background:var(--l)"></i>speed L (mm/s)</span>
<span><i class="sw" style="background:var(--r)"></i>speed R (mm/s)</span>
<span><i class="sw" style="background:var(--o)"></i>obstacle (cm, right axis)</span></div></section>

<section class="card wide"><h2>Event log</h2><div class="log" id="log"></div></section>
</main>
<script>
const $=id=>document.getElementById(id);
/* Firmware counts 1400 encoder counts per wheel turn; the wheels really give
   ~2500, so its 'mm' are ~1.79x real (500 'mm' drove 27.5 cm). */
const ENC_REAL=1400/2500;
const css=n=>getComputedStyle(document.documentElement).getPropertyValue(n).trim();
function setDot(id,c){$(id).style.background=css(c)}
async function post(u){try{await fetch(u,{method:'POST'})}catch(e){}}
function cmd(c){post('/cmd?c='+c)}
async function sendMapping(e){
e.preventDefault();const c=[0,1,2,3].map(i=>$('map'+i).value).join('');
if(!/^[A-Z]{4}$/.test(c)||new Set(c).size!==4){$('mapfeedback').textContent='Choose four distinct uppercase letters A-Z.';return;}
try{const r=await fetch('/mapping?c='+encodeURIComponent(c),{method:'POST'});
$('mapfeedback').textContent=r.ok?'Published; waiting for the car to confirm.':'Mapping publish failed. Check the broker connection.';}
catch(err){$('mapfeedback').textContent='Cannot reach dashboard server.';}}
document.addEventListener('keydown',e=>{if(e.code==='Space'&&e.target.tagName!=='BUTTON'){e.preventDefault();cmd('EMERGENCY_STOP')}});
function fmtMs(ms){const s=Math.floor(ms/1000);return Math.floor(s/60)+'m '+(s%60)+'s'}
function draw(h){const c=$('chart'),dpr=devicePixelRatio||1,W=c.clientWidth,H=c.clientHeight;
c.width=W*dpr;c.height=H*dpr;const g=c.getContext('2d');g.scale(dpr,dpr);g.clearRect(0,0,W,H);
const pl=40,pr=48,top=10,bot=24,ph=H-top-bot,x=t=>pl+(W-pl-pr)*(t+30)/30;let m=100;h.forEach(p=>{m=Math.max(m,Math.abs(p[1]),Math.abs(p[2]))});
m=Math.ceil(m/100)*100;const y=v=>top+ph/2-(ph/2)*v/m,yo=v=>top+ph-ph*Math.min(v,150)/150;
g.strokeStyle=css('--line');g.fillStyle=css('--mute');g.font='11px system-ui';g.lineWidth=1;
[[m,y(m)],[0,y(0)],[-m,y(-m)]].forEach(([v,yy])=>{g.beginPath();g.moveTo(pl,yy);g.lineTo(W-pr,yy);g.stroke();g.fillText(v,2,yy+4)});
[0,75,150].forEach(v=>g.fillText(v+' cm',W-pr+6,yo(v)+4));
g.textAlign='center';[-30,-20,-10,0].forEach(t=>g.fillText(t?t+' s':'now',x(t),H-6));g.textAlign='start';
const line=(i,col,f)=>{g.strokeStyle=css(col);g.lineWidth=2;g.beginPath();let s=false;
h.forEach(p=>{if(p[i]==null){s=false;return}const X=x(p[0]),Y=f(p[i]);s?g.lineTo(X,Y):g.moveTo(X,Y);s=true});g.stroke()};
line(1,'--l',y);line(2,'--r',y);line(3,'--o',yo)}
async function tick(){let s;try{s=await (await fetch('/state')).json()}catch(e){$('broker').textContent='dashboard server stopped';setDot('dBroker','--bad');return}
$('broker').textContent=s.broker+(s.broker_ok?'':' (connecting)');setDot('dBroker',s.broker_ok?'--ok':'--bad');
const t=s.telem,age=s.telem_age;const live=age!=null&&age<1.5;
setDot('dCar',live?'--ok':(age==null?'--mute':'--bad'));$('carLink').textContent=age==null?'waiting':(live?'live':'silent');
$('stale').style.display=(age!=null&&age>=3)?'block':'none';if(age!=null)$('staleS').textContent=age.toFixed(0);
$('rate').textContent=s.rate_hz.toFixed(1);
if(t){$('mission').textContent=t.mission;$('mission').style.color=css({OPERATIONAL:'--ok',SAFE_STOP:'--bad',FAULT:'--bad',PAUSED:'--warn'}[t.mission]||'--ink');
$('nav').textContent=t.nav;$('terrain').textContent=t.terrain;$('navcmd').textContent=t.last_nav_cmd;
$('barcode').textContent=t.barcode_symbol?t.barcode_char:'none';
$('speed').textContent=t.speed_l_mm_s+' / '+t.speed_r_mm_s;$('enc').textContent=t.enc_l+' / '+t.enc_r;
$('dist').textContent=(t.distance_mm*ENC_REAL/10).toFixed(1)+' cm real ('+t.distance_mm+' car units)';$('hump').textContent=t.hump_peak_mm==null?'none':t.hump_peak_mm+' mm';
$('obst').textContent=t.obstacle_cm==null?'no echo':t.obstacle_cm+' cm';
$('obstBar').style.width=t.obstacle_cm==null?'0':Math.max(2,100-Math.min(t.obstacle_cm,150)/1.5)+'%';
for(let i=0;i<3;i++)$('ir'+i).classList.toggle('on',!!(t.ir_raw>>i&1));
$('faults').innerHTML=t.fault_names.map(f=>`<span class="${f==='none'?'fok':'fbad'}">${f}</span>`).join('')}
$('deliv').textContent=s.delivery==null?'-':s.delivery.toFixed(2)+' %';
$('deliv').style.color=s.delivery==null?'':css(s.delivery>=95?'--ok':(s.delivery>=85?'--warn':'--bad'));
$('frames').textContent=s.received+' / '+s.dropped;
if(s.hb){$('uptime').textContent=fmtMs(s.hb.uptime_ms);$('comms').textContent=s.hb.comms;
$('hbage').textContent=s.hb_age.toFixed(1)+' s';$('hbage').style.color=css(s.hb_age<2.5?'--ok':'--bad')}
$('lastcmd').textContent=s.last_cmd||'-';
const applied=s.map_applied;
$('mapstatus').textContent=applied?'Car confirmed: '+[...applied].map((c,i)=>c+' = '+['Left','Right','Straight','U-turn'][i]).join(', '):'Car mapping: awaiting confirmation / unconfigured';
if(s.map_requested&&s.map_requested!==applied)$('mapstatus').textContent+='; requested '+s.map_requested+' is not confirmed';
$('log').innerHTML=s.events.map(e=>`<div><span>${e[0]}</span>${e[1]}</div>`).join('');
draw(s.hist)}
setInterval(tick,200);tick();
</script></body></html>"""


def main():
    global _client
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--broker", required=True, help="laptop IP running Mosquitto")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--http", type=int, default=8080, help="dashboard web port")
    a = ap.parse_args()
    state["broker"] = a.broker
    _client = make_client(a.broker, a.port)
    srv = ThreadingHTTPServer(("127.0.0.1", a.http), Handler)
    print(f"dashboard: open http://localhost:{a.http}  (broker {a.broker}:{a.port}) - Ctrl+C to stop")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        _client.loop_stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
