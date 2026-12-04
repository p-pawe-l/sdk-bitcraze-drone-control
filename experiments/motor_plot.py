"""Live plot of the four motors in a browser, served only on this computer.

Shows RPM. A drone that does not measure RPM reports zeros; then it shows the motor
power in percent instead, which is what the motors are told, not how fast they spin.
"""

import json
import threading
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from cflib.crazyflie.log import LogConfig

PORT = 8765
PERIOD_MS = 20
MAX_ROWS = 6000  # 2 minutes
FULL_POWER = 65535
RPM = [f"rpm.m{i}" for i in range(1, 5)]
POWER = [f"motor.m{i}" for i in range(1, 5)]

PAGE = """<!doctype html><meta charset=utf-8><title>Motors</title><style>
:root{--bg:#fff;--ink:#191919;--ink2:#666;--grid:#e7e7e7;--s1:#257de0;--s2:#f47230;--s3:#00b894;--s4:#f2a600}
@media(prefers-color-scheme:dark){:root{--bg:#191919;--ink:#efefef;--ink2:#9c9c9c;--grid:#303030;
--s1:#338ced;--s2:#e76624;--s3:#00a888;--s4:#d28e05}}
body{background:var(--bg);color:var(--ink);font:15px system-ui;max-width:960px;margin:20px auto;padding:0 12px}
h1{font-size:20px;margin:0}p{color:var(--ink2);margin:4px 0 12px}canvas{width:100%;height:380px;display:block}
.row{display:flex;gap:24px;flex-wrap:wrap}.row div{min-width:150px;color:var(--ink2)}
.row b{display:block;color:var(--ink);font-size:22px;font-variant-numeric:tabular-nums}
.row i{display:inline-block;width:14px;height:3px;margin:0 6px 4px 0}
</style><h1 id=title>Motors</h1><p id=note>Waiting for data...</p><div class=row id=now></div>
<canvas id=c></canvas><p id=tip>&nbsp;</p><script>
const names=['M1 front right','M2 back right','M3 back left','M4 front left'],WINDOW=10;
let rows=[],next=0,hover=null;const $=id=>document.getElementById(id),c=$('c');
const css=n=>getComputedStyle(document.documentElement).getPropertyValue(n).trim();
$('now').innerHTML=names.map((n,i)=>`<div><i style="background:var(--s${i+1})"></i>${n}<b id=v${i}>-</b></div>`).join('');
c.onpointermove=e=>{hover=e.offsetX;draw()};c.onpointerleave=()=>{hover=null;draw()};
function draw(){const w=c.clientWidth,h=c.clientHeight,k=devicePixelRatio||1;c.width=w*k;c.height=h*k;
const g=c.getContext('2d');g.scale(k,k);g.font='12px system-ui';if(!rows.length)return;
const rpm=rows.some(r=>r.slice(1,5).some(v=>v>0)),o=rpm?1:5,unit=rpm?'RPM':'% power';
$('title').textContent=rpm?'Motor speed, RPM':'Motor power, % (this drone reports no RPM)';
const end=Math.max(rows.at(-1)[0],WINDOW),start=end-WINDOW,vis=rows.filter(r=>r[0]>=start);
const top=Math.max(rpm?1000:10,...vis.flatMap(r=>r.slice(o,o+4)))*1.1,L=60,R=40,T=10,B=26;
const X=t=>L+(t-start)/WINDOW*(w-L-R),Y=v=>T+(1-v/top)*(h-T-B);
g.strokeStyle=css('--grid');g.fillStyle=css('--ink2');g.lineWidth=1;
for(let i=0;i<=4;i++){const v=top*i/4;g.beginPath();g.moveTo(L,Y(v));g.lineTo(w-R,Y(v));g.stroke();
g.textAlign='right';g.fillText(Math.round(v),L-8,Y(v)+4)}
g.textAlign='center';for(let t=Math.ceil(start/2)*2;t<=end;t+=2)g.fillText(t+' s',X(t),h-6);
g.lineWidth=2;g.lineJoin='round';for(let m=0;m<4;m++){g.strokeStyle=css('--s'+(m+1));g.beginPath();
vis.forEach((r,i)=>i?g.lineTo(X(r[0]),Y(r[o+m])):g.moveTo(X(r[0]),Y(r[o+m])));g.stroke();
$('v'+m).textContent=Math.round(rows.at(-1)[o+m])+' '+unit}
const ys=[0,1,2,3].map(m=>({m,y:Y(vis.at(-1)[o+m])})).sort((a,b)=>a.y-b.y);
for(let i=1;i<4;i++)ys[i].y=Math.max(ys[i].y,ys[i-1].y+14);
const over=Math.max(0,ys[3].y-(h-B));g.textAlign='left';ys.forEach(p=>g.fillText('M'+(p.m+1),w-R+8,p.y-over+4));
if(hover!==null){const r=vis.reduce((a,b)=>Math.abs(X(b[0])-hover)<Math.abs(X(a[0])-hover)?b:a);
g.strokeStyle=css('--ink2');g.lineWidth=1;g.beginPath();g.moveTo(X(r[0]),T);g.lineTo(X(r[0]),h-B);g.stroke();
$('tip').textContent=r[0].toFixed(2)+' s: '+[0,1,2,3].map(m=>'M'+(m+1)+' '+Math.round(r[o+m])).join(', ')+' '+unit}
else $('tip').textContent='\\u00a0'}
async function poll(){try{const d=await(await fetch('/data?after='+next)).json();next=d.next;
rows.push(...d.rows);if(rows.length>6000)rows=rows.slice(-6000);
$('note').textContent='Live, last 10 seconds. Keep the terminal active: the keys work only there.';
if(d.rows.length)draw()}catch(e){$('note').textContent='The program has ended. This is the last data.'}
setTimeout(poll,100)}poll();addEventListener('resize',draw);
</script>"""


class MotorPlot:
    """Collects motor data and serves the page."""

    page = PAGE  # a subclass may serve its own page

    def __init__(self) -> None:
        self._rows: deque[list[float]] = deque(maxlen=MAX_ROWS)
        self._count = 0
        self._first: int | None = None
        self._lock = threading.Lock()  # written by cflib's thread, read by the server's
        self._server: ThreadingHTTPServer | None = None

    def log_config(self) -> LogConfig:
        config = LogConfig(name="motors", period_in_ms=PERIOD_MS)
        for name in RPM + POWER:
            config.add_variable(name, "uint16_t")
        config.data_received_cb.add_callback(self.on_data)
        return config

    def on_data(self, timestamp: int, data: dict[str, float], _config: object = None) -> None:
        with self._lock:
            if self._first is None:
                self._first = timestamp
            power = [round(data[name] / FULL_POWER * 100, 1) for name in POWER]
            seconds = (timestamp - self._first) / 1000
            self._rows.append([seconds, *(data[name] for name in RPM), *power])
            self._count += 1

    def since(self, after: int) -> dict[str, object]:
        with self._lock:
            new = min(max(self._count - after, 0), len(self._rows))
            return {"next": self._count, "rows": list(self._rows)[len(self._rows) - new :]}

    def start(self) -> str:
        """Starts the server and returns the address to open."""
        plot = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self) -> None:
                url = urlparse(self.path)
                if url.path == "/data":
                    try:
                        after = int(parse_qs(url.query).get("after", ["0"])[0])
                    except ValueError:
                        after = 0
                    self._send(json.dumps(plot.since(after)), "application/json")
                elif url.path == "/":
                    self._send(plot.page, "text/html; charset=utf-8")
                else:
                    self.send_error(404)

            def _send(self, text: str, kind: str) -> None:
                body = text.encode()
                self.send_response(200)
                self.send_header("Content-Type", kind)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, format: str, *args: object) -> None:
                pass  # keep the terminal for the pilot

        try:
            self._server = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
        except OSError:  # the port is taken
            self._server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self._server.daemon_threads = True
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        return f"http://localhost:{self._server.server_address[1]}"
