"""Live top-down plot of where the drone is (x, y from its Kalman estimate), in a browser.

On its own it never arms the drone: carry it around by hand to check the Lighthouse
positioning. The cross is the reference point; Enter moves it to where the drone is now.

uv run python experiments/position_plot.py radio://0/80/2M

lighthouse_hover.py uses the same plot during its flights.
"""

import argparse
import math
import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from motor_plot import MotorPlot

POSITION_PERIOD_MS = 20
STATUS_PERIOD_MS = 100
POSITION_VARIABLES = [  # 6 floats: as much as one log packet holds
    "stateEstimate.x",
    "stateEstimate.y",
    "stateEstimate.z",
    "stabilizer.roll",
    "stabilizer.pitch",
    "stabilizer.yaw",
]
STATUS_VARIABLES = {
    "pm.vbat": "float",
    "lighthouse.bsActive": "uint16_t",  # one bit per base station seen recently
}
VARIANCE_VARIABLES = ["kalman.varPX", "kalman.varPY", "kalman.varPZ"]
RADIUS = 0.05  # m, the circle the drone should stay in
COLUMNS = [
    "time",  # s since the first packet
    "phase",
    "x",  # m
    "y",
    "z",
    "roll",  # deg
    "pitch",
    "yaw",
    "target_x",  # m, empty without a target
    "target_y",
    "target_z",
    "error_cm",  # distance from the target in x and y
    "stations",  # base stations seen
    "vbat",
]

PAGE = """<!doctype html><meta charset=utf-8><title>Position</title><style>
:root{--bg:#fff;--ink:#191919;--ink2:#666;--grid:#e7e7e7;--band:#2a7de018;--ok:#00b894;--bad:#e0453a;
--s1:#257de0;--s2:#f47230;--s3:#00b894}
@media(prefers-color-scheme:dark){:root{--bg:#191919;--ink:#efefef;--ink2:#9c9c9c;--grid:#303030;
--band:#338ced22;--ok:#00a888;--bad:#ef5b50;--s1:#338ced;--s2:#e76624;--s3:#00a888}}
body{background:var(--bg);color:var(--ink);font:15px system-ui;max-width:1100px;margin:20px auto;padding:0 12px}
h1{font-size:20px;margin:0}h2{font-size:16px;margin:16px 0 4px}p{color:var(--ink2);margin:4px 0 10px}
.wrap{display:flex;gap:24px;flex-wrap:wrap}.left{flex:1 1 520px;max-width:620px}.right{flex:1 1 380px}
#xy{width:100%;aspect-ratio:1;display:block}.right canvas{width:100%;height:200px;display:block}
.row{display:flex;gap:20px;flex-wrap:wrap;margin:8px 0}.row div{min-width:110px;color:var(--ink2)}
.row b{display:block;color:var(--ink);font-size:20px;font-variant-numeric:tabular-nums}
select{font:inherit;background:var(--bg);color:var(--ink);border:1px solid var(--grid);border-radius:4px;padding:2px 6px}
</style><h1>Position, seen from above</h1><p id=note>Waiting for data...</p>
<div class=row id=stats></div>
<div class=wrap><div class=left><p>x to the right, y up. The trail is the last
<select id=trail><option>5<option selected>10<option>30</select> s; view
<select id=zoom><option value=0 selected>auto<option value=.1>±10 cm<option value=.3>±30 cm
<option value=1>±1 m<option value=3>±3 m</select>.
Circle: __RADIUS_CM__ cm<span id=cage></span>.</p><canvas id=xy></canvas></div>
<div class=right><h2>Distance from the target, cm</h2><p>Line: __RADIUS_CM__ cm. Shaded: the hover.</p><canvas id=c0></canvas>
<h2>Height, m</h2><p>Dashed: the target.</p><canvas id=c1></canvas></div></div>
<script>
const R=__RADIUS__,CAGE=__CAGE__,WINDOW=30,$=id=>document.getElementById(id);let rows=[],next=0;
const css=n=>getComputedStyle(document.documentElement).getPropertyValue(n).trim();
if(CAGE>0)$('cage').textContent=`, dashed square: the ±${Math.round(CAGE*100)} cm cage`;
function setup(c){const w=c.clientWidth,h=c.clientHeight,d=devicePixelRatio||1;c.width=w*d;c.height=h*d;
 const g=c.getContext('2d');g.scale(d,d);g.font='12px system-ui';return[g,w,h]}
function nice(span){for(const s of[.01,.02,.05,.1,.2,.5,1,2])if(span/s<=6)return s;return 5}
function label(v,half){return half<1?Math.round(v*100)+' cm':(+v.toFixed(1))+' m'}
function drawXY(){const[g,w,h]=setup($('xy')),last=rows.at(-1),T=+$('trail').value;
 const trail=rows.filter(r=>r[0]>=last[0]-T),hasT=last[8]!==null,cx=hasT?last[8]:last[2],cy=hasT?last[9]:last[3];
 let half=+$('zoom').value;if(!half){half=Math.max(.1,hasT?R*2.5:0,...trail.map(r=>Math.max(Math.abs(r[2]-cx),Math.abs(r[3]-cy))*1.25))}
 const s=Math.min(w,h)/2,X=x=>w/2+(x-cx)/half*s,Y=y=>h/2-(y-cy)/half*s,st=nice(2*half);
 g.strokeStyle=css('--grid');g.fillStyle=css('--ink2');g.lineWidth=1;
 for(let v=Math.ceil((cx-half)/st)*st;v<=cx+half+1e-9;v+=st){g.beginPath();g.moveTo(X(v),0);g.lineTo(X(v),h);g.stroke();
  g.textAlign='center';g.fillText(label(v,half),X(v),h-4)}
 for(let v=Math.ceil((cy-half)/st)*st;v<=cy+half+1e-9;v+=st){g.beginPath();g.moveTo(0,Y(v));g.lineTo(w,Y(v));g.stroke();
  g.textAlign='left';g.fillText(label(v,half),4,Y(v)-3)}
 if(hasT){g.fillStyle=css('--band');g.beginPath();g.arc(X(cx),Y(cy),R/half*s,0,7);g.fill();
  g.strokeStyle=css('--ok');g.lineWidth=1.5;g.stroke();
  if(CAGE>0){g.setLineDash([6,4]);g.strokeStyle=css('--bad');g.strokeRect(X(cx-CAGE),Y(cy+CAGE),2*CAGE/half*s,2*CAGE/half*s);g.setLineDash([])}
  g.strokeStyle=css('--ink');g.lineWidth=1.5;g.beginPath();g.moveTo(X(cx)-8,Y(cy));g.lineTo(X(cx)+8,Y(cy));
  g.moveTo(X(cx),Y(cy)-8);g.lineTo(X(cx),Y(cy)+8);g.stroke()}
 g.strokeStyle=css('--s1');g.lineWidth=2;g.lineJoin='round';
 for(let i=1;i<trail.length;i++){g.globalAlpha=.15+.85*i/trail.length;g.beginPath();
  g.moveTo(X(trail[i-1][2]),Y(trail[i-1][3]));g.lineTo(X(trail[i][2]),Y(trail[i][3]));g.stroke()}
 g.globalAlpha=1;const px=X(last[2]),py=Y(last[3]),a=last[7]*Math.PI/180;
 g.fillStyle=css('--s1');g.beginPath();g.arc(px,py,6,0,7);g.fill();
 g.strokeStyle=css('--s2');g.lineWidth=3;g.beginPath();g.moveTo(px,py);g.lineTo(px+18*Math.cos(a),py-18*Math.sin(a));g.stroke()}
function chart(k,series,lo0,hi0,line,dashIdx){const[g,w,h]=setup($('c'+k)),end=Math.max(rows.at(-1)[0],WINDOW),start=end-WINDOW;
 const vis=rows.filter(r=>r[0]>=start),vals=vis.flatMap(r=>series.map(i=>r[i])).filter(v=>v!==null);
 let lo=Math.min(lo0,...vals),hi=Math.max(hi0,...vals)*1.1;const sp=10**Math.floor(Math.log10(hi))/2;hi=Math.ceil(hi/sp)*sp;const L=50,Rr=10,T=10,B=24;
 const X=t=>L+(t-start)/WINDOW*(w-L-Rr),Y=v=>T+(hi-v)/(hi-lo)*(h-T-B);
 const hv=vis.filter(r=>r[1]==='hover');if(hv.length){g.fillStyle=css('--band');g.fillRect(X(hv[0][0]),T,X(hv.at(-1)[0])-X(hv[0][0]),h-T-B)}
 g.strokeStyle=css('--grid');g.fillStyle=css('--ink2');g.lineWidth=1;
 for(let j=0;j<=4;j++){const v=lo+(hi-lo)*j/4;g.beginPath();g.moveTo(L,Y(v));g.lineTo(w-Rr,Y(v));g.stroke();g.textAlign='right';g.fillText(+v.toFixed(2),L-6,Y(v)+4)}
 g.textAlign='center';for(let t=Math.ceil(start/5)*5;t<=end;t+=5)g.fillText(t+' s',X(t),h-6);
 if(line!==null){g.strokeStyle=css('--ok');g.setLineDash([6,4]);g.beginPath();g.moveTo(L,Y(line));g.lineTo(w-Rr,Y(line));g.stroke();g.setLineDash([])}
 series.forEach((i,j)=>{g.strokeStyle=css('--s'+(j+1));g.lineWidth=2;g.setLineDash(i===dashIdx?[6,4]:[]);g.beginPath();let pen=false;
  vis.forEach(r=>{if(r[i]===null){pen=false;return}pen?g.lineTo(X(r[0]),Y(r[i])):g.moveTo(X(r[0]),Y(r[i]));pen=true});g.stroke()});g.setLineDash([])}
function stats(){const last=rows.at(-1),hv=rows.filter(r=>r[1]==='hover'&&r[11]!==null),e=hv.map(r=>r[11]);
 const f=(n,v)=>`<div>${n}<b>${v}</b></div>`,inside=e.length?Math.round(100*e.filter(v=>v<=R*100).length/e.length)+' %':'-';
 const rms=e.length?Math.sqrt(e.reduce((a,v)=>a+v*v,0)/e.length).toFixed(1)+' cm':'-';
 $('stats').innerHTML=f('from target',last[11]===null?'-':last[11].toFixed(1)+' cm')+f(`hover inside ${R*100} cm`,inside)+
  f('hover RMS',rms)+f('hover max',e.length?Math.max(...e).toFixed(1)+' cm':'-')+f('height',last[4].toFixed(2)+' m')+
  f('base stations',last[12]===null?'?':last[12])+f('battery',last[13].toFixed(2)+' V');
 $('note').textContent=`Phase: ${last[1]}. x ${last[2].toFixed(3)} m, y ${last[3].toFixed(3)} m, yaw ${last[7].toFixed(1)}°, roll ${last[5].toFixed(1)}°, pitch ${last[6].toFixed(1)}°.`}
function drawAll(){if(!rows.length)return;drawXY();chart(0,[11],0,R*200,R*100,null);chart(1,[4,10],0,.1,null,10);stats()}
async function poll(){try{const d=await(await fetch('/data?after='+next)).json();next=d.next;
 rows.push(...d.rows);if(rows.length>9000)rows=rows.slice(-9000);if(d.rows.length)drawAll()}
 catch(e){$('note').textContent='The program has ended. This is the last data.'}setTimeout(poll,100)}
poll();addEventListener('resize',drawAll);$('trail').onchange=drawAll;$('zoom').onchange=drawAll;
</script>"""


class PositionPlot(MotorPlot):
    """Keeps the position packets as rows and serves them to the page.

    The cflib thread calls on_position and on_status; the flight loop sets the phase
    and the target and reads latest().
    """

    def __init__(self, radius: float = RADIUS, cage: float = 0.0) -> None:
        super().__init__()
        self.page = (
            PAGE.replace("__RADIUS_CM__", f"{radius * 100:g}")
            .replace("__RADIUS__", repr(radius))
            .replace("__CAGE__", repr(cage))
        )
        self.all_rows: list[list[object]] = []  # the whole session, for the CSV
        self._phase = "ground"
        self._target: tuple[float, float, float] | None = None
        self._status: dict[str, float] = {}
        self._latest: dict[str, float] = {}
        self._received = 0.0  # monotonic s of the latest position packet
        self._variance: list[tuple[float, float, float]] = []

    def set_phase(self, phase: str) -> None:
        with self._lock:
            self._phase = phase

    def set_target(self, target: tuple[float, float, float] | None) -> None:
        with self._lock:
            self._target = target

    def configs(self, stations: bool = True) -> list[LogConfig]:
        position = LogConfig(name="position", period_in_ms=POSITION_PERIOD_MS)
        for name in POSITION_VARIABLES:
            position.add_variable(name, "float")
        position.data_received_cb.add_callback(self.on_position)
        status = LogConfig(name="status", period_in_ms=STATUS_PERIOD_MS)
        for name, kind in STATUS_VARIABLES.items():
            if stations or name != "lighthouse.bsActive":
                status.add_variable(name, kind)
        status.data_received_cb.add_callback(self.on_status)
        variance = LogConfig(name="variance", period_in_ms=STATUS_PERIOD_MS)
        for name in VARIANCE_VARIABLES:
            variance.add_variable(name, "float")
        variance.data_received_cb.add_callback(self.on_variance)
        return [position, status, variance]

    def on_status(self, _timestamp: int, data: dict[str, float], _config: object = None) -> None:
        with self._lock:
            self._status = data

    def on_variance(self, _timestamp: int, data: dict[str, float], _config: object = None) -> None:
        with self._lock:
            self._variance.append(tuple(data[name] for name in VARIANCE_VARIABLES))
            self._variance = self._variance[-10:]  # the last second

    def on_position(self, timestamp: int, data: dict[str, float], _config: object = None) -> None:
        with self._lock:
            if self._first is None:
                self._first = timestamp
            self._latest = data
            self._received = time.monotonic()
            x, y, z = (data[f"stateEstimate.{axis}"] for axis in "xyz")
            target = self._target
            error = None if target is None else math.hypot(x - target[0], y - target[1]) * 100
            active = self._status.get("lighthouse.bsActive")
            row = [
                round((timestamp - self._first) / 1000, 3),
                self._phase,
                *(round(v, 4) for v in (x, y, z)),
                *(round(data[f"stabilizer.{angle}"], 2) for angle in ("roll", "pitch", "yaw")),
                *((None,) * 3 if target is None else (round(v, 4) for v in target)),
                None if error is None else round(error, 2),
                None if active is None else bin(int(active)).count("1"),
                round(self._status.get("pm.vbat", 0.0), 2),
            ]
            self._rows.append(row)
            self.all_rows.append(row)
            self._count += 1

    def latest(self) -> tuple[dict[str, float], float, dict[str, float]]:
        """The latest position packet, its age in s, and the latest status packet."""
        with self._lock:
            return dict(self._latest), time.monotonic() - self._received, dict(self._status)

    def settled(self, threshold: float = 0.001) -> bool:
        """True once the Kalman position variance has stopped changing for a second."""
        with self._lock:
            history = list(self._variance)
        if len(history) < 10:
            return False
        return all(max(values) - min(values) < threshold for values in zip(*history, strict=True))

    def clear_variance(self) -> None:
        with self._lock:
            self._variance = []


def has_log(cf: Crazyflie, name: str) -> bool:
    return cf.log.toc.get_element_by_complete_name(name) is not None


def has_param(cf: Crazyflie, name: str) -> bool:
    return cf.param.toc.get_element_by_complete_name(name) is not None


def reset_estimator(cf: Crazyflie, plot: PositionPlot, timeout: float) -> bool:
    """Restarts the Kalman estimator and waits until its position has settled."""
    plot.clear_variance()
    cf.param.set_value("kalman.resetEstimation", "1")
    time.sleep(0.1)
    cf.param.set_value("kalman.resetEstimation", "0")
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if plot.settled():
            return True
        time.sleep(0.1)
    return False


def start_logs(cf: Crazyflie, plot: PositionPlot) -> list[LogConfig]:
    # firmware without it: no station count
    configs = plot.configs(stations=has_log(cf, "lighthouse.bsActive"))
    for config in configs:
        cf.log.add_config(config)
        config.start()
    return configs


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("uri", nargs="?", default="radio://0/80/2M")
    args = parser.parse_args()

    cflib.crtp.init_drivers()
    with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache="./cache")) as scf:
        cf = scf.cf
        scf.wait_for_params()
        if (
            has_param(cf, "deck.bcLighthouse4")
            and int(cf.param.get_value("deck.bcLighthouse4")) != 1
        ):
            print("Warning: no Lighthouse deck detected, the position comes from other sensors")
        cf.param.set_value("stabilizer.estimator", "2")  # Kalman
        plot = PositionPlot()
        configs = start_logs(cf, plot)
        print(f"Live plot: {plot.start()}")
        try:
            print("Keep the drone still while the estimator settles...")
            if not reset_estimator(cf, plot, 10.0):
                print("Warning: the position did not settle within 10 s")

            def recenter() -> None:
                data, _, _ = plot.latest()
                target = tuple(data[f"stateEstimate.{axis}"] for axis in "xyz")
                plot.set_target(target)
                print(f"Reference: x {target[0]:+.3f}, y {target[1]:+.3f}, z {target[2]:+.3f} m")

            recenter()
            print("Move the drone by hand. Enter = reference here, Ctrl+C = quit")
            while True:
                input()
                recenter()
        except KeyboardInterrupt, EOFError:
            print()
        finally:
            for config in configs:
                config.stop()
            time.sleep(0.2)


if __name__ == "__main__":
    main()
