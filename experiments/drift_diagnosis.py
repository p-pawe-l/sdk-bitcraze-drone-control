"""Where does the drift come from? A hover that only watches: the walls and the motors.

Flies like short_hover.py: the Z-ranger holds the height, roll and pitch are the trim
and nothing holds the position. Meanwhile it records:
  - the Multi-ranger: distance to the walls; how it changes in the hover IS the drift
  - the RPM of the four motors (motor power when the drone measures no RPM)
and shows both live in a browser, at the address printed before the flight.

The drift is measured from the walls seen during the first 0.5 s of the hover. A side
whose wall is further than --max-range is not measured; the page shows which ones are.
It lands early when a wall or the ceiling gets too close or the drift gets too large.
Ctrl+C cuts the motors at once (the drone falls).

Writes flights/drift_<time>.csv (every motor packet) and a row to flights/drift_summary.csv.

uv run python experiments/drift_diagnosis.py radio://0/80/2M --hover 5
"""

import argparse
import csv
import time
from collections import deque
from collections.abc import Callable
from datetime import datetime
from pathlib import Path

import cflib.crtp
from arrow_flight import load_trims
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from motor_plot import FULL_POWER, POWER, RPM, MotorPlot
from short_hover import MAX_TRIM, MIN_BATTERY, MONITOR_VARIABLES, Monitor, fly

FLIGHTS = Path("flights")
HEIGHT = 0.3  # m
CUT_HEIGHT = 0.8  # m, more than this cuts the motors
MAX_HOVER = 10.0  # s
RANGE_PERIOD_MS = 50
SIDES = ["front", "back", "left", "right", "up"]
RANGES = [f"range.{side}" for side in SIDES]  # mm
MAX_RANGE = 3.0  # m, a longer reading counts as "no wall"
ZERO_TIME = 0.5  # s at the start of the hover: where the walls are
VELOCITY_WINDOW = 0.4  # s of drift the speed is fitted over
JUMP = 0.25  # m between two readings: one such reading is taken as noise
MIN_WALL = 0.3  # m, a closer wall lands
MIN_CEILING = 0.4  # m, a closer ceiling lands
MAX_DRIFT = 0.6  # m, more than this lands
# --auto-trim: trim = tilt measured on the ground + this. Roll and pitch in degrees, the mean
# of the five steady hovers of 2026-12-22 (they varied by about 0.2 and 0.5).
GROUND_TO_TRIM = (0.4, 1.1)
MAX_GROUND_TILT = 3.0  # deg, --auto-trim refuses to take off when the drone stands more tilted
MAX_GROUND_CHANGE = 0.5  # deg, or when it was moved after the trim was measured
MOTOR_NAMES = ["M1 front right", "M2 back right", "M3 back left", "M4 front left"]
COLUMNS = [
    "time",  # s since the first motor packet
    "phase",
    *RPM,
    *(f"power.m{i}" for i in range(1, 5)),  # % of full power
    "drift_forward_cm",
    "drift_left_cm",
    *(f"{side}_m" for side in SIDES),
    "z_m",
    "roll",
    "pitch",
    "vbat",
    "command_roll",  # what the drone was told, deg
    "command_pitch",
]
SUMMARY_COLUMNS = [
    "file",
    "uri",
    "drone",
    "result",
    "hover",
    "roll",
    "pitch",
    "battery",
    *(f"rpm.m{i}" for i in range(1, 5)),  # mean in the hover
    *(f"power.m{i}" for i in range(1, 5)),
    "drift_forward_cm",  # at the end of the hover
    "drift_left_cm",
    "speed_forward_cm_s",  # fitted over the hover
    "speed_left_cm_s",
    *(f"{side}_seen" for side in SIDES[:4]),  # share of the hover with a wall in range
    "roll_measured",  # mean in the hover, deg
    "pitch_measured",
    "note",
]

PAGE = """<!doctype html><meta charset=utf-8><title>Drift</title><style>
:root{--bg:#fff;--ink:#191919;--ink2:#666;--grid:#e7e7e7;--band:#2a7de011;
--s1:#257de0;--s2:#f47230;--s3:#00b894;--s4:#f2a600;--s5:#9b59b6}
@media(prefers-color-scheme:dark){:root{--bg:#191919;--ink:#efefef;--ink2:#9c9c9c;--grid:#303030;
--band:#338ced1c;--s1:#338ced;--s2:#e76624;--s3:#00a888;--s4:#d28e05;--s5:#a970c4}}
body{background:var(--bg);color:var(--ink);font:15px system-ui;max-width:960px;margin:20px auto;padding:0 12px}
h1{font-size:20px;margin:0}h2{font-size:16px;margin:22px 0 4px}p{color:var(--ink2);margin:4px 0 10px}
canvas{width:100%;height:240px;display:block}
.row{display:flex;gap:22px;flex-wrap:wrap}.row div{min-width:120px;color:var(--ink2)}
.row b{display:block;color:var(--ink);font-size:20px;font-variant-numeric:tabular-nums}
.row i{display:inline-block;width:14px;height:3px;margin:0 6px 4px 0}
</style><h1>Drift diagnosis</h1><p id=note>Waiting for data...</p>
<h2 id=t0>Motor speed</h2><div class=row id=v0></div><canvas id=c0></canvas>
<h2>Drift since the hover started, cm</h2><p>Measured from the walls. Shaded: the hover.</p>
<div class=row id=v1></div><canvas id=c1></canvas>
<h2>Distance to the walls, m</h2><p>A gap: no wall in range.</p><div class=row id=v2></div><canvas id=c2></canvas>
<h2>Roll and pitch, degrees</h2><p>Solid: measured. Dashed: the command (trim). The measured angle should follow the command; a steady gap is the drone fighting something.</p>
<div class=row id=v3></div><canvas id=c3></canvas>
<p id=tip>&nbsp;</p><script>
const WINDOW=20,$=id=>document.getElementById(id);let rows=[],next=0,hover=null;
const css=n=>getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const M=['M1 front right','M2 back right','M3 back left','M4 front left'];
const charts=[
 {series:M.map((n,i)=>({n,i:2+i})),sym:false,span:1000},
 {series:[{n:'forward +',i:10},{n:'left +',i:11}],sym:true,span:5},
 {series:['front','back','left','right','up'].map((n,i)=>({n,i:12+i})),sym:false,span:1},
 {series:[{n:'roll',i:18},{n:'pitch',i:19},{n:'roll command',i:21,dash:1,c:1},{n:'pitch command',i:22,dash:1,c:2}],sym:true,span:2}];
charts.forEach((ch,k)=>{$('v'+k).innerHTML=ch.series.map((s,j)=>
 `<div><i style="background:var(--s${s.c||j+1})${s.dash?';opacity:.5':''}"></i>${s.n}<b id=v${k}_${j}>-</b></div>`).join('');
 const c=$('c'+k);c.onpointermove=e=>{hover=e.offsetX;drawAll()};c.onpointerleave=()=>{hover=null;drawAll()}});
function slope(i){const end=rows.at(-1)[0],p=rows.filter(r=>r[0]>=end-1&&r[i]!==null);
 if(p.length<5)return null;const n=p.length,mt=p.reduce((a,r)=>a+r[0],0)/n,mv=p.reduce((a,r)=>a+r[i],0)/n;
 let num=0,den=0;p.forEach(r=>{num+=(r[0]-mt)*(r[i]-mv);den+=(r[0]-mt)**2});return den?num/den:null}
function draw(k,start,end,vis){const ch=charts[k],c=$('c'+k),w=c.clientWidth,h=c.clientHeight,d=devicePixelRatio||1;
 c.width=w*d;c.height=h*d;const g=c.getContext('2d');g.scale(d,d);g.font='12px system-ui';
 const vals=vis.flatMap(r=>ch.series.map(s=>r[s.i])).filter(v=>v!==null);
 let lo=0,hi=Math.max(ch.span,...vals)*1.1;if(ch.sym){hi=Math.max(ch.span,...vals.map(Math.abs))*1.1;lo=-hi}
 const step=10**Math.floor(Math.log10(hi))/2;hi=Math.ceil(hi/step)*step;if(ch.sym)lo=-hi;
 const L=60,R=40,T=10,B=26,X=t=>L+(t-start)/WINDOW*(w-L-R),Y=v=>T+(hi-v)/(hi-lo)*(h-T-B);
 const hv=vis.filter(r=>r[1]==='hover');if(hv.length){g.fillStyle=css('--band');
  g.fillRect(X(hv[0][0]),T,X(hv.at(-1)[0])-X(hv[0][0]),h-T-B)}
 g.strokeStyle=css('--grid');g.fillStyle=css('--ink2');g.lineWidth=1;
 for(let j=0;j<=4;j++){const v=lo+(hi-lo)*j/4;g.beginPath();g.moveTo(L,Y(v));g.lineTo(w-R,Y(v));g.stroke();
  g.textAlign='right';g.fillText(Math.abs(hi-lo)<20?+v.toFixed(2):Math.round(v),L-8,Y(v)+4)}
 g.textAlign='center';for(let t=Math.ceil(start/2)*2;t<=end;t+=2)g.fillText(t+' s',X(t),h-6);
 g.lineWidth=2;g.lineJoin='round';ch.series.forEach((s,j)=>{g.strokeStyle=css('--s'+(s.c||j+1));g.setLineDash(s.dash?[6,4]:[]);g.beginPath();
  let pen=false;vis.forEach(r=>{const v=r[s.i];if(v===null){pen=false;return}
   pen?g.lineTo(X(r[0]),Y(v)):g.moveTo(X(r[0]),Y(v));pen=true});g.stroke()});g.setLineDash([]);
 if(hover!==null){g.strokeStyle=css('--ink2');g.lineWidth=1;g.beginPath();g.moveTo(hover,T);g.lineTo(hover,h-B);g.stroke()}
 return X}
function drawAll(){if(!rows.length)return;
 const rpm=rows.some(r=>r.slice(2,6).some(v=>v>0)),last=rows.at(-1);
 charts[0].series.forEach((s,j)=>s.i=(rpm?2:6)+j);charts[0].span=rpm?1000:10;
 $('t0').textContent=rpm?'Motor speed, RPM':'Motor power, % (this drone reports no RPM)';
 const end=Math.max(last[0],WINDOW),start=end-WINDOW,vis=rows.filter(r=>r[0]>=start);let X;
 charts.forEach((ch,k)=>{X=draw(k,start,end,vis);ch.series.forEach((s,j)=>{const v=last[s.i];
  let t=v===null?'-':(k===3?v.toFixed(1)+'°':k===2?v.toFixed(2)+' m':Math.round(v)+(k===0?(rpm?'':' %'):' cm'));
  if(k===1&&v!==null){const sp=slope(s.i);if(sp!==null)t+=` <small>${sp>=0?'+':''}${sp.toFixed(1)} cm/s</small>`}
  $(`v${k}_${j}`).innerHTML=t})});
 $('note').textContent=`Phase: ${last[1]}. Height ${last[17].toFixed(2)} m, roll ${last[18].toFixed(1)}, pitch ${last[19].toFixed(1)}, battery ${last[20].toFixed(2)} V. Last ${WINDOW} s.`;
 if(hover!==null){const r=vis.reduce((a,b)=>Math.abs(X(b[0])-hover)<Math.abs(X(a[0])-hover)?b:a),f=v=>v===null?'-':v;
  $('tip').textContent=`${r[0].toFixed(2)} s (${r[1]}): `+M.map((n,j)=>n.slice(0,2)+' '+Math.round(r[(rpm?2:6)+j])).join(', ')+
   ` | drift fwd ${f(r[10])} cm, left ${f(r[11])} cm | walls `+['F','B','L','R','U'].map((n,j)=>n+' '+f(r[12+j])).join(' ')+` | roll ${r[18]} (cmd ${r[21]}), pitch ${r[19]} (cmd ${r[22]})`}
 else $('tip').textContent='\\u00a0'}
async function poll(){try{const d=await(await fetch('/data?after='+next)).json();next=d.next;
 rows.push(...d.rows);if(rows.length>6000)rows=rows.slice(-6000);if(d.rows.length)drawAll()}
 catch(e){$('note').textContent='The program has ended. This is the last data.'}setTimeout(poll,100)}
poll();addEventListener('resize',drawAll);
</script>"""


class Diagnosis(MotorPlot):
    """Joins the wall distances and the motors into one row per motor packet.

    The cflib thread calls on_ranges and on_data, the flight loop calls on_command.
    """

    page = PAGE
    columns = COLUMNS  # a subclass may add its own at the end

    def __init__(self, monitor: Monitor, max_range: float, zero_time: float = ZERO_TIME) -> None:
        super().__init__()
        self.all_rows: list[list[object]] = []  # the whole flight, for the CSV
        self.stop_reason = ""
        self._monitor = monitor
        self._max_range = max_range
        self._zero_time = zero_time
        self._new_readings = 0  # counts drift values that changed
        self._jumps = 0  # counts changes of the walls the drift is measured from
        self._phase = "ground"
        self._command = (0.0, 0.0)  # roll, pitch in deg
        self._walls: dict[str, float | None] = dict.fromkeys(SIDES)  # m, None = no wall
        self.ignore: set[str] = set()  # sides whose sensor is not trusted: never a wall
        self._last_raw: dict[str, float] = {}
        self._hover_start: int | None = None  # drone ms
        self._samples: dict[str, list[float]] = {side: [] for side in SIDES}
        self._reference: dict[str, float] | None = None  # walls at the start of the hover
        self._drift: tuple[float | None, float | None] = (None, None)  # m forward, left
        self._last_sources: tuple[tuple[str, ...], ...] = ()
        self._history: deque[tuple[float, float | None, float | None]] = deque(maxlen=50)

    def on_command(self, phase: str, roll: float, pitch: float) -> None:
        with self._lock:
            self._phase = phase
            self._command = (roll, pitch)

    def stopped(self) -> None:
        with self._lock:
            self._phase = "stopped"

    def range_config(self) -> LogConfig:
        config = LogConfig(name="ranges", period_in_ms=RANGE_PERIOD_MS)
        for name in RANGES:
            config.add_variable(name, "uint16_t")
        config.data_received_cb.add_callback(self.on_ranges)
        return config

    def on_ranges(self, timestamp: int, data: dict[str, float], _config: object = None) -> None:
        with self._lock:
            for side, name in zip(SIDES, RANGES, strict=True):
                metres = data[name] / 1000
                last = self._last_raw.get(side)
                self._last_raw[side] = metres
                if side in self.ignore or not 0 < metres <= self._max_range:
                    self._walls[side] = None
                elif last is None or abs(metres - last) <= JUMP:
                    self._walls[side] = metres
                # else: a single jump keeps the previous reading; a real one passes next time
            if self._phase == "hover":
                self._measure(timestamp)

    def _measure(self, timestamp: int) -> None:
        if self._hover_start is None:
            self._hover_start = timestamp
        if self._reference is None:
            for side in SIDES:
                if (wall := self._walls[side]) is not None:
                    self._samples[side].append(wall)
            if timestamp - self._hover_start >= self._zero_time * 1000:
                self._reference = {
                    side: sum(values) / len(values)
                    for side, values in self._samples.items()
                    if len(values) >= 3
                }
            return
        forward, forward_from = self._axis("front", "back", self._drift[0])
        left, left_from = self._axis("left", "right", self._drift[1])
        self._drift = (forward, left)  # moving forward: the front wall gets closer
        sources = (forward_from, left_from)
        if sources != self._last_sources:
            # Another set of walls: the drift may jump (they rarely agree exactly), so
            # the speed is fitted again from here, not across the jump.
            self._history.clear()
            self._last_sources = sources
            self._jumps += 1
        if not self._history or self._history[-1][1:] != self._drift:
            self._new_readings += 1  # the Multi-ranger measures less often than it is logged
        self._history.append((timestamp / 1000, *self._drift))

    def _axis(
        self, ahead: str, behind: str, previous: float | None
    ) -> tuple[float | None, tuple[str, ...]]:
        """Drift on one axis and the walls it was measured from."""
        assert self._reference is not None
        moves = {}
        if ahead in self._reference and (wall := self._walls[ahead]) is not None:
            moves[ahead] = self._reference[ahead] - wall
        if behind in self._reference and (wall := self._walls[behind]) is not None:
            moves[behind] = wall - self._reference[behind]
        if len(moves) == 2 and previous is not None:
            a, b = moves.values()
            if abs(a - b) > JUMP:  # one of them sees something else: keep the steady one
                side = min(moves, key=lambda side: abs(moves[side] - previous))
                moves = {side: moves[side]}
        if not moves:
            return None, ()
        return sum(moves.values()) / len(moves), tuple(moves)

    def on_data(self, timestamp: int, data: dict[str, float], _config: object = None) -> None:
        values = self._monitor.values
        with self._lock:
            if self._first is None:
                self._first = timestamp
            drift = [None if d is None else round(d * 100, 1) for d in self._drift]
            row = [
                round((timestamp - self._first) / 1000, 3),
                self._phase,
                *(data[name] for name in RPM),
                *(round(data[name] / FULL_POWER * 100, 1) for name in POWER),
                *drift,
                *(None if w is None else round(w, 3) for w in self._walls.values()),
                *(
                    round(values.get(name, 0.0), 3)
                    for name in ("stateEstimate.z", "stabilizer.roll", "stabilizer.pitch")
                ),
                round(values.get("pm.vbat", 0.0), 2),
                *(round(angle, 2) for angle in self._command),
                *self._extra_values(),
            ]
            self._rows.append(row)
            self.all_rows.append(row)
            self._count += 1

    def _extra_values(self) -> list[object]:
        """Values of the subclass's own columns; called with the lock held."""
        return []

    def extra_configs(self) -> list[LogConfig]:
        """More logs a subclass needs; run() starts and stops them."""
        return []

    def report(self) -> dict[str, object]:
        """After the flight: a subclass prints its findings and returns them for the summary."""
        return {}

    def too_close(self) -> bool:
        """For fly(): True lands. The reason is kept in stop_reason."""
        with self._lock:
            walls = dict(self._walls)
            drift = self._drift
        for side in SIDES[:4]:
            if (wall := walls[side]) is not None and wall < MIN_WALL:
                self.stop_reason = f"{side} wall at {wall:.2f} m"
        if walls["up"] is not None and walls["up"] < MIN_CEILING:
            self.stop_reason = f"ceiling at {walls['up']:.2f} m"
        if any(d is not None and abs(d) > MAX_DRIFT for d in drift):
            self.stop_reason = f"drifted more than {MAX_DRIFT} m"
        return bool(self.stop_reason)

    def state(self) -> list[tuple[float | None, float | None]]:
        """Drift (m) and its speed (m/s), forward then left; None = not measured."""
        with self._lock:
            drift = self._drift
            history = list(self._history)
        if not history:
            return [(None, None), (None, None)]
        recent = [row for row in history if row[0] >= history[-1][0] - VELOCITY_WINDOW]
        result = []
        for axis in (1, 2):
            points = [(row[0], row[axis]) for row in recent if row[axis] is not None]
            result.append((drift[axis - 1], fit(points)))
        return result

    def reading(self) -> tuple[int, int, tuple[float | None, float | None]]:
        """How many new drift values so far, how many jumps, and the latest drift (m)."""
        with self._lock:
            return self._new_readings, self._jumps, self._drift

    def angles(self) -> tuple[float, float]:
        """Roll and pitch the drone measures, in degrees."""
        values = self._monitor.values
        return values.get("stabilizer.roll", 0.0), values.get("stabilizer.pitch", 0.0)

    def walls(self) -> dict[str, float | None]:
        with self._lock:
            return dict(self._walls)

    def seen_at_start(self) -> list[str]:
        with self._lock:
            return sorted(self._reference or {})


def fit(points: list[tuple[float, float]]) -> float | None:
    """Least-squares slope."""
    if len(points) < 5:
        return None
    mean_t = sum(t for t, _ in points) / len(points)
    mean_v = sum(v for _, v in points) / len(points)
    den = sum((t - mean_t) ** 2 for t, _ in points)
    return sum((t - mean_t) * (v - mean_v) for t, v in points) / den if den else None


def summarize(rows: list[list[object]]) -> dict[str, object]:
    """Prints what the hover showed and returns it for the summary CSV."""
    hover = [row for row in rows if row[1] == "hover"]
    if not hover:
        print("No hover recorded")
        return {}
    col = {name: COLUMNS.index(name) for name in COLUMNS}
    result: dict[str, object] = {}

    rpm = [sum(row[col[name]] for row in hover) / len(hover) for name in RPM]
    power = [sum(row[col[f"power.m{i}"]] for row in hover) / len(hover) for i in range(1, 5)]
    measured = any(value > 0 for value in rpm)
    shown, unit = (rpm, "RPM") if measured else (power, "% power")
    mean = sum(shown) / 4
    print(f"\nMotors in the hover ({len(hover)} packets), against the mean of all four:")
    for name, value in zip(MOTOR_NAMES, shown, strict=True):
        print(f"  {name:15} {value:8.0f} {unit}  {(value / mean - 1) * 100:+5.1f} %")
    m1, m2, m3, m4 = shown
    print(f"  front vs back: {((m1 + m4) / (m2 + m3) - 1) * 100:+.1f} %")
    print(f"  right vs left: {((m1 + m2) / (m3 + m4) - 1) * 100:+.1f} %")
    print(f"  diagonals M1+M3 vs M2+M4: {((m1 + m3) / (m2 + m4) - 1) * 100:+.1f} %")
    for i in range(4):
        result[f"rpm.m{i + 1}"] = round(rpm[i])
        result[f"power.m{i + 1}"] = round(power[i], 1)

    print("Walls in range during the hover:")
    for side in SIDES:
        seen = sum(row[col[f"{side}_m"]] is not None for row in hover) / len(hover)
        print(f"  {side:6} {seen * 100:4.0f} %")
        if side != "up":
            result[f"{side}_seen"] = round(seen, 2)

    print("Roll and pitch in the hover, measured against the command:")
    for axis in ("roll", "pitch"):
        measured = sum(row[col[axis]] for row in hover) / len(hover)
        command = sum(row[col[f"command_{axis}"]] for row in hover) / len(hover)
        spread = max(row[col[axis]] for row in hover) - min(row[col[axis]] for row in hover)
        print(f"  {axis:5} {measured:+.2f} deg, command {command:+.2f}, range {spread:.1f} deg")
        result[axis + "_measured"] = round(measured, 2)

    print("Drift in the hover:")
    for axis, name in (("forward", "drift_forward_cm"), ("left", "drift_left_cm")):
        points = [(row[0], row[col[name]]) for row in hover if row[col[name]] is not None]
        speed = fit(points)
        if not points:
            print(f"  {axis:7} not measured: no wall on this axis")
            continue
        print(
            f"  {axis:7} {points[-1][1]:+6.1f} cm at the end"
            + ("" if speed is None else f", {speed:+.1f} cm/s")
        )
        result[name] = points[-1][1]
        result[f"speed_{axis}_cm_s"] = "" if speed is None else round(speed, 1)
    return result


def append_csv(path: Path, columns: list[str], rows: list[list[object]], header: bool) -> None:
    """header=True starts the file anew. Appending with other columns rewrites the file
    with the columns of both, so older rows keep their values."""
    path.parent.mkdir(exist_ok=True)
    if not header and path.exists():
        with path.open(newline="") as file:
            old = list(csv.reader(file))
        if old and old[0] != columns:
            merged = old[0] + [column for column in columns if column not in old[0]]
            new = [dict(zip(columns, row, strict=True)) for row in rows]
            rows = [
                [dict(zip(old[0], row, strict=True)).get(c, "") for c in merged] for row in old[1:]
            ]
            rows += [[row.get(c, "") for c in merged] for row in new]
            columns, header = merged, True
    write_header = header or not path.exists()
    with path.open("w" if header else "a", newline="") as file:
        writer = csv.writer(file)
        if write_header:
            writer.writerow(columns)
        writer.writerows(rows)


def ground_tilt(monitor: Monitor, seconds: float = 0.5) -> tuple[float, float]:
    """Mean roll and pitch (deg) of the drone standing still."""
    samples = []
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        monitor.check()
        samples.append((monitor.values["stabilizer.roll"], monitor.values["stabilizer.pitch"]))
        time.sleep(0.02)
    roll, pitch = (sum(values) / len(values) for values in zip(*samples, strict=True))
    return roll, pitch


def trim_from_ground(tilt: tuple[float, float]) -> tuple[float, float]:
    """The trim --auto-trim flies with; raises SystemExit when the drone stands crooked."""
    if max(abs(angle) for angle in tilt) > MAX_GROUND_TILT:
        raise SystemExit(
            f"The drone stands crooked: roll {tilt[0]:+.1f}, pitch {tilt[1]:+.1f} deg."
            " Put it down flat and try again"
        )
    return tilt[0] + GROUND_TO_TRIM[0], tilt[1] + GROUND_TO_TRIM[1]


def make_parser(doc: str | None, max_hover: float, hover: float) -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=doc, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("uri", nargs="?", default="radio://0/80/2M")
    parser.add_argument("--hover", type=float, default=hover, help=f"seconds, at most {max_hover}")
    parser.add_argument("--roll", type=float, help="degrees, instead of the remembered trim")
    parser.add_argument("--pitch", type=float, help="degrees, instead of the remembered trim")
    parser.add_argument(
        "--max-range", type=float, default=MAX_RANGE, help="m, a longer reading is no wall"
    )
    parser.add_argument(
        "--ignore",
        nargs="+",
        choices=SIDES,
        default=[],
        help="sides whose sensor is broken: their readings are thrown away",
    )
    parser.add_argument(
        "--auto-trim",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="trim from the tilt measured on the ground; --roll and --pitch still win",
    )
    parser.set_defaults(max_hover=max_hover)
    return parser


def check_args(parser: argparse.ArgumentParser, args: argparse.Namespace) -> None:
    if not 0 <= args.hover <= args.max_hover:
        parser.error(f"--hover must be 0 to {args.max_hover}")
    if not all(abs(angle) <= MAX_TRIM for angle in (args.roll or 0.0, args.pitch or 0.0)):
        parser.error(f"--roll and --pitch must be within +-{MAX_TRIM} degrees")


def run(
    args: argparse.Namespace,
    prefix: str,
    correct: Callable[[Diagnosis, float, float], Callable[[], tuple[float, float]]] | None = None,
    extra: dict[str, object] | None = None,
    zero_time: float = ZERO_TIME,
    make: Callable[[Monitor, float, float], Diagnosis] = Diagnosis,
    need_walls: bool = True,
) -> None:
    """One recorded flight. `correct` gets the measurements and the trim (roll, pitch) and
    makes what fly() adds to the trim.

    `make` builds the Diagnosis (monitor, max range, zero time). need_walls=False flies
    without a Multi-ranger and without walls in range.

    Writes flights/<prefix>_<time>.csv and a row to flights/<prefix>_summary.csv.
    """
    extra = extra or {}
    name = f"{prefix}_" + datetime.now().strftime("%Y-%m-%d_%H-%M-%S") + ".csv"
    result = "landed"
    monitor = Monitor(CUT_HEIGHT)
    diagnosis = make(monitor, args.max_range, zero_time)
    diagnosis.ignore = set(getattr(args, "ignore", []))
    if diagnosis.ignore:
        print(f"Ignored sensors: {', '.join(sorted(diagnosis.ignore))}")

    cflib.crtp.init_drivers()
    with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache="./cache")) as scf:
        cf = scf.cf
        scf.wait_for_params()
        if int(cf.param.get_value("deck.bcZRanger2")) != 1:
            raise SystemExit("No Z-ranger detected")
        if need_walls and int(cf.param.get_value("deck.bcMultiranger")) != 1:
            raise SystemExit("No Multi-ranger detected")
        drone = "-".join(f"{int(cf.param.get_value(f'cpu.id{i}')):08x}" for i in range(3))
        trims = load_trims()
        roll, pitch = trims.get(drone, [0.0, 0.0])
        roll = roll if args.roll is None else args.roll
        pitch = pitch if args.pitch is None else args.pitch

        monitor_log = LogConfig(name="monitor", period_in_ms=20)  # roll/pitch for the plot
        for variable, kind in MONITOR_VARIABLES.items():
            monitor_log.add_variable(variable, kind)
        monitor_log.data_received_cb.add_callback(monitor.on_data)
        range_log = diagnosis.range_config()
        motor_log = diagnosis.log_config()
        extra_logs = diagnosis.extra_configs()
        for config in (monitor_log, range_log, motor_log, *extra_logs):
            cf.log.add_config(config)
            config.start()
        print(f"Live plot: {diagnosis.start()}")
        try:
            time.sleep(1.0)
            monitor.check()
            battery = monitor.values["pm.vbat"]
            if battery < MIN_BATTERY:
                raise SystemExit(f"Battery too low: {battery:.2f} V")
            walls = diagnosis.walls()
            print(
                "Walls now: "
                + ", ".join(
                    f"{side} {'-' if w is None else f'{w:.2f} m'}" for side, w in walls.items()
                )
            )
            if correct is not None and all(walls[side] is None for side in SIDES[:4]):
                if need_walls:
                    raise SystemExit(f"No wall within {args.max_range} m: nothing to hold on to")
                print("No wall in range: nothing measures the drift, only the hover time ends it")
            if args.auto_trim:
                tilt = ground_tilt(monitor)
                print(f"On the ground: roll {tilt[0]:+.2f}, pitch {tilt[1]:+.2f} deg")
                auto_roll, auto_pitch = trim_from_ground(tilt)
                roll = auto_roll if args.roll is None else roll
                pitch = auto_pitch if args.pitch is None else pitch
            print(f"Drone {drone}, trim: roll {roll:+.2f}, pitch {pitch:+.2f} deg")
            input(f"Battery {battery:.2f} V. Area clear? Enter = fly, Ctrl+C = cancel ")
            monitor.check()
            if args.auto_trim:
                now = ground_tilt(monitor)
                if max(abs(a - b) for a, b in zip(now, tilt, strict=True)) > MAX_GROUND_CHANGE:
                    raise SystemExit("The drone was moved after its trim was measured: try again")
            try:
                cf.supervisor.send_arming_request(True)
                time.sleep(1.0)
                fly(
                    cf,
                    monitor,
                    args.hover,
                    roll,
                    pitch,
                    correct=None if correct is None else correct(diagnosis, roll, pitch),
                    too_far=diagnosis.too_close,
                    on_command=diagnosis.on_command,
                    target=HEIGHT,
                )
                if diagnosis.stop_reason:
                    result = f"landed early: {diagnosis.stop_reason}"
            except KeyboardInterrupt:
                result = "aborted: Ctrl+C"
            except Exception as error:
                result = f"aborted: {error}"
            finally:
                diagnosis.stopped()
                cf.supervisor.send_arming_request(False)
            time.sleep(1.0)  # a little of the motors spinning down
        finally:
            for config in (*extra_logs, motor_log, range_log, monitor_log):
                config.stop()
            time.sleep(0.2)  # let the last packets leave before the link closes

    print(result.capitalize())
    seen = diagnosis.seen_at_start()
    print(f"Walls at the start of the hover: {', '.join(seen) if seen else 'none'}")
    rows = list(diagnosis.all_rows)
    if not rows:
        raise SystemExit("Nothing recorded")
    append_csv(FLIGHTS / name, diagnosis.columns, rows, header=True)
    print(f"Saved {len(rows)} rows to {FLIGHTS / name}")
    summary = summarize(rows) | diagnosis.report()

    try:
        note = input("Note (Enter = none; the plot stays open until then): ")
    except KeyboardInterrupt, EOFError:
        note = ""
        print()
    summary |= {
        "file": name,
        "uri": args.uri,
        "drone": drone,
        "result": result,
        "hover": args.hover,
        "roll": roll,
        "pitch": pitch,
        "battery": round(battery, 2),
        "note": note,
        **extra,
    }
    columns = SUMMARY_COLUMNS + list(extra)
    columns += [c for c in summary if c not in columns]  # what diagnosis.report() found
    row = [summary.get(column, "") for column in columns]
    append_csv(FLIGHTS / f"{prefix}_summary.csv", columns, [row], header=False)


def main() -> None:
    parser = make_parser(None, MAX_HOVER, 5.0)
    args = parser.parse_args()
    check_args(parser, args)
    run(args, "drift")


if __name__ == "__main__":
    main()
