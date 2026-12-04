"""Find the vibration the IMU feels in a Lighthouse hover and cut it with the notch filter.

The firmware's vibration probe (imu_vib) measures, at the full 1 kHz IMU rate, how strong
the gyro and the accelerometer shake at one frequency. The log runs at only 100 Hz, so a
spectrum read from logged samples would be folded (aliased); sweeping the probe instead
gives the true spectrum up to 500 Hz. It measures three stages: before any notch (raw),
after the notches, and after the low pass, which is what the estimator gets.

In the air, held on a point by the Lighthouse (as lighthouse_hover.py):
1. scan with every notch off: the vibration as it is;
2. find the strongest peak, its frequency and width;
3. switch a notch on there: the RPM notch (imu_rpmf) when the peak sits on a harmonic of
   the measured motor speed, as it follows the motors when thrust changes; otherwise the
   static notch (imu_notch) at the peak;
4. scan again: what the notch took out;
5. land, compare the hover with and without the notch.

The notch is switched back off after the flight unless --keep or --save (stored on the
drone). --ground scans once on the floor with the motors off, to try the probe and see the
sensor noise. --mode forces one filter, or none for a single scan.

Needs firmware with the imu_vib probe (crazyflie-firmware, sensors_bmi088_bmp3xx.c).
Writes flights/notch_<time>_spectrum.csv, flights/notch_<time>.csv (the position),
flights/notch_<time>.html (the spectra) and a row to flights/notch_summary.csv.

uv run python experiments/imu_notch_tune.py radio://0/80/2M
uv run python experiments/imu_notch_tune.py radio://0/80/2M --ground
"""

import argparse
import contextlib
import json
import math
import statistics
import threading
import time
from collections.abc import Callable
from datetime import datetime
from pathlib import Path

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from drift_diagnosis import append_csv
from lighthouse_hover import (
    CAGE,
    MIN_BATTERY,
    SETTLE_TIMEOUT,
    Flight,
    check_armed,
    check_supervisor,
)
from position_plot import (
    COLUMNS,
    RADIUS,
    PositionPlot,
    has_log,
    has_param,
    reset_estimator,
    start_logs,
)

FLIGHTS = Path("flights")
HEIGHT = 0.5  # m
FMIN, FMAX, STEP = 20.0, 490.0, 5.0  # Hz, the sweep
PEAK_MIN = 60.0  # Hz: below this the spectrum is the flight itself, not vibration
BLOCK = 200  # ms per probe measurement: about 10 Hz wide with the Hann window
PROBE_PERIOD_MS = 10
MOTOR_PERIOD_MS = 50
FRESH = 0.03  # s after a block is reported until its amplitudes surely arrived
SETTLE = 2.0  # s of hover before the first scan, and after switching a notch
PEAK_RATIO = 3.0  # a peak must be this many times the median of the spectrum
Q_MIN, Q_MAX = 1.0, 8.0
HARMONIC_TOLERANCE = 0.1  # share of the frequency within which a peak is a motor harmonic
FULL_POWER = 65535
AMPLITUDES = ["gRaw", "gNotch", "gOut", "aRaw", "aNotch", "aOut"]
NOTCH_PARAMS = ["imu_notch.enable", "imu_notch.freq", "imu_notch.q"]
RPM_NOTCH_PARAMS = ["imu_rpmf.enable", "imu_rpmf.harmonics", "imu_rpmf.q", "imu_rpmf.maxHz"]

SPECTRUM_COLUMNS = [
    "scan",  # off: every notch off; on: with the chosen notch
    "freq",  # Hz
    "gyro_raw",  # deg/s, amplitude, norm of three axes
    "gyro_notch",
    "gyro_out",
    "acc_raw_mg",  # mg
    "acc_notch_mg",
    "acc_out_mg",
    "motor_hz",  # mean motor rotation frequency, empty without RPM
    "power_pct",  # mean motor power
]
SUMMARY_COLUMNS = [
    "file",
    "uri",
    "drone",
    "result",
    "mode",
    "peak_hz",
    "peak_width_hz",
    "motor_hz",
    "harmonic",
    "notch",  # what was switched on
    "q",
    "gyro_raw_peak",  # deg/s at the peak, without a notch
    "gyro_notch_peak",  # deg/s at the peak, with it
    "gyro_cut_db",
    "acc_cut_db",
    "rms_off_cm",  # hover distance from the point, without and with the notch
    "rms_on_cm",
    "z_rms_off_cm",
    "z_rms_on_cm",
    "tilt_std_off",  # deg, roll and pitch together
    "tilt_std_on",
    "battery",
    "note",
]


class StopScan(Exception):
    """The flight must land: the scan ends where it is."""


class Probe:
    """Drives imu_vib and collects its results together with the motor state."""

    def __init__(self, cf: Crazyflie, block: int):
        self.cf = cf
        self.block = block
        self._lock = threading.Lock()
        self._amps: tuple[float, dict[str, float]] | None = None  # received at, values
        self._meta: tuple[float, float, int] | None = None  # received at, freq, seq
        self._motors: list[tuple[float, float, float]] = []  # received at, Hz, power %
        self.configs: list[LogConfig] = []

    def start(self) -> None:
        self.cf.param.set_value("imu_vib.block", str(self.block))
        amps = LogConfig(name="vib_amp", period_in_ms=PROBE_PERIOD_MS)
        for name in AMPLITUDES:
            amps.add_variable(f"imu_vib.{name}", "float")
        amps.data_received_cb.add_callback(self._on_amps)
        meta = LogConfig(name="vib_meta", period_in_ms=PROBE_PERIOD_MS)
        meta.add_variable("imu_vib.freq", "float")
        meta.add_variable("imu_vib.seq", "uint16_t")
        meta.data_received_cb.add_callback(self._on_meta)
        motors = LogConfig(name="vib_motors", period_in_ms=MOTOR_PERIOD_MS)
        for i in range(1, 5):
            motors.add_variable(f"motor.m{i}", "uint16_t")
        self._speed = [f"imu_rpmf.f{i}" for i in range(1, 5)]  # Hz, smoothed in firmware
        if has_log(self.cf, self._speed[0]):
            for name in self._speed:
                motors.add_variable(name, "float")
        else:  # firmware without the RPM notch: the plain RPM, zeros if not measured
            self._speed = [f"rpm.m{i}" for i in range(1, 5)]
            for name in self._speed:
                motors.add_variable(name, "uint16_t")
        motors.data_received_cb.add_callback(self._on_motors)
        self.configs = [amps, meta, motors]
        for config in self.configs:
            self.cf.log.add_config(config)
            config.start()

    def stop(self) -> None:
        self.cf.param.set_value("imu_vib.freq", "0")
        for config in self.configs:
            config.stop()

    def _on_amps(self, _t: int, data: dict[str, float], _c: object = None) -> None:
        with self._lock:
            self._amps = (time.monotonic(), {k: data[f"imu_vib.{k}"] for k in AMPLITUDES})

    def _on_meta(self, _t: int, data: dict[str, float], _c: object = None) -> None:
        with self._lock:
            self._meta = (time.monotonic(), data["imu_vib.freq"], int(data["imu_vib.seq"]))

    def _on_motors(self, _t: int, data: dict[str, float], _c: object = None) -> None:
        speeds = [data[name] for name in self._speed]
        if self._speed[0].startswith("rpm."):
            speeds = [v / 60 for v in speeds]
        known = [v for v in speeds if v > 0]
        hz = statistics.fmean(known) if len(known) == 4 else 0.0
        power = statistics.fmean(data[f"motor.m{i}"] for i in range(1, 5)) / FULL_POWER * 100
        with self._lock:
            self._motors.append((time.monotonic(), hz, power))
            self._motors = self._motors[-2000:]

    def motors_between(self, start: float, end: float) -> tuple[float, float]:
        """Mean motor frequency (0 when unknown) and power in a time span."""
        with self._lock:
            rows = [(hz, p) for t, hz, p in self._motors if start <= t <= end]
        if not rows:
            return 0.0, 0.0
        hz = [h for h, _ in rows]
        return (statistics.fmean(hz) if all(hz) else 0.0), statistics.fmean(p for _, p in rows)

    def measure(self, freq: float, check: Callable[[], None]) -> dict[str, float] | None:
        """Amplitudes at `freq` from one whole block measured after the change."""
        self.cf.param.set_value("imu_vib.freq", f"{freq:.3f}")
        start = time.monotonic()
        deadline = start + 3 * self.block / 1000 + 1.0
        reported: float | None = None
        while time.monotonic() < deadline:
            check()
            with self._lock:
                meta, amps = self._meta, self._amps
            if reported is None and meta and abs(meta[1] - freq) < 0.01 and meta[2] >= 1:
                reported = meta[0]
            if reported is not None and amps and amps[0] >= reported + FRESH:
                hz, power = self.motors_between(start, time.monotonic())
                return {**amps[1], "motor_hz": hz, "power_pct": power}
            time.sleep(0.005)
        return None

    def wait_off(self, check: Callable[[], None]) -> None:
        """Stops the probe, so that the next frequency starts a new measurement for sure."""
        self.cf.param.set_value("imu_vib.freq", "0")
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            check()
            with self._lock:
                meta = self._meta
            if meta and meta[1] == 0.0:
                return
            time.sleep(0.01)

    def scan(self, label: str, freqs: list[float], check: Callable[[], None]) -> list[list[object]]:
        self.wait_off(check)
        rows: list[list[object]] = []
        print(f"Scan '{label}': {freqs[0]:g}-{freqs[-1]:g} Hz", end="", flush=True)
        for i, freq in enumerate(freqs):
            result = self.measure(freq, check)
            if result is None:
                print(f"\n  no result at {freq:g} Hz", end="")
                continue
            rows.append(
                [
                    label,
                    round(freq, 2),
                    *(round(result[k], 5) for k in AMPLITUDES[:3]),
                    *(round(result[k] * 1000, 4) for k in AMPLITUDES[3:]),
                    round(result["motor_hz"], 1) if result["motor_hz"] else None,
                    round(result["power_pct"], 1),
                ]
            )
            if i % 10 == 9:
                print(".", end="", flush=True)
        print(f" {len(rows)} points")
        return rows


def spectrum(rows: list[list[object]], column: str) -> tuple[list[float], list[float]]:
    i = SPECTRUM_COLUMNS.index(column)
    return [float(r[1]) for r in rows], [float(r[i]) for r in rows]


def find_peak(rows: list[list[object]], step: float) -> dict[str, float] | None:
    """The strongest narrow peak above PEAK_MIN, from the gyro and accelerometer together."""
    freqs, gyro = spectrum(rows, "gyro_raw")
    _, acc = spectrum(rows, "acc_raw_mg")
    usable = [i for i, f in enumerate(freqs) if f >= PEAK_MIN]
    if len(usable) < 5:
        return None
    med_g = statistics.median(gyro[i] for i in usable) or 1e-9
    med_a = statistics.median(acc[i] for i in usable) or 1e-9
    score = [g / med_g + a / med_a for g, a in zip(gyro, acc, strict=True)]
    best = max(usable, key=lambda i: score[i])
    if score[best] < 2 * PEAK_RATIO:  # both are scaled by their median: 2 is flat
        return None
    freq = freqs[best]
    if 0 < best < len(freqs) - 1:  # parabola through the three points, in log
        a, b, c = (math.log(max(score[best + d], 1e-12)) for d in (-1, 0, 1))
        if (den := a - 2 * b + c) < 0:
            freq += 0.5 * (a - c) / den * (freqs[best + 1] - freqs[best])
    half = score[best] / math.sqrt(2)  # -3 dB

    def edge(direction: int) -> float:
        i = best
        while 0 <= i + direction < len(score) and score[i + direction] > half:
            i += direction
        j = i + direction
        if not 0 <= j < len(score):
            return freqs[i]
        share = (score[i] - half) / (score[i] - score[j])
        return freqs[i] + share * (freqs[j] - freqs[i])

    width = max(edge(1) - edge(-1), 2 * step)
    return {
        "freq": freq,
        "width": width,
        "ratio": score[best] / 2,
        "gyro": gyro[best],
        "acc": acc[best],
    }


def amplitude_at(rows: list[list[object]], column: str, freq: float) -> float:
    freqs, values = spectrum(rows, column)
    if not freqs:
        return float("nan")
    return values[min(range(len(freqs)), key=lambda i: abs(freqs[i] - freq))]


def db(before: float, after: float) -> float:
    if before <= 0 or after <= 0:
        return float("nan")
    return round(20 * math.log10(after / before), 1)


def choose(
    peak: dict[str, float], motor_hz: float, mode: str, rpm_notch: bool
) -> tuple[str, int, float]:
    """The filter for the peak: ('rpm' or 'static', harmonic or 0, Q)."""
    q = min(max(peak["freq"] / (1.5 * peak["width"]), Q_MIN), Q_MAX)
    harmonic = 0
    if motor_hz > 0:
        h = round(peak["freq"] / motor_hz)
        if 1 <= h <= 3 and abs(peak["freq"] - h * motor_hz) < HARMONIC_TOLERANCE * peak["freq"]:
            harmonic = h
    if mode == "rpm" or (mode == "auto" and harmonic and rpm_notch):
        return "rpm", harmonic, q
    return "static", harmonic, q


class Params:
    """Remembers parameter values to put them back."""

    def __init__(self, cf: Crazyflie, names: list[str]):
        self.cf = cf
        self.saved = {name: cf.param.get_value(name) for name in names if has_param(cf, name)}

    def set(self, name: str, value: object) -> None:
        if has_param(self.cf, name):
            self.cf.param.set_value(name, str(value))

    def restore(self) -> None:
        for name, value in self.saved.items():
            self.cf.param.set_value(name, value)

    def store(self, names: list[str]) -> list[str]:
        """Saves the current values on the drone; returns the names that failed."""
        done = threading.Event()
        failed: list[str] = []
        left = [n for n in names if has_param(self.cf, n)]
        count = [len(left)]

        def callback(name: str, ok: bool) -> None:
            if not ok:
                failed.append(name)
            count[0] -= 1
            if count[0] <= 0:
                done.set()

        for name in left:
            self.cf.param.persistent_store(name, callback)
        if left and not done.wait(5.0):
            failed.append("(no answer)")
        return failed


def notches_off(params: Params) -> None:
    params.set("imu_notch.enable", 0)
    params.set("imu_rpmf.enable", 0)


def apply(params: Params, kind: str, peak: dict[str, float], harmonic: int, q: float) -> str:
    notches_off(params)
    if kind == "rpm":
        harmonics = min(3, max(2, harmonic))
        params.set("imu_rpmf.q", f"{q:.2f}")
        params.set("imu_rpmf.harmonics", harmonics)
        if peak["freq"] > 450:  # the firmware's default top
            params.set("imu_rpmf.maxHz", 495)
        params.set("imu_rpmf.enable", 1)
        return f"RPM notch, harmonics 1-{harmonics}, Q {q:.1f}"
    params.set("imu_notch.freq", f"{peak['freq']:.1f}")
    params.set("imu_notch.q", f"{q:.2f}")
    params.set("imu_notch.enable", 1)
    return f"static notch at {peak['freq']:.1f} Hz, Q {q:.1f}"


class ScanFlight(Flight):
    """The hover of lighthouse_hover.py, with the scans in it."""

    def __init__(self, cf: Crazyflie, plot: PositionPlot, probe: Probe, work: Callable):
        super().__init__(cf, plot, (0.0, 0.0, HEIGHT))
        self.probe = probe
        self.work = work

    def checker(self) -> None:
        self.check()
        if self.land_reason:
            raise StopScan(self.land_reason)

    def hold(self, hover: float) -> None:
        self.plot.set_phase("settle")
        self.watch(SETTLE)
        with contextlib.suppress(StopScan):  # it lands: the scan stops where it is
            self.work(self)


def phase_stats(rows: list[list[object]], phase: str) -> dict[str, float]:
    col = {name: COLUMNS.index(name) for name in COLUMNS}
    hover = [r for r in rows if r[1] == phase and r[col["error_cm"]] is not None]
    if len(hover) < 10:
        return {}
    err = [r[col["error_cm"]] for r in hover]
    dz = [(r[col["z"]] - r[col["target_z"]]) * 100 for r in hover]
    tilt = [r[col["roll"]] for r in hover] + [r[col["pitch"]] for r in hover]
    return {
        "seconds": hover[-1][0] - hover[0][0],
        "rms": round(math.sqrt(statistics.fmean(e * e for e in err)), 2),
        "z_rms": round(math.sqrt(statistics.fmean(v * v for v in dz)), 2),
        "tilt_std": round(statistics.pstdev(tilt), 2),
    }


PAGE = """<!doctype html><meta charset=utf-8><title>IMU vibration</title><style>
:root{--bg:#fff;--ink:#191919;--ink2:#666;--grid:#e7e7e7;--s1:#257de0;--s2:#f47230;--s3:#00b894;--s4:#9b59b6;--mark:#e0453a}
@media(prefers-color-scheme:dark){:root{--bg:#191919;--ink:#efefef;--ink2:#9c9c9c;--grid:#303030;
--s1:#338ced;--s2:#e76624;--s3:#00a888;--s4:#a874c4;--mark:#ef5b50}}
body{background:var(--bg);color:var(--ink);font:15px system-ui;max-width:1000px;margin:20px auto;padding:0 12px}
h1{font-size:20px;margin:0}h2{font-size:16px;margin:18px 0 4px}p{color:var(--ink2);margin:4px 0 10px}
canvas{width:100%;height:320px;display:block}.key span{margin-right:18px;color:var(--ink2)}
.key i{display:inline-block;width:16px;height:3px;margin:0 6px 4px 0}
</style><h1>IMU vibration spectrum</h1><p id=info></p><p class=key id=key></p>
<h2>Gyro, deg/s</h2><canvas id=g></canvas><h2>Accelerometer, mg</h2><canvas id=a></canvas>
<p id=tip>&nbsp;</p><script>
const D=__DATA__,$=id=>document.getElementById(id);
const css=n=>getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const lines=[['off','raw','--s1','raw, notch off',[]],['on','notch','--s2','after the notch',[]],
['off','out','--s3','to the estimator, notch off',[6,4]],['on','out','--s4','to the estimator, notch on',[6,4]]];
$('info').textContent=D.info;
$('key').innerHTML=lines.filter(l=>D.rows.some(r=>r[0]===l[0])).map(l=>`<span><i style="background:var(${l[2]})"></i>${l[3]}</span>`).join('')
+(D.marks.length?'<span><i style="background:var(--mark)"></i>notch / motor harmonics</span>':'');
const C={g:[2,3,4],a:[5,6,7]},idx={raw:0,notch:1,out:2};let hover=null;
function draw(id){const c=$(id),w=c.clientWidth,h=c.clientHeight,k=devicePixelRatio||1;c.width=w*k;c.height=h*k;
const g=c.getContext('2d');g.scale(k,k);g.font='12px system-ui';const L=56,R=16,T=8,B=24;
const vals=D.rows.flatMap(r=>C[id].map(i=>r[i])).filter(v=>v>0);if(!vals.length)return;
const lo=Math.log10(Math.min(...vals)),hi=Math.log10(Math.max(...vals)),y0=Math.floor(lo),y1=Math.ceil(hi);
const fs=D.rows.map(r=>r[1]),f0=Math.min(...fs),f1=Math.max(...fs);
const X=f=>L+(f-f0)/(f1-f0)*(w-L-R),Y=v=>T+(1-(Math.log10(Math.max(v,1e-9))-y0)/(y1-y0||1))*(h-T-B);
g.strokeStyle=css('--grid');g.fillStyle=css('--ink2');g.lineWidth=1;g.textAlign='right';
for(let e=y0;e<=y1;e++){g.beginPath();g.moveTo(L,Y(10**e));g.lineTo(w-R,Y(10**e));g.stroke();g.fillText(10**e>=1?10**e:(10**e).toPrecision(1),L-6,Y(10**e)+4)}
g.textAlign='center';for(let f=Math.ceil(f0/50)*50;f<=f1;f+=50)g.fillText(f+' Hz',X(f),h-6);
g.strokeStyle=css('--mark');g.setLineDash([2,3]);D.marks.forEach(f=>{if(f>=f0&&f<=f1){g.beginPath();g.moveTo(X(f),T);g.lineTo(X(f),h-B);g.stroke()}});
g.lineWidth=2;g.lineJoin='round';lines.forEach(([scan,stage,color,,dash])=>{const rs=D.rows.filter(r=>r[0]===scan);if(!rs.length)return;
g.setLineDash(dash);g.strokeStyle=css(color);g.beginPath();rs.forEach((r,i)=>{const v=r[C[id][idx[stage]]];i?g.lineTo(X(r[1]),Y(v)):g.moveTo(X(r[1]),Y(v))});g.stroke()});
g.setLineDash([]);if(hover!==null){g.strokeStyle=css('--ink2');g.lineWidth=1;g.beginPath();g.moveTo(X(hover),T);g.lineTo(X(hover),h-B);g.stroke()}
c.onpointermove=e=>{const f=f0+(e.offsetX-L)/(w-L-R)*(f1-f0);const near=D.rows.reduce((a,b)=>Math.abs(b[1]-f)<Math.abs(a[1]-f)?b:a);hover=near[1];
$('tip').textContent=near[1]+' Hz: '+D.rows.filter(r=>r[1]===near[1]).map(r=>r[0]+': gyro '+r.slice(2,5).map(v=>v.toPrecision(3)).join(' / ')+' deg/s, acc '+r.slice(5,8).map(v=>v.toPrecision(3)).join(' / ')+' mg').join('; ')+' (raw / notched / out)';draw('g');draw('a')};
c.onpointerleave=()=>{hover=null;$('tip').innerHTML='&nbsp;';draw('g');draw('a')}}
draw('g');draw('a');addEventListener('resize',()=>{draw('g');draw('a')});
</script>"""


def write_page(path: Path, rows: list[list[object]], info: str, marks: list[float]) -> None:
    data = json.dumps({"rows": rows, "info": info, "marks": [round(m, 1) for m in marks]})
    path.write_text(PAGE.replace("__DATA__", data), encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("uri", nargs="?", default="radio://0/80/2M/E7E7E7E7E7")
    parser.add_argument("--ground", action="store_true", help="one scan on the floor, motors off")
    parser.add_argument("--mode", choices=["auto", "static", "rpm", "none"], default="auto")
    parser.add_argument("--height", type=float, default=HEIGHT, help="m above the floor")
    parser.add_argument("--fmin", type=float, default=FMIN, help="Hz")
    parser.add_argument("--fmax", type=float, default=FMAX, help="Hz, below 500")
    parser.add_argument("--step", type=float, default=STEP, help="Hz")
    parser.add_argument("--block", type=int, default=BLOCK, help="ms per point, 50-2000")
    parser.add_argument("--keep", action="store_true", help="leave the notch on after the flight")
    parser.add_argument("--save", action="store_true", help="store the notch on the drone")
    args = parser.parse_args()
    if not 0 < args.fmin < args.fmax < 500 or args.step <= 0:
        parser.error("need 0 < --fmin < --fmax < 500 and --step > 0")
    if not 50 <= args.block <= 2000:
        parser.error("--block must be 50 to 2000")
    if not 0.2 <= args.height <= 1.5:
        parser.error("--height must be 0.2 to 1.5 m")
    count = int((args.fmax - args.fmin) / args.step) + 1
    freqs = [round(args.fmin + i * args.step, 3) for i in range(count)]
    scan_time = count * (args.block / 1000 + 0.05)

    stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    base = FLIGHTS / f"notch_{stamp}"
    FLIGHTS.mkdir(exist_ok=True)
    result = "landed" if not args.ground else "ground"
    spectrum_rows: list[list[object]] = []
    found: dict[str, object] = {}
    battery = 0.0

    cflib.crtp.init_drivers()
    with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache="./cache")) as scf:
        cf = scf.cf
        scf.wait_for_params()
        if not has_param(cf, "imu_vib.freq"):
            raise SystemExit(
                "This firmware has no vibration probe (imu_vib): flash the one built from"
                " crazyflie-firmware"
            )
        rpm_notch = has_param(cf, "imu_rpmf.enable")
        drone = "-".join(f"{int(cf.param.get_value(f'cpu.id{i}')):08x}" for i in range(3))
        params = Params(cf, NOTCH_PARAMS + RPM_NOTCH_PARAMS)
        probe = Probe(cf, args.block)
        plot = PositionPlot(RADIUS, CAGE)
        configs: list[LogConfig] = []
        try:
            probe.start()
            notches_off(params)
            time.sleep(0.5)
            if args.ground:
                print(f"Motors off. Scan takes about {scan_time:.0f} s; keep the drone still")
                spectrum_rows = probe.scan("off", freqs, lambda: None)
            else:
                if not has_param(cf, "deck.bcLighthouse4") or not int(
                    cf.param.get_value("deck.bcLighthouse4")
                ):
                    raise SystemExit("No Lighthouse deck detected (or try --ground)")
                cf.param.set_value("stabilizer.estimator", "2")
                if has_param(cf, "commander.enHighLevel"):
                    cf.param.set_value("commander.enHighLevel", "1")
                configs = start_logs(cf, plot)
                print(f"Live plot: {plot.start()}")
                time.sleep(1.0)
                print("Keep the drone still while the estimator settles...")
                if not reset_estimator(cf, plot, SETTLE_TIMEOUT):
                    raise SystemExit(f"The position did not settle within {SETTLE_TIMEOUT:.0f} s")
                data, _, status = plot.latest()
                x, y, z = (data[f"stateEstimate.{a}"] for a in "xyz")
                if abs(z) > 0.15:
                    raise SystemExit(f"The drone says it is {z:.2f} m high: is the geometry right?")
                battery = status.get("pm.vbat", 0.0)
                if battery < MIN_BATTERY:
                    raise SystemExit(f"Battery too low: {battery:.2f} V")

                def work(flight: ScanFlight) -> None:
                    flight.plot.set_phase("scan_off")
                    spectrum_rows.extend(probe.scan("off", freqs, flight.checker))
                    if args.mode == "none":
                        return
                    peak = find_peak(spectrum_rows, args.step)
                    if peak is None:
                        print("No clear vibration peak: nothing to notch")
                        return
                    motor_hz = statistics.fmean([r[8] for r in spectrum_rows if r[8]] or [0.0])
                    kind, harmonic, q = choose(peak, motor_hz, args.mode, rpm_notch)
                    if kind == "rpm" and (not rpm_notch or motor_hz <= 0):
                        print("No motor speed from this drone: using the static notch")
                        kind = "static"
                    what = apply(params, kind, peak, harmonic, q)
                    found.update(peak=peak, motor_hz=motor_hz, harmonic=harmonic, q=q, notch=what)
                    print(
                        f"Peak {peak['freq']:.1f} Hz, {peak['width']:.0f} Hz wide,"
                        f" {peak['ratio']:.0f}x the floor"
                        + (
                            f"; motors {motor_hz:.0f} Hz, harmonic {harmonic or '-'}"
                            if motor_hz
                            else ""
                        )
                    )
                    print(f"Switched on: {what}")
                    flight.plot.set_phase("settle_on")
                    flight.watch(SETTLE)
                    flight.checker()
                    flight.plot.set_phase("scan_on")
                    spectrum_rows.extend(probe.scan("on", freqs, flight.checker))

                flight = ScanFlight(cf, plot, probe, work)
                tz = z + args.height
                flight.target = (x, y, tz)
                plot.set_target(flight.target)
                check_supervisor(cf)
                scans = 1 if args.mode == "none" else 2
                total = SETTLE * scans + scan_time * scans
                input(
                    f"Hover at {args.height:.2f} m for about {total:.0f} s ({scans} scans)."
                    f" Battery {battery:.2f} V. Area clear? Enter = fly, Ctrl+C = cancel "
                )
                flight.check()
                try:
                    cf.supervisor.send_arming_request(True)
                    time.sleep(1.0)
                    check_armed(cf)
                    flight.fly(0.0)
                    if flight.land_reason:
                        result = f"landed early: {flight.land_reason}"
                except KeyboardInterrupt:
                    result = "aborted: Ctrl+C"
                except Exception as error:  # Abort included
                    result = f"aborted: {error}"
                finally:
                    flight.cut()
                    plot.set_phase("stopped")
                time.sleep(1.0)
        finally:
            probe.stop()
            if args.save and found:
                failed = params.store(NOTCH_PARAMS[:3] + RPM_NOTCH_PARAMS)
                print("Notch stored on the drone" + (f", failed: {failed}" if failed else ""))
            elif args.keep and found:
                print("The notch stays on until the drone restarts")
            else:
                params.restore()
            for config in configs:
                config.stop()
            time.sleep(0.2)

    print(result.capitalize())
    if not spectrum_rows:
        raise SystemExit("No spectrum recorded")
    append_csv(Path(f"{base}_spectrum.csv"), SPECTRUM_COLUMNS, spectrum_rows, header=True)
    if plot.all_rows:
        append_csv(Path(f"{base}.csv"), COLUMNS, list(plot.all_rows), header=True)

    off = [r for r in spectrum_rows if r[0] == "off"]
    on = [r for r in spectrum_rows if r[0] == "on"]
    peak = found.get("peak") or find_peak(off, args.step)
    marks: list[float] = []
    summary: dict[str, object] = {
        "file": base.name,
        "uri": args.uri,
        "drone": drone,
        "result": result,
        "mode": "ground" if args.ground else args.mode,
        "battery": round(battery, 2),
    }
    print("\nStrongest points without a notch (gyro deg/s, acc mg):")
    for r in sorted(off, key=lambda r: -float(r[2]))[:5]:
        print(f"  {r[1]:6.1f} Hz  gyro {r[2]:.4f}  acc {r[5]:.2f}")
    if peak:
        marks.append(peak["freq"])
        summary |= {
            "peak_hz": round(peak["freq"], 1),
            "peak_width_hz": round(peak["width"], 1),
            "gyro_raw_peak": round(peak["gyro"], 4),
        }
    motor_hz = float(found.get("motor_hz") or 0.0)
    if motor_hz:
        marks += [motor_hz * h for h in (1, 2, 3)]
        summary |= {"motor_hz": round(motor_hz, 1), "harmonic": found.get("harmonic", "")}
    if peak and on:
        f = peak["freq"]
        g_before, g_after = amplitude_at(off, "gyro_raw", f), amplitude_at(on, "gyro_notch", f)
        a_before, a_after = amplitude_at(off, "acc_raw_mg", f), amplitude_at(on, "acc_notch_mg", f)
        summary |= {
            "notch": found["notch"],
            "q": round(float(found["q"]), 2),
            "gyro_notch_peak": round(g_after, 4),
            "gyro_cut_db": db(g_before, g_after),
            "acc_cut_db": db(a_before, a_after),
        }
        print(
            f"\nAt {f:.1f} Hz the notch took the gyro from {g_before:.4f} to {g_after:.4f}"
            f" deg/s ({db(g_before, g_after)} dB), the accelerometer from {a_before:.2f}"
            f" to {a_after:.2f} mg ({db(a_before, a_after)} dB)"
        )
        out_off = amplitude_at(off, "gyro_out", f)
        out_on = amplitude_at(on, "gyro_out", f)
        print(
            f"What the estimator gets there: gyro {out_off:.4f} -> {out_on:.4f} deg/s"
            " (the low pass already cuts most of it)"
        )
    rows = list(plot.all_rows)
    stats_off, stats_on = phase_stats(rows, "scan_off"), phase_stats(rows, "scan_on")
    if stats_off:
        print("\nHover                  notch off   notch on")
        for key, label in (
            ("rms", "distance RMS, cm"),
            ("z_rms", "height RMS, cm"),
            ("tilt_std", "roll/pitch std, deg"),
        ):
            after = stats_on.get(key, "")
            print(f"  {label:20} {stats_off[key]:9} {after:>10}")
        summary |= {
            "rms_off_cm": stats_off["rms"],
            "z_rms_off_cm": stats_off["z_rms"],
            "tilt_std_off": stats_off["tilt_std"],
        }
        if stats_on:
            summary |= {
                "rms_on_cm": stats_on["rms"],
                "z_rms_on_cm": stats_on["z_rms"],
                "tilt_std_on": stats_on["tilt_std"],
            }
    info = f"{stamp}, {result}" + (f", {found['notch']}" if found.get("notch") else "")
    if motor_hz:
        info += f"; motors {motor_hz:.0f} Hz (red: notch, motor 1x 2x 3x)"
    write_page(Path(f"{base}.html"), spectrum_rows, info, marks)
    print(f"\nSaved {base}_spectrum.csv and the plot {Path(f'{base}.html').resolve()}")
    try:
        note = input("Note (Enter = none): ")
    except KeyboardInterrupt, EOFError:
        note = ""
        print()
    summary["note"] = note
    row = [summary.get(column, "") for column in SUMMARY_COLUMNS]
    append_csv(FLIGHTS / "notch_summary.csv", SUMMARY_COLUMNS, [row], header=False)


if __name__ == "__main__":
    main()
