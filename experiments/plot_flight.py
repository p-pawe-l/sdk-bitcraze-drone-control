"""Draws a recorded flight as an HTML page. Without a file, the newest flight.

uv run python experiments/plot_flight.py [flights/<time>.csv]

The speed is the regulator's own guess, not a measurement: a drone that drifts at a
constant speed from the start of the hover looks as if it stood still.
"""

import csv
import statistics
import sys
from pathlib import Path

from record_takeoff import FLIGHTS, ZERO_TIME, DragRegulator

W, H, LEFT, RIGHT, TOP, BOTTOM = 900, 230, 60, 90, 16, 34
STEP = 5  # every 5th packet is drawn, 20 per second
IMPACT = 0.3  # g sideways; normal hovers stay below 0.04
STYLE = """
:root{--bg:#fff;--ink:#191919;--ink2:#666;--grid:#e7e7e7;--s1:#257de0;--s2:#f47230}
@media(prefers-color-scheme:dark){:root{--bg:#191919;--ink:#efefef;--ink2:#9c9c9c;
--grid:#303030;--s1:#338ced;--s2:#e76624}}
body{background:var(--bg);color:var(--ink);font:15px system-ui;max-width:920px;margin:24px auto;
padding:0 12px}h2{font-size:16px;margin:24px 0 2px}p,td,th{color:var(--ink2)}
svg{width:100%;height:auto}text{fill:var(--ink2);font-size:12px}.key{color:var(--ink2)}
.key i{display:inline-block;width:14px;height:3px;margin:0 5px 3px 12px}
td,th{padding:2px 16px 2px 0;text-align:left;font-variant-numeric:tabular-nums}
.tip{height:20px;color:var(--ink2);font-variant-numeric:tabular-nums}
"""
SCRIPT = """
document.querySelectorAll('svg').forEach(svg=>{const d=JSON.parse(svg.dataset.rows);
const line=svg.querySelector('.cross'),tip=svg.nextElementSibling;
svg.addEventListener('pointermove',e=>{const b=svg.getBoundingClientRect();
const px=(e.clientX-b.left)/b.width*WIDTH;let k=0;
d.forEach((r,i)=>{if(Math.abs(r[3]-px)<Math.abs(d[k][3]-px))k=i});
const r=d[k];line.setAttribute('x1',r[3]);line.setAttribute('x2',r[3]);
line.setAttribute('visibility','visible');
tip.textContent=`${r[0]} s: ${svg.dataset.a} ${r[1]}, ${svg.dataset.b} ${r[2]}`});
svg.addEventListener('pointerleave',()=>{line.setAttribute('visibility','hidden');
tip.textContent=''})})
""".replace("WIDTH", str(W))


def load(path: Path) -> list[dict[str, float | str]]:
    with path.open() as file:
        return [
            {key: value if key == "phase" else float(value) for key, value in row.items()}
            for row in csv.DictReader(file)
        ]


def chart(title: str, note: str, names: tuple[str, str], points: list[tuple]) -> str:
    """`points` holds (time, first, second)."""
    top = max(0.01, *(abs(value) for point in points for value in point[1:])) * 1.1
    start, end = points[0][0], points[-1][0]

    def px(t: float) -> float:
        return round(LEFT + (t - start) / max(end - start, 0.01) * (W - LEFT - RIGHT), 1)

    def py(v: float) -> float:
        return round(TOP + (top - v) / (2 * top) * (H - TOP - BOTTOM), 1)

    body = ""
    for v in (-top / 1.1, 0.0, top / 1.1):
        body += (
            f'<line x1="{LEFT}" x2="{W - RIGHT}" y1="{py(v)}" y2="{py(v)}" stroke="var(--grid)"/>'
        )
        body += f'<text x="{LEFT - 8}" y="{py(v) + 4}" text-anchor="end">{v:+.2f}</text>'
    for i in range(6):
        t = start + (end - start) * i / 5
        body += f'<text x="{px(t)}" y="{H - 10}" text-anchor="middle">{t:.1f} s</text>'
    for index in (1, 2):
        path = " ".join(f"{px(p[0])},{py(p[index])}" for p in points)
        body += f'<polyline points="{path}" fill="none" stroke="var(--s{index})" stroke-width="2"/>'
    ends = [py(points[-1][1]), py(points[-1][2])]
    if abs(ends[0] - ends[1]) < 14:  # keep the two labels apart
        middle, sign = sum(ends) / 2, 1 if ends[0] >= ends[1] else -1
        ends = [middle + 7 * sign, middle - 7 * sign]
    for name, y in zip(names, ends, strict=True):
        body += f'<text x="{W - RIGHT + 8}" y="{y + 4}">{name}</text>'
    body += f'<line class="cross" y1="{TOP}" y2="{H - BOTTOM}" stroke="var(--ink2)" visibility="hidden"/>'
    rows = [[round(p[0], 2), round(p[1], 3), round(p[2], 3), px(p[0])] for p in points]
    return (
        f"<h2>{title}</h2><p>{note}</p><div class=key><i style='background:var(--s1)'></i>{names[0]}"
        f"<i style='background:var(--s2)'></i>{names[1]}</div>"
        f"<svg viewBox='0 0 {W} {H}' data-a='{names[0]}' data-b='{names[1]}' data-rows='{rows}'>"
        f"{body}</svg><div class=tip></div>"
    )


def main() -> None:
    files = sorted(FLIGHTS.glob("2*.csv"))
    if len(sys.argv) < 2 and not files:
        raise SystemExit("No flights recorded")
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else files[-1]
    mode = {}
    if (FLIGHTS / "summary.csv").exists():
        with (FLIGHTS / "summary.csv").open() as file:
            mode = {row["file"]: row for row in csv.DictReader(file)}.get(path.name, {})

    # the same calculation the regulator does in the air
    drag = DragRegulator()
    speed, tilt = [], []
    first = None
    impact = ""
    for row in load(path):
        if row["phase"] == "hover" and max(abs(row["acc.x"]), abs(row["acc.y"])) > IMPACT:
            impact = f" Hit something at {row['time']:.1f} s, the rest is left out."
            break
        drag.on_data(int(row["drone_ms"]), row, row["phase"])
        if row["phase"] != "hover":
            continue
        first = row["time"] if first is None else first
        if row["time"] - first > ZERO_TIME + 0.1:
            speed.append((row["time"], *drag.velocity))
            tilt.append((row["time"], row["command_pitch"], row["command_roll"]))
    if len(speed) < 30:
        raise SystemExit("The hover is too short to plot (needs about 1 s)")

    third = len(speed) // 3
    parts = [("start", speed[:third]), ("middle", speed[third:-third]), ("end", speed[-third:])]
    table = "".join(
        f"<tr><td>{name}<td>{statistics.mean(p[1] for p in part):+.2f}"
        f"<td>{statistics.pstdev(p[1] for p in part):.2f}"
        f"<td>{statistics.mean(p[2] for p in part):+.2f}"
        f"<td>{statistics.pstdev(p[2] for p in part):.2f}"
        for name, part in parts
    )
    swing = [statistics.pstdev(p[i] for p in part) for _, part in parts for i in (1, 2)]
    growing = max(swing[4:]) > 1.5 * max(swing[:2])
    verdict = "The swing GROWS" if growing else "The swing does not grow"
    label = {"regulator": "regulator", "1": "balance", "0": "no steering"}
    page = (
        f"<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width'>"
        f"<title>{path.name}</title><style>{STYLE}</style><h1 style='font-size:20px'>{path.name}"
        f" ({label.get(mode.get('balance', ''), 'unknown mode')})</h1><p><b>{verdict}</b> from the first"
        " third of the hover to the last. Speed is the regulator's guess from air drag, not a"
        f" measurement; steady drift from the start is invisible here.{impact}</p>"
        + chart("Guessed speed, m/s", "+ is forward and left", ("forward", "left"), speed[::STEP])
        + chart(
            "Tilt asked for, degrees, trim included",
            "+ pitch pushes back, + roll pushes right",
            ("pitch", "roll"),
            tilt[::STEP],
        )
        + "<h2>Speed by third of the hover, m/s</h2><table><tr><th>part<th>forward mean<th>swing"
        f"<th>left mean<th>swing{table}</table><script>{SCRIPT}</script>"
    )
    out = path.with_suffix(".html")
    out.write_text(page, encoding="utf-8")
    print(f"{verdict}.{impact} Open {out}")


if __name__ == "__main__":
    main()
