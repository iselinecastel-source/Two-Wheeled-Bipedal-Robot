"""Makes report.html, the graphs of one test. record.py calls it. To make it again:

    python3 Tools/report.py logs/<folder>
"""

import csv
import html
import json
import sys
from pathlib import Path

# Title, unit, file, [(column, name)]: at most 3 lines per graph
GRAPHS = [
    ("Lean angle", "deg", "fast", [("pitch_deg", "Measured"), ("lean_target_deg", "Target"), ("balance_angle_deg", "Balance angle")]),
    ("Speed loop", "rad/s", "fast", [("wheels_speed_rads", "Measured speed"), ("speed_target_rads", "Joystick")]),
    ("Parts of the speed loop", "deg", "fast", [("speed_p_deg", "P"), ("speed_i_deg", "I"), ("speed_d_deg", "D")]),
    ("Wheel command of the angle loop", "rad/s", "fast", [("wheels_speed_rads", "Measured speed"), ("command_rads", "Command")]),
    ("Parts of the angle loop", "rad/s", "fast", [("angle_p_rads", "P"), ("angle_i_rads", "I"), ("angle_d_rads", "D")]),
    ("Wheel motor voltage", "V", "fast", [("wheel1_voltage_v", "Wheel 1"), ("wheel2_voltage_v", "Wheel 2")]),
    ("Side tilt", "deg", "fast", [("roll_deg", "Measured")]),
    ("Leg 1 longer than leg 2, to stay level", "turns", "fast", [("level_turns", "Asked")]),
    ("Hip position, motor side, from the start", "turns", "fast", [("hip1_pos_turns", "Hip 1"), ("hip2_pos_turns", "Hip 2")]),
    ("Hip motor current", "A", "fast", [("hip1_current_a", "Hip 1"), ("hip2_current_a", "Hip 2")]),
    ("Supply voltage, measured by the hips", "V", "fast", [("hip1_supply_v", "Hip 1"), ("hip2_supply_v", "Hip 2")]),
    ("Joystick", "-1 to 1", "fast", [("joystick_forward", "Forward"), ("joystick_turn", "Turn")]),
    ("Wheel speed, 1000 times per second", "rad/s", "wheels", [("wheel1_speed_rads", "Wheel 1"), ("wheel2_speed_rads", "Wheel 2")]),
    ("Wheel voltage, 1000 times per second", "V", "wheels", [("wheel1_voltage_v", "Wheel 1"), ("wheel2_voltage_v", "Wheel 2")]),
    ("Wrong encoder readings since power-on", "count", "slow", [("encoder1_errors", "Wheel 1"), ("encoder2_errors", "Wheel 2")]),
    ("Hip driver temperature", "°C", "slow", [("hip1_driver_temp_c", "Hip 1"), ("hip2_driver_temp_c", "Hip 2")]),
    ("Hip motor temperature", "°C", "slow", [("hip1_motor_temp_c", "Hip 1"), ("hip2_motor_temp_c", "Hip 2")]),
    ("Electronics temperature", "°C", "slow", [("esp32_temp_c", "ESP32"), ("imu_temp_c", "IMU")]),
    ("Wheel loop frequency", "Hz", "slow", [("wheel_loop_hz", "Wheel loop")]),
]
FROM_START = {"hip1_pos_turns", "hip2_pos_turns"}


def read(path):
    if not path.exists():
        return {}
    with open(path, newline="") as file:
        rows = list(csv.reader(file))
    header = rows[0]
    rows = [row for row in rows[1:] if len(row) == len(header)]
    return {name: [float(row[i]) if row[i] else None for row in rows] for i, name in enumerate(header)}


def write(folder):
    folder = Path(folder)
    data = {"fast": read(folder / "fast.csv"), "slow": read(folder / "slow.csv"),
            "wheels": read(folder / "wheels.csv")}
    info = json.loads((folder / "info.json").read_text())
    with open(folder / "events.csv", newline="") as file:
        events = [(float(e["time_s"]), e["event"]) for e in csv.DictReader(file) if e["source"] == "robot"]

    graphs = []
    for title, unit, source, lines in GRAPHS:
        series = []
        for column, name in lines:
            values = data[source].get(column, [])
            first = next((v for v in values if v is not None), None)
            if first is None:
                continue
            if column in FROM_START:
                values = [None if v is None else round(v - first, 5) for v in values]
            series.append({"name": name, "values": values})
        if series:
            graphs.append({"title": title, "unit": unit, "source": source, "series": series})

    content = {
        "times": {name: table.get("time_s", []) for name, table in data.items()},
        "graphs": graphs, "events": events,
    }
    gains = info.get("robot", {}).get("gains_at_start", {})
    summary = " · ".join([
        info.get("date", "").replace("T", " "), f"{info.get('duration_s', 0)} s",
        "gains at the start: " + ", ".join(f"{k} {v:g}" for k, v in gains.items()),
        f"{info.get('lost_lines', 0)} lines lost",
    ])
    rows = "".join(f"<tr><td>{t:.2f}</td><td>{html.escape(e)}</td></tr>" for t, e in events)
    page = (TEMPLATE.replace("{{TITLE}}", html.escape(info.get("test") or "Robot test"))
            .replace("{{SUMMARY}}", html.escape(summary)).replace("{{EVENTS}}", rows)
            .replace("{{DATA}}", json.dumps(content, separators=(",", ":")).replace("</", "<\\/")))
    path = folder / "report.html"
    path.write_text(page, encoding="utf-8")
    return path


TEMPLATE = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>{{TITLE}}</title>
<style>
:root { color-scheme:light; --page:#f6f6f6; --surface:#fff; --text:#191919; --muted:#666; --grid:#e8e8e8;
  --s1:#257de0; --s2:#f47230; --s3:#00b894; }
@media (prefers-color-scheme:dark) { :root { color-scheme:dark; --page:#101010; --surface:#191919; --text:#efefef;
  --muted:#9c9c9c; --grid:#303030; --s1:#338ced; --s2:#e76624; --s3:#00a888; } }
* { box-sizing:border-box; }
body { margin:0; padding:24px; background:var(--page); color:var(--text); font:14px system-ui,sans-serif; }
main { max-width:1100px; margin:auto; }
h1 { font-size:22px; margin:0 0 4px; } h2 { font-size:15px; margin:0; }
p { color:var(--muted); margin:0 0 16px; }
section { background:var(--surface); border-radius:10px; padding:14px 16px; margin-bottom:12px; }
.head { display:flex; flex-wrap:wrap; gap:4px 16px; align-items:baseline; min-height:20px; }
.unit { color:var(--muted); font-weight:normal; }
.key { white-space:nowrap; font-variant-numeric:tabular-nums; }
.key i { display:inline-block; width:14px; height:3px; border-radius:2px; vertical-align:middle; margin-right:6px; }
canvas { display:block; width:100%; height:190px; margin-top:8px; cursor:crosshair; touch-action:pan-y; }
button { font:inherit; padding:6px 12px; border-radius:8px; border:1px solid var(--grid); background:var(--surface); color:var(--text); }
.bar { position:sticky; top:0; z-index:1; background:var(--page); padding:8px 0; display:flex; gap:12px; align-items:center; }
.bar span { color:var(--muted); font-variant-numeric:tabular-nums; }
table { border-collapse:collapse; width:100%; margin-top:8px; } td,th { text-align:left; padding:4px 12px 4px 0; border-top:1px solid var(--grid); vertical-align:top; }
td:not(:last-child),th:not(:last-child) { font-variant-numeric:tabular-nums; white-space:nowrap; }
</style></head><body><main>
<h1>{{TITLE}}</h1><p>{{SUMMARY}}</p>
<div class="bar"><button id="reset">Show everything</button><span id="time">Drag on a graph to zoom. The dashed lines are the events.</span></div>
<div id="graphs"></div>
<section><h2>Minimum, average and maximum of the part shown</h2><table id="stats"></table></section>
<section><h2>Events</h2><table><tr><th>Time (s)</th><th>Event</th></tr>{{EVENTS}}</table></section>
</main>
<script>
const D = {{DATA}};
const COLORS = ['--s1', '--s2', '--s3'];
const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const all = Object.values(D.times).filter(t => t.length);
const full = [Math.min(...all.map(t => t[0])), Math.max(...all.map(t => t[t.length - 1]))];
if (full[1] <= full[0]) full[1] = full[0] + 1;
let view = [...full], hover = null, drag = null;
const LEFT = 52, RIGHT = 8, TOP = 8, BOTTOM = 22;

// Index of the first time >= t
function find(times, t) {
  let low = 0, high = times.length;
  while (low < high) { const mid = (low + high) >> 1; if (times[mid] < t) low = mid + 1; else high = mid; }
  return low;
}
function step(range, count) {
  const raw = range / count, power = 10 ** Math.floor(Math.log10(raw));
  return [1, 2, 5, 10].map(m => m * power).find(s => s >= raw);
}
const show = v => v === null || v === undefined ? '-' : Math.abs(v) >= 1000 ? v.toFixed(0) : v.toFixed(2);

const graphs = D.graphs.map(g => {
  const section = document.createElement('section');
  section.innerHTML = `<div class="head"><h2></h2>${g.series.map((s, i) =>
    `<span class="key"><i style="background:var(${COLORS[i]})"></i>${s.name} <b></b></span>`).join('')}</div><canvas></canvas>`;
  section.querySelector('h2').innerHTML = `${g.title} <span class="unit">(${g.unit})</span>`;
  document.getElementById('graphs').append(section);
  const canvas = section.querySelector('canvas');
  const time = e => { const r = canvas.getBoundingClientRect();
    return view[0] + Math.min(1, Math.max(0, (e.clientX - r.left - LEFT) / (r.width - LEFT - RIGHT))) * (view[1] - view[0]); };
  canvas.onpointermove = e => { hover = time(e); if (drag) drag[1] = hover; draw(); };
  canvas.onpointerleave = () => { if (!drag) { hover = null; draw(); } };
  canvas.onpointerdown = e => { canvas.setPointerCapture(e.pointerId); drag = [time(e), time(e)]; };
  canvas.onpointerup = () => { if (drag) { const [a, b] = drag.sort((x, y) => x - y); if (b - a > (view[1] - view[0]) / 100) { view = [a, b]; stats(); } } drag = null; draw(); };
  canvas.onpointercancel = () => { drag = null; draw(); };
  return { ...g, canvas, times: D.times[g.source], values: [...section.querySelectorAll('b')] };
});

function drawOne(g) {
  const ratio = devicePixelRatio || 1, width = g.canvas.clientWidth, height = g.canvas.clientHeight;
  g.canvas.width = width * ratio; g.canvas.height = height * ratio;
  const c = g.canvas.getContext('2d'); c.scale(ratio, ratio); c.font = '11px system-ui,sans-serif';
  const from = Math.max(0, find(g.times, view[0]) - 1), to = Math.min(g.times.length, find(g.times, view[1]) + 1);
  let min = Infinity, max = -Infinity;
  for (const s of g.series) for (let i = from; i < to; i++) { const v = s.values[i]; if (v !== null) { if (v < min) min = v; if (v > max) max = v; } }
  if (min > max) { min = 0; max = 1; }
  const margin = (max - min) * 0.08 || Math.abs(max) * 0.05 || 0.5; min -= margin; max += margin;
  const w = width - LEFT - RIGHT, h = height - TOP - BOTTOM;
  const X = t => LEFT + (t - view[0]) / (view[1] - view[0]) * w, Y = v => TOP + (max - v) / (max - min) * h;

  c.lineWidth = 1; c.strokeStyle = css('--grid'); c.fillStyle = css('--muted');
  const sy = step(max - min, 4), dy = Math.max(0, -Math.floor(Math.log10(sy)));
  c.textAlign = 'right'; c.textBaseline = 'middle';
  for (let k = Math.ceil(min / sy); k * sy <= max; k++) { const y = Y(k * sy); c.beginPath(); c.moveTo(LEFT, y); c.lineTo(LEFT + w, y); c.stroke(); c.fillText((k * sy).toFixed(dy), LEFT - 8, y); }
  const sx = step(view[1] - view[0], 8), dx = Math.max(0, -Math.floor(Math.log10(sx)));
  c.textAlign = 'center'; c.textBaseline = 'top';
  for (let k = Math.ceil(view[0] / sx); k * sx <= view[1]; k++) c.fillText((k * sx).toFixed(dx) + ' s', Math.min(X(k * sx), LEFT + w - 14), TOP + h + 6);

  c.save(); c.beginPath(); c.rect(LEFT, TOP, w, h); c.clip();
  c.strokeStyle = css('--muted'); c.globalAlpha = 0.6; c.setLineDash([3, 3]);
  for (const [t] of D.events) if (t >= view[0] && t <= view[1]) { c.beginPath(); c.moveTo(X(t), TOP); c.lineTo(X(t), TOP + h); c.stroke(); }
  c.globalAlpha = 1; c.setLineDash([]); c.lineWidth = 2; c.lineJoin = 'round';
  g.series.forEach((s, n) => {
    c.strokeStyle = css(COLORS[n]); c.beginPath();
    let pen = false, i = from;
    const perPixel = (to - from) / w;
    while (i < to) {
      // Many points per pixel: draw the lowest and the highest, so that no peak is hidden
      const end = perPixel > 2 ? Math.min(to, i + Math.ceil(perPixel)) : i + 1;
      let low = null, high = null;
      for (let j = i; j < end; j++) { const v = s.values[j]; if (v === null) continue; if (low === null || v < s.values[low]) low = j; if (high === null || v > s.values[high]) high = j; }
      if (low === null || (i > 0 && g.times[i] - g.times[i - 1] > (g.source === 'slow' ? 3 : 0.2))) pen = false;
      if (low !== null) for (const j of low < high ? [low, high] : low > high ? [high, low] : [low]) { const x = X(g.times[j]), y = Y(s.values[j]); if (pen) c.lineTo(x, y); else c.moveTo(x, y); pen = true; }
      i = end;
    }
    c.stroke();
  });
  if (drag) { c.fillStyle = css('--s1'); c.globalAlpha = 0.15; c.fillRect(X(drag[0]), TOP, X(drag[1]) - X(drag[0]), h); c.globalAlpha = 1; }
  if (hover !== null) { c.strokeStyle = css('--text'); c.lineWidth = 1; c.beginPath(); c.moveTo(X(hover), TOP); c.lineTo(X(hover), TOP + h); c.stroke(); }
  c.restore();
  let near = null;
  if (hover !== null && g.times.length) { near = Math.min(g.times.length - 1, find(g.times, hover)); if (near > 0 && hover - g.times[near - 1] < g.times[near] - hover) near--; }
  g.series.forEach((s, n) => { g.values[n].textContent = near === null ? '' : show(s.values[near]); });
}
function stats() {
  document.getElementById('stats').innerHTML = '<tr><th>Min</th><th>Average</th><th>Max</th><th>Measurement</th></tr>' + graphs.flatMap(g => g.series.map(s => {
    const v = s.values.slice(find(g.times, view[0]), find(g.times, view[1]) + 1).filter(x => x !== null);
    let min = Infinity, max = -Infinity, sum = 0; for (const x of v) { if (x < min) min = x; if (x > max) max = x; sum += x; }
    return `<tr>${(v.length ? [min, sum / v.length, max] : [null, null, null]).map(x => `<td>${show(x)}</td>`).join('')}<td>${g.title}${g.series.length > 1 ? ', ' + s.name : ''} (${g.unit})</td></tr>`;
  })).join('');
}
let waiting = false;
function draw() { if (waiting) return; waiting = true; requestAnimationFrame(() => { waiting = false; graphs.forEach(drawOne);
  document.getElementById('time').textContent = hover === null ? 'Drag on a graph to zoom. The dashed lines are the events.' : hover.toFixed(3) + ' s'; }); }
document.getElementById('reset').onclick = () => { view = [...full]; stats(); draw(); };
addEventListener('resize', draw); matchMedia('(prefers-color-scheme:dark)').addEventListener('change', draw);
stats(); draw();
</script></body></html>
"""

if __name__ == "__main__":
    print(write(sys.argv[1]))
