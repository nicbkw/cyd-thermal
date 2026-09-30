// The page served at "/". Fully self-contained: in access-point mode the
// browser has no internet, so no CDN scripts or web fonts.
//
// The render path is a port of the device's: Inferno LUT built from the same
// stops with the same truncation, Catmull-Rom maps built like buildMaps()
// (clamped edges, flips folded in), and the same (v - lo) * 255 / span index
// with truncation toward zero. It upscales 16x rather than 8x, and uses full
// 8-bit colour rather than RGB565, so it is the same image at higher fidelity.
#pragma once

static const char WEB_PAGE[] = R"HTML(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>CYD Thermal</title>
<style>
  :root {
    --bg: #0b0b0d; --panel: #16161a; --line: #2a2a31;
    --text: #ececf1; --muted: #8d8d99; --ok: #3ecf8e; --warn: #f5a524; --bad: #f05252;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; background: var(--bg); color: var(--text);
    font: 14px/1.4 system-ui, -apple-system, "Segoe UI", Roboto, sans-serif;
  }
  main { max-width: 980px; margin: 0 auto; padding: 16px; }
  header { display: flex; align-items: center; gap: 12px; margin-bottom: 12px; }
  h1 { font-size: 17px; font-weight: 600; margin: 0; flex: 1; }
  .status { display: flex; align-items: center; gap: 6px; color: var(--muted); font-size: 13px; }
  .dot { width: 8px; height: 8px; border-radius: 50%; background: var(--bad); }
  .dot.live { background: var(--ok); }
  .dot.wait { background: var(--warn); }
  .view { display: flex; gap: 12px; align-items: stretch; }
  .imgwrap { position: relative; flex: 1; min-width: 0; }
  #img {
    display: block; width: 100%; height: auto; aspect-ratio: 4 / 3;
    background: #000; border-radius: 6px; cursor: crosshair; touch-action: none;
  }
  .scale { display: flex; flex-direction: column; align-items: center; width: 52px; }
  .scale span { font-variant-numeric: tabular-nums; font-size: 13px; }
  /* height 0 + flex 1: the bar fills whatever height the image gives the row
     instead of imposing its 256px canvas height on it. */
  #bar { flex: 1 1 0; height: 0; min-height: 0; width: 16px; margin: 6px 0;
         border-radius: 3px; border: 1px solid var(--line); }
  .readouts {
    display: grid; grid-template-columns: repeat(4, 1fr); gap: 8px; margin-top: 12px;
  }
  .card { background: var(--panel); border: 1px solid var(--line); border-radius: 6px; padding: 8px 10px; }
  .card .k { color: var(--muted); font-size: 12px; }
  .card .v { font-size: 22px; font-weight: 600; font-variant-numeric: tabular-nums; }
  .card .v small { font-size: 13px; font-weight: 400; color: var(--muted); }
  .controls { display: flex; gap: 8px; margin-top: 12px; flex-wrap: wrap; align-items: center; }
  button {
    background: var(--panel); color: var(--text); border: 1px solid var(--line);
    border-radius: 6px; padding: 8px 14px; font: inherit; cursor: pointer;
  }
  button:hover { border-color: var(--muted); }
  button[aria-pressed="true"] { background: var(--text); color: var(--bg); }
  .meta { color: var(--muted); font-size: 12px; margin-left: auto; font-variant-numeric: tabular-nums; }
  @media (max-width: 560px) {
    .readouts { grid-template-columns: repeat(2, 1fr); }
    .scale { width: 40px; }
    .card .v { font-size: 19px; }
  }
</style>
</head>
<body>
<main>
  <header>
    <h1>CYD Thermal</h1>
    <div class="status"><div id="dot" class="dot"></div><span id="state">connecting</span></div>
  </header>

  <div class="view">
    <div class="imgwrap"><canvas id="img" width="512" height="384"></canvas></div>
    <div class="scale">
      <span id="hi">--</span>
      <canvas id="bar" width="1" height="256"></canvas>
      <span id="lo">--</span>
    </div>
  </div>

  <div class="readouts">
    <div class="card"><div class="k">centre</div><div class="v"><span id="centre">--</span> <small>&deg;C</small></div></div>
    <div class="card"><div class="k" id="cursorLabel">cursor</div><div class="v"><span id="cursor">--</span> <small>&deg;C</small></div></div>
    <div class="card"><div class="k">ambient</div><div class="v"><span id="amb">--</span> <small>&deg;C</small></div></div>
    <div class="card"><div class="k">span</div><div class="v"><span id="span">--</span> <small>&deg;C</small></div></div>
  </div>

  <div class="controls">
    <button id="pause" aria-pressed="false">Pause</button>
    <button id="save">Save PNG</button>
    <span class="meta" id="meta"></span>
  </div>
</main>

<script>
"use strict";
const W = 32, H = 24, S = 16, OW = W * S, OH = H * S, HDR = 32;

// ---- Inferno LUT, same stops and interpolation as buildLut() on the device.
const STOPS = [
  [0.00,   0,   0,   4], [0.14,  22,  11,  57], [0.29,  66,  10, 104],
  [0.43, 106,  23, 110], [0.57, 147,  38, 103], [0.71, 188,  55,  84],
  [0.86, 221,  81,  58], [0.94, 243, 138,  38], [1.00, 252, 255, 164],
];
const lut = new Uint32Array(256);        // packed RGBA for a little-endian ImageData view
const lutCss = [];
for (let i = 0; i < 256; i++) {
  const t = i / 255;
  let s = 0;
  while (s < STOPS.length - 2 && t > STOPS[s + 1][0]) s++;
  const a = STOPS[s], b = STOPS[s + 1];
  const span = b[0] - a[0], f = span > 0 ? (t - a[0]) / span : 0;
  const r = (a[1] + f * (b[1] - a[1])) | 0;
  const g = (a[2] + f * (b[2] - a[2])) | 0;
  const bl = (a[3] + f * (b[3] - a[3])) | 0;
  lut[i] = (255 << 24) | (bl << 16) | (g << 8) | r;
  lutCss.push([r, g, bl]);
}

// Scale bar: hot at the top, like the device.
{
  const bar = document.getElementById("bar"), bctx = bar.getContext("2d");
  const id = bctx.createImageData(1, 256);
  new Uint32Array(id.data.buffer).set(Uint32Array.from({ length: 256 }, (_, i) => lut[255 - i]));
  bctx.putImageData(id, 0, 0);
}

// ---- Catmull-Rom maps, same construction as buildMaps(): clamp, then flip.
const xs = new Int32Array(OW * 4), xw = new Float32Array(OW * 4);
const ys = new Int32Array(OH * 4), yw = new Float32Array(OH * 4);
let mapFlags = -1;

function buildAxis(len, flip, idx, wt) {
  for (let o = 0; o < len * S; o++) {
    const f = (o + 0.5) / S - 0.5, i = Math.floor(f), t = f - i;
    const t2 = t * t, t3 = t2 * t;
    const w = [0.5 * (-t3 + 2 * t2 - t), 0.5 * (3 * t3 - 5 * t2 + 2),
               0.5 * (-3 * t3 + 4 * t2 + t), 0.5 * (t3 - t2)];
    for (let k = 0; k < 4; k++) {
      let s = Math.min(len - 1, Math.max(0, i - 1 + k));
      if (flip) s = len - 1 - s;
      idx[o * 4 + k] = s;
      wt[o * 4 + k] = w[k];
    }
  }
}
function ensureMaps(flags) {
  if (flags === mapFlags) return;
  buildAxis(W, !!(flags & 1), xs, xw);
  buildAxis(H, !!(flags & 2), ys, yw);
  mapFlags = flags;
}

// ---- Rendering.
const canvas = document.getElementById("img");
const ctx = canvas.getContext("2d");
const image = ctx.createImageData(OW, OH);
const pix = new Uint32Array(image.data.buffer);
const line = new Float32Array(W);

function render(field, lo, hi) {
  const scale = 255 / (hi - lo);
  for (let oy = 0; oy < OH; oy++) {
    const q = oy * 4;
    const r0 = ys[q] * W, r1 = ys[q + 1] * W, r2 = ys[q + 2] * W, r3 = ys[q + 3] * W;
    const w0 = yw[q], w1 = yw[q + 1], w2 = yw[q + 2], w3 = yw[q + 3];
    for (let j = 0; j < W; j++) {
      line[j] = w0 * field[r0 + j] + w1 * field[r1 + j] + w2 * field[r2 + j] + w3 * field[r3 + j];
    }
    const row = oy * OW;
    for (let ox = 0; ox < OW; ox++) {
      const p = ox * 4;
      const v = xw[p] * line[xs[p]] + xw[p + 1] * line[xs[p + 1]] +
                xw[p + 2] * line[xs[p + 2]] + xw[p + 3] * line[xs[p + 3]];
      let i = ((v - lo) * scale) | 0;
      if (i < 0) i = 0; else if (i > 255) i = 255;
      pix[row + ox] = lut[i];
    }
  }
  ctx.putImageData(image, 0, 0);

  // Centre mark, at the same place as drawCentreMark() (scaled 2x).
  ctx.fillStyle = "#fff";
  ctx.fillRect(OW / 2 - 14, OH / 2, 30, 2);
  ctx.fillRect(OW / 2, OH / 2 - 14, 2, 30);

  if (cursor) {
    ctx.strokeStyle = "#fff";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(cursor.x, cursor.y, 7, 0, Math.PI * 2);
    ctx.stroke();
  }
}

// Interpolated temperature at an output pixel, same maths as the render.
function sampleAt(field, ox, oy) {
  const p = ox * 4, q = oy * 4;
  let v = 0;
  for (let k = 0; k < 4; k++) {
    const r = ys[q + k] * W;
    const h = xw[p] * field[r + xs[p]] + xw[p + 1] * field[r + xs[p + 1]] +
              xw[p + 2] * field[r + xs[p + 2]] + xw[p + 3] * field[r + xs[p + 3]];
    v += yw[q + k] * h;
  }
  return v;
}

// ---- UI state.
const $ = (id) => document.getElementById(id);
const fmt = (v) => (Number.isFinite(v) ? v.toFixed(1) : "--");
let latest = null, drawn = null, paused = false, cursor = null, pending = false;

function setState(cls, text) {
  $("dot").className = "dot " + cls;
  $("state").textContent = text;
}

function updateReadouts(f) {
  $("hi").textContent = fmt(f.hi);
  $("lo").textContent = fmt(f.lo);
  $("centre").textContent = fmt(f.centre);
  $("amb").textContent = fmt(f.ta);
  $("span").textContent = fmt(f.hi - f.lo);
  if (cursor) {
    $("cursor").textContent = fmt(sampleAt(f.field, cursor.x, cursor.y));
  } else {
    $("cursor").textContent = "--";
  }
}

function frameLoop() {
  pending = false;
  const f = paused ? drawn : latest;
  if (!f) return;
  ensureMaps(f.flags);
  render(f.field, f.lo, f.hi);
  updateReadouts(f);
  drawn = f;
}
function schedule() {
  if (!pending) { pending = true; requestAnimationFrame(frameLoop); }
}

function pointerAt(ev) {
  const r = canvas.getBoundingClientRect();
  const x = Math.floor(((ev.clientX - r.left) / r.width) * OW);
  const y = Math.floor(((ev.clientY - r.top) / r.height) * OH);
  if (x < 0 || y < 0 || x >= OW || y >= OH) return null;
  return { x, y };
}
canvas.addEventListener("pointermove", (ev) => { cursor = pointerAt(ev); schedule(); });
canvas.addEventListener("pointerdown", (ev) => { cursor = pointerAt(ev); schedule(); });
canvas.addEventListener("pointerleave", (ev) => {
  if (ev.pointerType === "mouse") { cursor = null; schedule(); }
});

$("pause").addEventListener("click", () => {
  paused = !paused;
  $("pause").setAttribute("aria-pressed", String(paused));
  $("pause").textContent = paused ? "Resume" : "Pause";
  schedule();
});

$("save").addEventListener("click", () => {
  const ts = new Date().toISOString().replace(/[:.]/g, "-").slice(0, 19);
  canvas.toBlob((blob) => {
    const a = document.createElement("a");
    a.href = URL.createObjectURL(blob);
    a.download = "thermal-" + ts + ".png";
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 1000);
  }, "image/png");
});

// ---- Link.
let ws = null, lastMsg = 0, rxCount = 0, rxRate = 0, lastSeq = -1, dropped = 0, deviceFps = 0;

function parse(buf) {
  if (buf.byteLength < HDR) return null;
  const dv = new DataView(buf);
  const w = dv.getUint16(4, true), h = dv.getUint16(6, true);
  if (w !== W || h !== H || buf.byteLength !== HDR + w * h * 2) return null;
  const raw = new Int16Array(buf, HDR, w * h);
  const field = new Float32Array(w * h);
  for (let i = 0; i < raw.length; i++) field[i] = raw[i] === -32768 ? NaN : raw[i] / 100;
  return {
    seq: dv.getUint32(0, true), flags: dv.getUint8(8),
    lo: dv.getFloat32(12, true), hi: dv.getFloat32(16, true),
    ta: dv.getFloat32(20, true), centre: dv.getFloat32(24, true),
    fps: dv.getFloat32(28, true), field,
  };
}

function connect() {
  setState("wait", "connecting");
  ws = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws");
  ws.binaryType = "arraybuffer";
  ws.onopen = () => { lastMsg = performance.now(); lastSeq = -1; };
  ws.onmessage = (ev) => {
    const f = parse(ev.data);
    if (!f) return;
    if (lastSeq >= 0 && f.seq > lastSeq + 1) dropped += f.seq - lastSeq - 1;
    lastSeq = f.seq;
    lastMsg = performance.now();
    rxCount++;
    deviceFps = f.fps;
    latest = f;
    setState("live", paused ? "paused" : "live");
    if (!paused) schedule();
  };
  ws.onclose = () => { setState("", "offline, retrying"); setTimeout(connect, 1000); };
  ws.onerror = () => ws.close();
}

setInterval(() => {
  rxRate = rxCount; rxCount = 0;
  $("meta").textContent =
    "device " + deviceFps.toFixed(1) + " fps · link " + rxRate + " fps · dropped " + dropped;
  // A socket can stay "open" through a dead AP; force a reconnect if silent.
  if (ws && ws.readyState === WebSocket.OPEN && performance.now() - lastMsg > 3000) {
    setState("wait", "stalled");
    ws.close();
  }
}, 1000);

connect();
</script>
</body>
</html>
)HTML";
