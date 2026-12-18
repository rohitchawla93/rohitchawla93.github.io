/* Shared by the demos: sharp canvases, and animation only while a canvas is on screen.
   With reduced motion switched on, a demo waits until the visitor starts it. */
function stage(cv, draw, tick) {
  const cx = cv.getContext('2d'), still = matchMedia('(prefers-reduced-motion: reduce)');
  const s = { on: !still.matches, seen: false }; let last = 0;
  s.paint = () => {
    const d = Math.min(devicePixelRatio || 1, 2), w = cv.clientWidth, h = cv.clientHeight;
    if (!w) return;
    if (cv.width !== Math.round(w * d) || cv.height !== Math.round(h * d)) { cv.width = Math.round(w * d); cv.height = Math.round(h * d); }
    cx.setTransform(d, 0, 0, d, 0, 0); cx.clearRect(0, 0, w, h);
    const css = getComputedStyle(document.documentElement);
    cx.lineCap = cx.lineJoin = 'round'; cx.textAlign = 'left'; cx.globalAlpha = 1;
    draw(cx, w, h, n => css.getPropertyValue('--' + n).trim());
  };
  const frame = now => {
    const dt = Math.min(.05, (now - last) / 1000 || 0); last = now;
    if (s.seen && s.on && tick) { tick(dt); s.paint(); }
    requestAnimationFrame(frame);
  };
  const look = new IntersectionObserver(e => { s.seen = e[e.length - 1].isIntersecting; }); look.observe(cv);
  const size = new ResizeObserver(s.paint); size.observe(cv);
  requestAnimationFrame(frame);
  return s;
}

/* Scientific axes: box, ticks, grid, tick numbers, and axis labels with units.
   o: { x:[lo,hi], y:[lo,hi], xl, yl, title, log (x axis), nx, ny }. Returns pixel functions X and Y, plus clip(fn). */
function axes(cx, b, o, col) {
  const l = b.x + 58, r = b.x + b.w - 20, t = b.y + (o.title ? 26 : 10), m = b.y + b.h - 44, [x0, x1] = o.x, [y0, y1] = o.y;
  const X = o.log ? v => l + Math.log(v / x0) / Math.log(x1 / x0) * (r - l) : v => l + (v - x0) / (x1 - x0) * (r - l), Y = v => m - (v - y0) / (y1 - y0) * (m - t);
  const nice = (lo, hi, n) => {
    const raw = (hi - lo) / n, p = 10 ** Math.floor(Math.log10(raw)), s = [1, 2, 2.5, 5, 10].find(k => k * p >= raw * .999) * p, out = [];
    for (let k = Math.ceil(lo / s - 1e-6); k * s <= hi + s * 1e-6; k++) out.push(+(k * s).toPrecision(10)); out.dp = Math.max(0, Math.ceil(-Math.log10(s) - 1e-9) + (Math.abs(s / p - 2.5) < .01 ? 1 : 0)); return out;
  };
  const num = (v, dp) => v.toFixed(dp).replace('-', '−');
  const size = '13px', font = `400 ${size} ${col('body')}`;
  cx.save(); cx.font = font; cx.lineWidth = 1; cx.lineCap = 'butt';
  const yt = o.yt || nice(y0, y1, o.ny || Math.max(2, Math.round((m - t) / 34)));
  for (const v of yt) { const y = Y(v); cx.strokeStyle = '#e3e9f0'; cx.beginPath(); cx.moveTo(l, y); cx.lineTo(r, y); cx.stroke(); cx.strokeStyle = col('ink'); cx.beginPath(); cx.moveTo(l, y); cx.lineTo(l + 5, y); cx.moveTo(r, y); cx.lineTo(r - 5, y); cx.stroke(); cx.fillStyle = col('ink'); cx.textAlign = 'right'; cx.fillText(num(v, yt.dp || 0), l - 6, y + 4.5); }
  const tick = (v, text, big = 5) => { const x = X(v); if (text !== null) { cx.strokeStyle = '#e3e9f0'; cx.beginPath(); cx.moveTo(x, t); cx.lineTo(x, m); cx.stroke(); } cx.strokeStyle = col('ink'); cx.beginPath(); cx.moveTo(x, m); cx.lineTo(x, m - big); cx.moveTo(x, t); cx.lineTo(x, t + big); cx.stroke(); if (text) { cx.fillStyle = col('ink'); cx.textAlign = 'center'; cx.fillText(text, x, m + 16); } };
  if (o.log) { for (let d = 10 ** Math.floor(Math.log10(x0)); d <= x1; d *= 10) for (let k = 1; k < 10; k++) { const v = k * d; if (v < x0 * .999 || v > x1 * 1.001) continue; const named = k === 1 || k === 2 || k === 5; tick(v, named ? String(v) : null, named ? 6 : 3); } }
  else { const xt = nice(x0, x1, o.nx || Math.max(2, Math.round((r - l) / 70))); for (const v of xt) tick(v, num(v, xt.dp)); }
  cx.strokeStyle = col('ink'); cx.strokeRect(l, t, r - l, m - t);
  cx.fillStyle = col('ink'); cx.textAlign = 'center'; cx.font = `400 14px ${col('body')}`; cx.fillText(o.xl, (l + r) / 2, m + 35);
  cx.save(); cx.translate(b.x + 14, (t + m) / 2); cx.rotate(-Math.PI / 2); cx.fillText(o.yl, 0, 0); cx.restore();
  if (o.title) { cx.textAlign = 'left'; cx.font = `600 15px ${col('body')}`; cx.fillText(o.title, l, b.y + 17); }
  cx.restore();
  const clip = fn => { cx.save(); cx.beginPath(); cx.rect(l, t, r - l, m - t); cx.clip(); cx.lineCap = cx.lineJoin = 'round'; fn(); cx.restore(); };
  const line = (pts, c, w = 2, dash = []) => { cx.strokeStyle = c; cx.lineWidth = w; cx.setLineDash(dash); cx.beginPath(); for (const p of pts) cx.lineTo(X(p[0]), Y(p[1])); cx.stroke(); cx.setLineDash([]); };
  return { X, Y, clip, line, l, r, t, b: m };
}
/* Legend inside a plot: items are [label, colour, dashed] */
function legend(cx, x, y, items, col) {
  cx.save(); cx.font = `400 14px ${col('body')}`; cx.textAlign = 'left'; cx.lineWidth = 3;
  const room = cx.canvas.clientWidth - x - 8, full = items.reduce((s, i) => s + 40 + cx.measureText(i[0]).width, -14), k = full > room ? 12 : 20, gap = full > room ? 10 : 14;
  for (const [t, c, d] of items) { cx.strokeStyle = c; cx.setLineDash(d ? [4, 4] : []); cx.beginPath(); cx.moveTo(x, y - 4); cx.lineTo(x + k, y - 4); cx.stroke(); cx.fillStyle = col('ink'); cx.fillText(t, x + k + 6, y + 1); x += k + 6 + gap + cx.measureText(t).width; }
  cx.restore();
}
