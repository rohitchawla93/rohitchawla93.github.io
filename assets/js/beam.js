/* Virtual modal test: tap a cantilever with an instrumented hammer, measure with an accelerometer, estimate the FRF.
   Euler-Bernoulli beam, six bending modes, uniform modal damping. Both signals carry sensor noise, and the FRF is
   computed from them by FFT (H1 estimator with averaging), not drawn from the formula. SI units throughout. */
function makeBeam() {
  const L = .5, WIDTH = .03, THICK = .005, E = 69e9, RHO = 2700, FS = 8192, N = 32768;
  const mass = RHO * WIDTH * THICK * L, c = Math.sqrt(E * THICK * THICK / 12 / RHO);
  const BL = [1.87510407, 4.69409113, 7.85475744, 10.99554073, 14.13716839, 17.27875953];
  const w = BL.map(b => b * b / L / L * c), f = w.map(v => v / 2 / Math.PI);
  // mode shape, scaled so that its mean square along the beam is 1
  const phi = (n, x) => { const b = BL[n], z = b * x / L, s = (Math.cosh(b) + Math.cos(b)) / (Math.sinh(b) + Math.sin(b)); return Math.cosh(z) - Math.cos(z) - s * (Math.sinh(z) - Math.sin(z)); };
  const TIPS = { soft: .003, medium: .001, hard: .0004 };
  const gauss = () => Math.sqrt(-2 * Math.log(1 - Math.random())) * Math.cos(2 * Math.PI * Math.random());

  function fft(re, im) {
    const n = re.length;
    for (let i = 1, j = 0; i < n; i++) { let b = n >> 1; for (; j & b; b >>= 1) j ^= b; j ^= b; if (i < j) { [re[i], re[j]] = [re[j], re[i]]; [im[i], im[j]] = [im[j], im[i]]; } }
    for (let s = 2; s <= n; s <<= 1) {
      const h = s >> 1, cr = new Float64Array(h), ci = new Float64Array(h); for (let k = 0; k < h; k++) { cr[k] = Math.cos(2 * Math.PI * k / s); ci[k] = -Math.sin(2 * Math.PI * k / s); }
      for (let i = 0; i < n; i += s) for (let k = 0; k < h; k++) { const a = i + k, b = a + h, x = re[b] * cr[k] - im[b] * ci[k], y = re[b] * ci[k] + im[b] * cr[k]; re[b] = re[a] - x; im[b] = im[a] - y; re[a] += x; im[a] += y; }
    }
  }
  // One tap: returns force (N), acceleration (m/s2) and the modal velocities just after the pulse
  function tap(xh, xa, zeta, tip, noise = 1) {
    const F = new Float64Array(N), A = new Float64Array(N), tau = TIPS[tip], peak = 45 * (.75 + Math.random() * .5), SUB = 16, h = 1 / FS / SUB, t0 = 16;
    const force = t => t > 0 && t < tau ? peak * Math.sin(Math.PI * t / tau) : 0, hit = [];
    for (let i = 0; i < N; i++) F[i] = force((i - t0) / FS);
    for (let n = 0; n < 6; n++) {
      const g = phi(n, xh) / mass, p = phi(n, xa), wd = w[n] * Math.sqrt(1 - zeta * zeta), s = zeta * w[n];
      const adv = (q, v, dt) => { const e = Math.exp(-s * dt), C = Math.cos(wd * dt), S = Math.sin(wd * dt); return [e * (q * C + (v + s * q) / wd * S), e * (v * C - (s * v + w[n] * w[n] * q) / wd * S)]; };
      let q = 0, v = 0; const steps = Math.ceil((tau * FS) + 1);
      for (let i = t0; i < N; i++) {
        A[i] += p * (g * F[i] - 2 * s * v - w[n] * w[n] * q);
        if (i < t0 + steps) for (let k = 0; k < SUB; k++) { const j = g * force((i - t0 + (k + .5) / SUB) / FS) * h; [q, v] = adv(q, v + j / 2, h); v += j / 2; }
        else [q, v] = adv(q, v, 1 / FS);
        if (i === t0 + steps) hit[n] = [q, v];
      }
    }
    for (let i = 0; i < N; i++) { F[i] += .02 * noise * gauss(); A[i] += .35 * noise * gauss(); }
    return { F, A, hit, peak, tau, t0 };
  }
  // Averaged spectra: H1 = Sfa / Sff, coherence = |Sfa|^2 / (Sff Saa)
  const M = 1 + Math.floor(2000 * N / FS);
  const blank = () => ({ n: 0, ff: new Float64Array(M), aa: new Float64Array(M), re: new Float64Array(M), im: new Float64Array(M) });
  function average(S, F, A) {
    const re = Float64Array.from(F), im = Float64Array.from(A); fft(re, im);     // two real signals in one transform
    for (let k = 1; k < M; k++) {
      const j = N - k, fr = (re[k] + re[j]) / 2, fi = (im[k] - im[j]) / 2, ar = (im[k] + im[j]) / 2, ai = (re[j] - re[k]) / 2;
      S.ff[k] += fr * fr + fi * fi; S.aa[k] += ar * ar + ai * ai; S.re[k] += fr * ar + fi * ai; S.im[k] += fr * ai - fi * ar;
    }
    S.n++; return S;
  }
  function exact(fr, xh, xa, zeta) {
    const W = 2 * Math.PI * fr; let re = 0, im = 0;
    for (let n = 0; n < 6; n++) { const k = -W * W * phi(n, xh) * phi(n, xa) / mass, a = w[n] * w[n] - W * W, b = 2 * zeta * w[n] * W, d = a * a + b * b; re += k * a / d; im -= k * b / d; }
    return [re, im];
  }
  return { L, WIDTH, THICK, FS, N, M, f, w, phi, tap, blank, average, exact, mass, df: FS / N };
}

if (typeof document !== 'undefined') {
  const $ = id => document.getElementById(id), B = makeBeam(), cv = $('beam'), tv = $('beamtime'), fv = $('frf');
  const STEP = .0125, snap = x => Math.max(STEP * 2, Math.min(B.L, Math.round(x / STEP) * STEP));
  let xa = .5, xh = .3, zeta = .01, tip = 'medium', S = B.blank(), last = null, ring = 99, swing = 0, mode = 0, drag = false, over = null, curve = [], truth = [];
  const PINK = '#b3456a';
  const box = () => { const w = cv.clientWidth; return { l: 58, r: w - 34, y: cv.clientHeight * .46, k: (w - 92) / B.L }; };
  const db = (a, b) => 20 * Math.log10(Math.hypot(a, b) + 1e-9);

  function model() { truth = []; for (let i = 0; i <= 900; i++) { const f = 5 * 400 ** (i / 900); if (f > 2000) break; const [a, b] = B.exact(f, xh, xa, zeta); truth.push([f, db(a, b), Math.atan2(b, a) * 180 / Math.PI]); } }
  function reset() { S = B.blank(); curve = []; last = null; model(); say(); time.paint(); frf.paint(); main.paint(); }
  function strike(x) {
    const at = snap(x); if (Math.abs(at - xh) > 1e-6) { xh = at; S = B.blank(); }
    model(); last = B.tap(xh, xa, zeta, tip); B.average(S, last.F, last.A); ring = 0; main.on = true;
    curve = []; let prev = 0;                  // keep every line at low frequency, thin out where pixels run out
    for (let k = Math.ceil(5 / B.df); k < B.M; k++) { const f = k * B.df; if (f < prev * 1.0016) continue; prev = f; curve.push([f, db(S.re[k] / S.ff[k], S.im[k] / S.ff[k]), Math.atan2(S.im[k], S.re[k]) * 180 / Math.PI, (S.re[k] ** 2 + S.im[k] ** 2) / S.ff[k] / S.aa[k]]); }
    say(); time.paint(); frf.paint(); main.paint();
  }
  function say() {
    const far = `Hammer at ${(xh * 1000).toFixed(0)} mm, accelerometer at ${(xa * 1000).toFixed(0)} mm. `;
    let dull = B.f.slice(0, 5).map((_, n) => n).filter(n => Math.abs(B.phi(n, xa)) < .13 || Math.abs(B.phi(n, xh)) < .13).map(n => n + 1);
    $('beamsay').textContent = far + (S.n ? `${S.n} tap${S.n > 1 ? 's' : ''} averaged. ` : 'Tap the beam to measure. ') + (dull.length ? `${dull.length > 1 ? 'Modes' : 'Mode'} ${dull.join(dull.length > 2 ? ', ' : ' and ')} barely show${dull.length > 1 ? '' : 's'}: the hammer or sensor is near a node.` : '');
  }
  const main = stage(cv, (cx, w, h, col) => {
    const { l, r, y, k } = box(), X = x => l + x * k;
    // rigid clamp with hatching
    cx.strokeStyle = col('ink'); cx.lineWidth = 2; cx.beginPath(); cx.moveTo(l, y - 46); cx.lineTo(l, y + 46); cx.stroke(); cx.lineWidth = 1;
    for (let i = -46; i <= 40; i += 9) { cx.beginPath(); cx.moveTo(l, y + i); cx.lineTo(l - 12, y + i + 10); cx.stroke(); }
    const bend = x => {
      if (mode) return 26 / 2.02 * B.phi(mode - 1, x) * Math.sin(swing);
      if (!last || ring > 6) return 0; let d = 0;
      for (let n = 0; n < 4; n++) d += B.phi(n, x) * last.hit[n][1] / B.w[n] * Math.sin(B.w[n] * ring * .05) * Math.exp(-zeta * B.w[n] * ring * .35);
      return d * 13000;
    };
    if (mode) { cx.strokeStyle = PINK; cx.setLineDash([4, 5]); for (const s of [-1, 1]) { cx.beginPath(); for (let i = 0; i <= 80; i++) cx.lineTo(X(i / 80 * B.L), y - s * 26 / 2.02 * B.phi(mode - 1, i / 80 * B.L)); cx.stroke(); } cx.setLineDash([]); }
    cx.strokeStyle = col('line'); cx.beginPath(); cx.moveTo(l, y); cx.lineTo(r, y); cx.stroke();
    cx.lineCap = 'butt'; cx.strokeStyle = '#5f7f9f'; cx.lineWidth = 9; cx.beginPath(); for (let i = 0; i <= 100; i++) cx.lineTo(X(i / 100 * B.L), y - bend(i / 100 * B.L)); cx.stroke();
    cx.strokeStyle = '#b9cbdd'; cx.lineWidth = 6; cx.stroke(); cx.lineCap = 'round';
    if (mode) { for (let i = 1; i < 400; i++) { const a = i / 400 * B.L, b = (i + 1) / 400 * B.L; if (i > 12 && B.phi(mode - 1, a) * B.phi(mode - 1, b) < 0) { cx.fillStyle = PINK; cx.beginPath(); cx.arc(X(a), y, 5, 0, 7); cx.fill(); } } }
    // accelerometer and its cable
    const ya = y - bend(xa) - 4.5; cx.strokeStyle = col('ink'); cx.lineWidth = 1.6; cx.beginPath(); cx.moveTo(X(xa), ya - 15); cx.bezierCurveTo(X(xa), ya - 48, X(xa) - 60, 26, X(xa) - 100 > l ? X(xa) - 100 : l + 4, 12); cx.stroke();
    cx.fillStyle = col('accent'); cx.fillRect(X(xa) - 8, ya - 13, 16, 13); cx.fillStyle = '#c9a84a'; cx.fillRect(X(xa) - 3, ya - 18, 6, 5);
    cx.fillStyle = col('ink'); cx.font = `600 14px ${col('body')}`; cx.textAlign = xa > .42 ? 'right' : 'left'; cx.fillText('Accelerometer', X(xa) + (xa > .42 ? -14 : 14), ya - 8);
    // hammer: rests at the strike point, swings back just before contact
    const hx = X(over === null ? xh : over), up = ring < .5 ? 34 * Math.min(1, ring * 5) : 34, yh = y - bend(over === null ? xh : over) + 5 + up;
    cx.globalAlpha = .95; cx.strokeStyle = '#8a6a48'; cx.lineWidth = 5; cx.beginPath(); cx.moveTo(hx, yh + 22); cx.lineTo(hx + 62, yh + 40); cx.stroke();
    cx.fillStyle = '#39434f'; cx.fillRect(hx - 8, yh + 8, 16, 27); cx.fillStyle = { soft: '#e08aa2', medium: '#f0f0ea', hard: '#9aa4ae' }[tip]; cx.strokeStyle = '#39434f'; cx.lineWidth = 1; cx.fillRect(hx - 5, yh, 10, 8); cx.strokeRect(hx - 5, yh, 10, 8); cx.globalAlpha = 1;
    // ruler in millimetres
    const b = h - 34; cx.strokeStyle = col('ink'); cx.fillStyle = col('ink'); cx.font = `400 13px ${col('body')}`; cx.textAlign = 'center'; cx.beginPath(); cx.moveTo(l, b); cx.lineTo(r, b);
    for (let i = 0; i <= 20; i++) { const x = X(i * .025); cx.moveTo(x, b); cx.lineTo(x, b - (i % 4 ? 4 : 8)); if (i % 4 === 0) cx.fillText(String(i * 25), x, b + 15); } cx.stroke(); cx.fillText('Position along beam, x (mm)', (l + r) / 2, b + 31);
  }, dt => { ring += dt; swing += dt * 5; });

  const time = stage(tv, (cx, w, h, col) => {
    const half = h / 2, ms = 8, a = axes(cx, { x: 0, y: 0, w, h: half }, { x: [0, ms], y: [-10, 70], xl: 'Time (ms)', yl: 'Force (N)', title: 'Hammer force' }, col);
    const top = last ? last.A.reduce((m, v) => Math.max(m, Math.abs(v)), 0) : 100, lim = [10, 20, 50, 100, 200, 500, 1000, 2000, 5000].find(v => v >= top * 1.02) || 1e4;
    const b = axes(cx, { x: 0, y: half, w, h: half }, { x: [0, 1], y: [-lim, lim], xl: 'Time (s)', yl: 'Acceleration (m/s²)', title: 'Accelerometer', ny: 4 }, col);
    if (!last) return;
    a.clip(() => a.line(Array.from({ length: Math.ceil(ms * B.FS / 1000) + 1 }, (_, i) => [i * 1000 / B.FS, last.F[i]]), PINK));
    b.clip(() => { cx.strokeStyle = col('accent'); cx.lineWidth = 1; cx.beginPath(); const n = B.FS, px = Math.max(1, Math.floor(n / (b.r - b.l) / 2)); for (let i = 0; i < n; i += px) { let lo = 1e9, hi = -1e9; for (let j = i; j < i + px; j++) { lo = Math.min(lo, last.A[j]); hi = Math.max(hi, last.A[j]); } cx.lineTo(b.X(i / n), b.Y(hi)); cx.lineTo(b.X(i / n), b.Y(lo)); } cx.stroke(); });
  });
  const frf = stage(fv, (cx, w, h, col) => {
    const X = [5, 2000], g = { log: true, x: X, xl: 'Frequency (Hz)' }, h1 = h * .5, h2 = h * .25;
    const a = axes(cx, { x: 0, y: 0, w, h: h1 }, { ...g, y: [-40, 80], yl: 'Accelerance (dB re 1 (m/s²)/N)', title: 'Frequency response function', ny: 6 }, col);
    const p = axes(cx, { x: 0, y: h1, w, h: h2 }, { ...g, y: [-180, 180], yt: [-180, -90, 0, 90, 180], yl: 'Phase (°)' }, col);
    const c = axes(cx, { x: 0, y: h1 + h2, w, h: h2 }, { ...g, y: [0, 1.05], yt: Object.assign([0, .5, 1], { dp: 1 }), yl: 'Coherence' }, col);
    a.clip(() => { a.line(truth, col('soft'), 1.5, [5, 4]); a.line(curve, col('accent'), 2); });
    if (curve.length) {
      cx.font = `600 13px ${col('body')}`; cx.textAlign = 'center';
      B.f.slice(0, 6).forEach((f, n) => { const q = curve.filter(v => Math.abs(v[0] / f - 1) < .04).reduce((m, v) => v[1] > m[1] ? v : m, [f, -99]); if (Math.abs(B.phi(n, xa) * B.phi(n, xh)) < .12 || q[1] < -30) return; cx.fillStyle = PINK; cx.fillText(`${q[0].toFixed(q[0] < 100 ? 1 : 0)}`, a.X(q[0]), Math.max(a.t + 13, a.Y(q[1]) - 7)); });
      p.clip(() => { cx.fillStyle = col('accent'); curve.forEach(v => cx.fillRect(p.X(v[0]) - .8, p.Y(v[2]) - .8, 1.8, 1.8)); });
      if (S.n > 1) c.clip(() => c.line(curve.map(v => [v[0], v[3]]), '#0f7a66', 1.5));
    }
    if (S.n < 2) { cx.fillStyle = col('soft'); cx.font = `400 14px ${col('body')}`; cx.textAlign = 'center'; cx.fillText('Needs two or more taps at the same point', (c.l + c.r) / 2, (c.t + c.b) / 2 + 5); }
  });

  const at = e => { const b = box(), q = cv.getBoundingClientRect(); return { x: (e.clientX - q.left - b.l) / b.k, y: e.clientY - q.top - b.y, b }; };
  const near = p => Math.abs(p.x - xa) * p.b.k < 22 && p.y < 4 && p.y > -46;
  cv.addEventListener('pointerdown', e => { const p = at(e); if (near(p)) { drag = true; cv.setPointerCapture(e.pointerId); e.preventDefault(); } });
  cv.addEventListener('pointermove', e => { const p = at(e); if (drag) { const n = snap(p.x); if (n !== xa) { xa = n; $('accel').value = xa * 1000; $('accelval').textContent = (xa * 1000).toFixed(0) + ' mm'; reset(); } } else { over = e.pointerType === 'mouse' && p.x > 0 && p.x < B.L + .01 ? snap(p.x) : null; cv.style.cursor = near(p) ? 'grab' : 'crosshair'; if (!main.on) main.paint(); } });
  cv.addEventListener('pointerleave', () => { over = null; });
  cv.addEventListener('click', e => { if (drag) { drag = false; return; } const p = at(e); if (p.x > 0 && p.x < B.L + .02) { pickMode(0); strike(p.x); } });
  cv.addEventListener('pointercancel', () => { drag = false; });
  cv.addEventListener('keydown', e => { if (e.key === 'ArrowLeft' || e.key === 'ArrowRight') { e.preventDefault(); xh = snap(xh + (e.key === 'ArrowLeft' ? -STEP : STEP)); reset(); } else if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); pickMode(0); strike(xh); } });
  $('tap').addEventListener('click', () => { pickMode(0); strike(xh); });
  $('clear').addEventListener('click', reset);
  $('accel').addEventListener('input', e => { xa = snap(e.target.value / 1000); $('accelval').textContent = (xa * 1000).toFixed(0) + ' mm'; reset(); });
  $('damp').addEventListener('input', e => { zeta = e.target.value / 100; $('dampval').textContent = (+e.target.value).toFixed(1) + '%'; reset(); });
  for (const t of ['soft', 'medium', 'hard']) $('tip' + t).addEventListener('click', () => { tip = t; for (const u of ['soft', 'medium', 'hard']) $('tip' + u).setAttribute('aria-pressed', u === t); reset(); });
  function pickMode(m) { mode = m; $('shape').value = m; if (m) main.on = true; main.paint(); }
  $('shape').addEventListener('change', e => pickMode(+e.target.value));
  model(); strike(.3); strike(.3); strike(.3); ring = 99; if (matchMedia('(prefers-reduced-motion: reduce)').matches) main.on = false;
}
