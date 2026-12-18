/* Rocket landing in a plane. Thrust acts at the base and can be tilted (gimballed), so the rocket
   balances on its own engine. Mass is constant and drag is ignored. Units: metres, seconds, radians.
   x'' = -T sin(th + d) + wind,  y'' = T cos(th + d) - g,  th'' = -(T l / I) sin d   (T: thrust per unit mass) */
function makeRocket() {
  const G = 9.81, L = 14, ARM = 7, INERTIA = L * L / 12, LEG = 4.2, FOOT = 7.6, TMAX = 21, DMAX = .26, FUEL = 260, DT = 1 / 240, TIME = 14;
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  const c = ARM / INERTIA;
  // LQR: linearise about hover, then iterate the discrete Riccati equation until the gains settle
  function lqr(A, B, Q, R) {
    const n = B.length, h = .02, I = A.map((r, i) => r.map((_, j) => +(i === j)));
    const Ad = A.map((r, i) => r.map((v, j) => I[i][j] + h * v)), Bd = B.map(v => v * h);
    let P = I.map((r, i) => r.map(v => v * Q[i])), K;
    for (let k = 0; k < 4000; k++) {
      const PB = P.map(r => r.reduce((s, v, j) => s + v * Bd[j], 0)), PA = P.map(r => Ad[0].map((_, j) => r.reduce((s, v, m) => s + v * Ad[m][j], 0)));
      const den = R * h + Bd.reduce((s, v, i) => s + v * PB[i], 0);
      K = I[0].map((_, j) => Bd.reduce((s, v, i) => s + v * PA[i][j], 0) / den);
      P = I.map((r, i) => r.map((_, j) => (i === j ? Q[i] * h : 0) + Ad.reduce((s, row, m) => s + row[i] * PA[m][j], 0) - Ad.reduce((s, row, m) => s + row[i] * PB[m], 0) * K[j]));
    }
    return K;
  }
  const KX = lqr([[0, 1, 0, 0], [0, 0, -G, 0], [0, 0, 0, 1], [0, 0, 0, 0]], [0, -G, 0, -c * G], [.004, .01, 1, .5], 8);
  const KY = lqr([[0, 1], [0, 0]], [0, 1], [2, 1], 1);

  const s = { G, L, LEG, FOOT, TMAX, FUEL, DT, KX, KY, mode: 'pid', wind: 0, keys: { l: 0, r: 0, up: 0 }, start: { x: -48, y: 100, vx: 6, vy: -9, th: .16 } };
  s.reset = () => { Object.assign(s, s.start, { om: 0, t: 0, T: 0, d: 0, fuel: FUEL, ix: 0, iy: 0, over: '', hit: null, rest: 0, puff: 0 }); };
  s.fresh = () => { const k = Math.random() < .5 ? -1 : 1; s.start = { x: k * (22 + Math.random() * 28), y: 90 + Math.random() * 14, vx: (Math.random() - .5) * 10, vy: -6 - Math.random() * 6, th: (Math.random() - .5) * .4 }; s.reset(); };

  // Smooth reference over T seconds (sideways finishes first, then straight down): starts at the rocket's own position and speed, ends on the pad at walking pace
  function ref(p0, v0, p1, v1, T) {
    const u = Math.min(1, s.t / T), a = p1 - p0 - v0 * T, b = (v1 - v0) * T;
    const c3 = 10 * a - 4 * b, c4 = -15 * a + 7 * b, c5 = 6 * a - 3 * b;
    if (s.t >= T) return [p1 + v1 * (s.t - T), v1, 0];
    return [p0 + v0 * T * u + c3 * u ** 3 + c4 * u ** 4 + c5 * u ** 5, v0 + (3 * c3 * u ** 2 + 4 * c4 * u ** 3 + 5 * c5 * u ** 4) / T, (6 * c3 * u + 12 * c4 * u ** 2 + 20 * c5 * u ** 3) / T / T];
  }
  function control() {
    let T, d; const i = s.start;
    if (s.mode === 'you') {
      const aim = (s.keys.l - s.keys.r) * .28; T = s.keys.up ? TMAX * .86 : 0;
      d = clamp((9 * (s.th - aim) + 5.5 * s.om) / (c * Math.max(T, 4)), -DMAX, DMAX);
    } else {
      const [xr, vxr, axr] = ref(i.x, i.vx, 0, 0, TIME - 5), [yr, vyr, ayr] = ref(i.y, i.vy, FOOT, -.8, TIME);
      const ex = s.x - xr, ev = s.vx - vxr, ey = yr - s.y, ew = vyr - s.vy;
      if (s.mode === 'pid') {
        s.ix = clamp(s.ix + ex * DT, -60, 60); s.iy = clamp(s.iy + ey * DT, -20, 20);
        const tilt = clamp(.035 * ex + .1 * ev + .004 * s.ix - axr / G, -.4, .4);
        d = (12 * (s.th - tilt) + 6.5 * s.om) / (c * Math.max(5, s.T));
        T = (G + ayr + 1.6 * ey + 2.2 * ew + .5 * s.iy) / Math.max(.7, Math.cos(s.th));
      } else {
        d = -(KX[0] * ex + KX[1] * ev + KX[2] * (s.th + axr / G) + KX[3] * s.om);
        T = (G + ayr + KY[0] * ey + KY[1] * ew) / Math.max(.7, Math.cos(s.th));
      }
    }
    if (s.fuel <= 0) T = 0;
    s.T += clamp(clamp(T, 0, TMAX) - s.T, -60 * DT, 60 * DT); s.d += clamp(clamp(d, -DMAX, DMAX) - s.d, -2.5 * DT, 2.5 * DT);
  }
  s.feet = () => [-1, 1].map(k => [k * LEG * Math.cos(s.th) + FOOT * Math.sin(s.th), k * LEG * Math.sin(s.th) - FOOT * Math.cos(s.th)]);

  s.step = () => {
    if (s.over) return;
    if (!s.hit) control(); else { s.T = 0; s.d = 0; }
    const gust = s.hit ? 0 : s.wind * (1 + .35 * Math.sin(1.3 * s.t) + .2 * Math.sin(3.1 * s.t));
    s.vx += (-s.T * Math.sin(s.th + s.d) + gust) * DT; s.vy += (s.T * Math.cos(s.th + s.d) - G) * DT;
    // below minimum thrust, small side thrusters keep the manual rocket steerable
    const torque = s.mode === 'you' && !s.hit && s.T < 4 ? -c * 4 : -c * s.T;
    s.om += torque * Math.sin(s.d) * DT;
    s.x += s.vx * DT; s.y += s.vy * DT; s.th += s.om * DT; s.t += DT; s.fuel = Math.max(0, s.fuel - s.T * DT);
    for (const [rx, ry] of s.feet()) {
      if (s.y + ry > 0) continue;
      if (!s.hit) {
        s.hit = { v: -s.vy, side: Math.abs(s.vx), tilt: Math.abs(s.th), off: Math.abs(s.x) };
        if (s.hit.v > 6 || s.hit.side > 4 || s.hit.tilt > .4) return end('crash');
      }
      const un = s.vy + s.om * rx, ut = s.vx - s.om * ry;
      if (un < 0) {                            // impact law at the foot: normal bounce plus Coulomb friction
        const e = un < -.4 ? .3 : 0, jn = -(1 + e) * un / (1 + rx * rx / INERTIA), jt = clamp(-ut / (1 + ry * ry / INERTIA), -.7 * jn, .7 * jn);
        s.vx += jt; s.vy += jn; s.om += (rx * jn - ry * jt) / INERTIA;
      }
      s.y -= s.y + ry;
    }
    if (s.hit) {
      if (Math.abs(s.th) > .75) return end('tip');
      s.rest = Math.abs(s.om) < .05 && Math.hypot(s.vx, s.vy) < .25 ? s.rest + DT : 0;
      if (s.rest > .35) return end('landed');
    }
    if (Math.abs(s.x) > 110 || s.y > 160 || Math.abs(s.th) > 1.9) end('lost');
  };
  function end(how) { s.over = how; s.T = 0; s.vx = s.vy = s.om = 0; if (how === 'landed' && s.hit.off > 11) s.over = 'missed'; }
  s.reset(); return s;
}

if (typeof document !== 'undefined') {
  const $ = id => document.getElementById(id), r = makeRocket(), cv = $('rocket'), pv = $('flight');
  const NAMES = { you: 'You', pid: 'PID', lqr: 'LQR' }, HUES = { you: '#b3456a', pid: '#1559b0', lqr: '#0f7a66' };
  const runs = {}; let owed = 0, n = 0, waiting = false;
  const W = 150, TOP = 118, GROUND = 9;

  const say = () => {
    const h = r.hit, d = h && `${h.v.toFixed(1)} m/s down, ${(h.tilt * 180 / Math.PI).toFixed(1)}° tilt, ${h.off.toFixed(1)} m off centre`, who = NAMES[r.mode];
    $('verdict').textContent = waiting ? 'Ready. Hold the engine button to begin.' : r.over === 'landed' ? `${who}: landed. ${d}, ${Math.round(r.fuel / r.FUEL * 100)}% fuel left`
      : r.over === 'missed' ? `${who}: down safely, but missed the pad by ${(h.off - 11).toFixed(0)} m` : r.over === 'crash' ? `${who}: crashed. ${d}` : r.over === 'tip' ? `${who}: touched down, then tipped over`
      : r.over === 'lost' ? `${who}: out of control` : `${who}: height ${Math.max(0, r.y - r.FOOT).toFixed(0)} m, fuel ${Math.round(r.fuel / r.FUEL * 100)}%${r.fuel <= 0 ? ', engine out' : ''}`;
  };
  function launch(mode) {
    if (mode) r.mode = mode; r.reset(); runs[r.mode] = []; owed = n = 0; waiting = r.mode === 'you'; r.keys = { l: 0, r: 0, up: 0 };
    for (const m of ['you', 'pid', 'lqr']) $('fly' + m).setAttribute('aria-pressed', m === r.mode);
    $('pads').hidden = r.mode !== 'you'; main.on = true; say();
    if (waiting) cv.focus({ preventScroll: true });
    main.paint(); side.paint();
  }
  function tick(dt) {
    if (waiting || (r.over && r.puff >= 1)) return;
    if (r.over) { r.puff += dt * 1.2; return; }
    for (owed += dt; owed > r.DT && !r.over; owed -= r.DT) { r.step(); if (n++ % 10 === 0) runs[r.mode].push([r.y - r.FOOT, r.vy, r.t, r.th]); }
    say(); side.paint();
  }
  const main = stage(cv, (cx, w, h, col) => {
    const k = Math.min(w / W, h / TOP), X = x => w / 2 + x * k, Y = y => h - (y + GROUND) * k;
    cx.fillStyle = '#e6f0fb'; cx.fillRect(0, 0, w, h);
    cx.fillStyle = '#cfdcea'; cx.fillRect(0, Y(0), w, h);
    cx.fillStyle = col('band'); cx.fillRect(X(-11), Y(0), 22 * k, 2.2 * k);
    cx.fillStyle = col('soft'); cx.font = `400 15px ${col('body')}`; cx.textAlign = 'center'; cx.fillText('Landing pad', X(0), Math.min(h - 6, Y(-7)));
    if (r.wind) { cx.textAlign = 'left'; const a = r.wind > 0 ? 1 : -1, y0 = 24; cx.fillText('Wind', 14, y0 + 5); cx.strokeStyle = col('soft'); cx.lineWidth = 2.5; const x0 = 56, x1 = x0 + 14 + 22 * Math.abs(r.wind); cx.beginPath(); cx.moveTo(x0, y0); cx.lineTo(x1, y0); const e = a > 0 ? x1 : x0; cx.moveTo(e - 7 * a, y0 - 5); cx.lineTo(e, y0); cx.lineTo(e - 7 * a, y0 + 5); cx.stroke(); }
    // earlier flights as faint trails are in the plot; here only the rocket
    cx.save(); cx.translate(X(r.x), Y(r.y)); cx.rotate(-r.th); cx.scale(k, k);
    if (r.over === 'crash') cx.globalAlpha = Math.max(.25, 1 - r.puff);
    if (r.T > .5) {
      const len = 3 + r.T * .5 * (.9 + Math.random() * .2); cx.save(); cx.translate(0, 7); cx.rotate(-r.d);
      cx.fillStyle = '#f2a65a'; cx.beginPath(); cx.moveTo(-1.1, 0); cx.quadraticCurveTo(-1.5, len * .5, 0, len); cx.quadraticCurveTo(1.5, len * .5, 1.1, 0); cx.fill();
      cx.fillStyle = '#fff3d6'; cx.beginPath(); cx.moveTo(-.6, 0); cx.quadraticCurveTo(-.7, len * .3, 0, len * .6); cx.quadraticCurveTo(.7, len * .3, .6, 0); cx.fill(); cx.restore();
    }
    cx.strokeStyle = col('ink'); cx.lineWidth = .5; cx.beginPath(); for (const a of [-1, 1]) { cx.moveTo(a * 1.3, 3.2); cx.lineTo(a * r.LEG, r.FOOT); cx.moveTo(a * 1.3, 6.2); cx.lineTo(a * r.LEG, r.FOOT); cx.moveTo(a * (r.LEG - .9), r.FOOT); cx.lineTo(a * (r.LEG + .9), r.FOOT); } cx.stroke();
    cx.fillStyle = '#fff'; cx.lineWidth = .35; cx.beginPath(); cx.moveTo(-1.5, 7); cx.lineTo(-1.5, -5); cx.quadraticCurveTo(-1.3, -8, 0, -9.5); cx.quadraticCurveTo(1.3, -8, 1.5, -5); cx.lineTo(1.5, 7); cx.closePath(); cx.fill(); cx.stroke();
    cx.fillStyle = col('accent'); cx.fillRect(-1.5, -3.6, 3, 1.5); cx.fillRect(-1.5, 4.6, 3, .8);
    cx.restore();
    if (r.over === 'crash' && r.puff < 1) { cx.globalAlpha = 1 - r.puff; cx.fillStyle = '#f2a65a'; for (let i = 0; i < 7; i++) { cx.beginPath(); cx.arc(X(r.x + Math.cos(i * .9) * 9 * r.puff), Y(4 + Math.abs(Math.sin(i * .9)) * 12 * r.puff), (2 + 4 * r.puff) * k, 0, 7); cx.fill(); } cx.globalAlpha = 1; }
  }, tick);

  const side = stage(pv, (cx, w, h, col) => {
    cx.font = `400 15px ${col('body')}`;
    const panel = (y0, ht, name, x, y, xl, zero) => {
      const l = 10, rr = w - 10, t = y0 + 26, b = y0 + ht - 22;
      cx.fillStyle = col('ink'); cx.fillText(name, l, y0 + 16); cx.strokeStyle = col('line'); cx.lineWidth = 1; cx.strokeRect(l, t, rr - l, b - t);
      const Z = t + zero * (b - t); cx.beginPath(); cx.moveTo(l, Z); cx.lineTo(rr, Z); cx.stroke();
      cx.fillStyle = col('soft'); cx.textAlign = 'right'; cx.fillText(xl, rr, b + 17); cx.textAlign = 'left';
      cx.save(); cx.beginPath(); cx.rect(l, t, rr - l, b - t); cx.clip();
      for (const m in runs) { cx.globalAlpha = m === r.mode ? 1 : .55; cx.strokeStyle = HUES[m]; cx.lineWidth = m === r.mode ? 3 : 2; cx.beginPath(); runs[m].forEach(p => cx.lineTo(l + x(p) * (rr - l), t + y(p) * (b - t))); cx.stroke(); }
      cx.restore(); cx.globalAlpha = 1;
    };
    const half = (h - 26) / 2;
    panel(26, half, 'Descent speed against height', p => 1 - p[0] / 110, p => .08 + -p[1] / 34, 'Height falls to the pad', .08);
    panel(26 + half, half, 'Tilt over time', p => p[2] / 20, p => .5 - p[3] / 1, 'Time', .5);
    let x = 10; for (const m in runs) { cx.fillStyle = HUES[m]; cx.fillRect(x, 8, 16, 5); cx.fillStyle = col('ink'); cx.fillText(NAMES[m], x + 22, 16); x += 76; }
  });

  for (const m of ['you', 'pid', 'lqr']) $('fly' + m).addEventListener('click', () => launch(m));
  const wipe = () => { for (const m in runs) delete runs[m]; };
  $('again').addEventListener('click', () => { wipe(); r.fresh(); launch(); });
  $('wind').addEventListener('input', e => { r.wind = +e.target.value; $('windval').textContent = r.wind ? `${Math.abs(r.wind).toFixed(1)} ${r.wind > 0 ? 'right' : 'left'}` : 'none'; wipe(); launch(); });
  const press = (k, on) => { if (r.mode !== 'you') return; if (on && r.over) { launch('you'); return; } if (on && waiting && k === 'up') waiting = false; r.keys[k] = +on; };
  const KEY = { ArrowLeft: 'l', ArrowRight: 'r', ArrowUp: 'up', ' ': 'up' };
  cv.addEventListener('keydown', e => { if (KEY[e.key] && r.mode === 'you') { e.preventDefault(); if (!e.repeat) press(KEY[e.key], true); } });
  cv.addEventListener('keyup', e => { if (KEY[e.key]) r.keys[KEY[e.key]] = 0; });
  cv.addEventListener('blur', () => { r.keys = { l: 0, r: 0, up: 0 }; });
  for (const [id, k] of [['goleft', 'l'], ['gofire', 'up'], ['goright', 'r']]) {
    const b = $(id); b.addEventListener('pointerdown', e => { e.preventDefault(); b.setPointerCapture(e.pointerId); press(k, true); });
    for (const ev of ['pointerup', 'pointercancel']) b.addEventListener(ev, () => { r.keys[k] = 0; });
    b.addEventListener('contextmenu', e => e.preventDefault());
  }
  const quiet = !main.on; launch('pid'); if (quiet) main.on = false;
}
