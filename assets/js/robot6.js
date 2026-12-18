/* Six-axis arm. Pick a point and it moves there, tool pointing down.
   Geometry: Denavit-Hartenberg parameters with the proportions of a UR5e-class arm (metres).
   Inverse kinematics: damped least squares on position and tool direction. */
function makeArm() {
  const D = [.1625, 0, 0, .1333, .0997, .0996], A = [0, -.425, -.3922, 0, 0, 0], AL = [Math.PI / 2, 0, 0, Math.PI / 2, -Math.PI / 2, 0];
  const add = (a, b, k = 1) => [a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const norm = a => Math.hypot(...a);

  function fk(q) {
    let X = [1, 0, 0], Y = [0, 1, 0], Z = [0, 0, 1], p = [0, 0, 0]; const o = [p], z = [Z];
    for (let i = 0; i < 6; i++) {
      const c = Math.cos(q[i]), s = Math.sin(q[i]), ca = Math.cos(AL[i]), sa = Math.sin(AL[i]);
      const X1 = add([0, 0, 0].map((_, k) => c * X[k]), Y, s), Y1 = add([0, 0, 0].map((_, k) => -s * X[k]), Y, c);
      p = add(add(p, Z, D[i]), X1, A[i]);
      const Y2 = add(Y1.map(v => v * ca), Z, sa), Z2 = add(Z.map(v => v * ca), Y1, -sa);
      X = X1; Y = Y2; Z = Z2; o.push(p); z.push(Z);
    }
    return { o, z, X, Y, p };
  }
  function solve(M, b) {                      // Gaussian elimination, n by n
    const n = b.length, m = M.map((r, i) => [...r, b[i]]);
    for (let i = 0; i < n; i++) {
      let k = i; for (let j = i + 1; j < n; j++) if (Math.abs(m[j][i]) > Math.abs(m[k][i])) k = j;
      [m[i], m[k]] = [m[k], m[i]];
      for (let j = i + 1; j < n; j++) { const f = m[j][i] / m[i][i]; for (let l = i; l <= n; l++) m[j][l] -= f * m[i][l]; }
    }
    const x = []; for (let i = n - 1; i >= 0; i--) { let s = m[i][n]; for (let j = i + 1; j < n; j++) s -= m[i][j] * x[j]; x[i] = s / m[i][i]; }
    return x;
  }
  function ik(t, seed, rounds = 150) {
    const q = [...seed];
    for (let n = 0; n < rounds; n++) {
      const f = fk(q), e = add(t, f.p, -1), w = cross(f.z[6], [0, 0, -1]);
      const err = [...e, w[0] * .3, w[1] * .3], size = norm(e);
      if (size < 2e-4 && Math.hypot(w[0], w[1]) < 2e-3 && f.z[6][2] < 0) return q;
      const J = [0, 1, 2, 3, 4].map(() => []);
      for (let i = 0; i < 6; i++) { const v = cross(f.z[i], add(f.p, f.o[i], -1)); for (let k = 0; k < 3; k++) J[k][i] = v[k]; J[3][i] = f.z[i][0] * .3; J[4][i] = f.z[i][1] * .3; }
      const M = J.map((r, a) => J.map((s, b) => r.reduce((t, v, i) => t + v * s[i], a === b ? 1e-5 : 0)));
      const y = solve(M, err);
      for (let i = 0; i < 6; i++) q[i] += Math.max(-.25, Math.min(.25, J.reduce((t, r, k) => t + r[i] * y[k], 0)));
    }
    return null;
  }
  const HOME = [0, -1.75, -1.75, -1.2, Math.PI / 2, 0];
  // Same elbow-up posture every time, with the base turned towards the target
  function reach(t, from) {
    const h = fk(HOME).p, seed = [...HOME]; seed[0] = Math.atan2(t[1], t[0]) - Math.atan2(h[1], h[0]);
    const q = ik(t, seed); if (!q) return null;
    for (const i of [0, 5]) q[i] -= 2 * Math.PI * Math.round((q[i] - from[i]) / 2 / Math.PI);
    return q;
  }
  const ease = u => u * u * u * (10 - 15 * u + 6 * u * u);
  const N = 80;
  function joint(q0, t) {
    const q1 = reach(t, q0); if (!q1) return null;
    return Array.from({ length: N + 1 }, (_, i) => q0.map((v, k) => v + (q1[k] - v) * ease(i / N)));
  }
  function line(q0, t) {
    const a = fk(q0).p, out = [q0];
    for (let i = 1; i <= N; i++) {
      const s = ease(i / N), p = add(a.map(v => v * (1 - s)), t, s);
      if (Math.hypot(p[0], p[1]) < .2) return null;
      const q = ik(p, out[i - 1], 40);
      if (!q || q.some((v, k) => Math.abs(v - out[i - 1][k]) > .3) || fk(q).o[2][2] < .1) return null;
      out.push(q);
    }
    return out;
  }
  return { fk, ik, reach, joint, line, HOME, add, N };
}

if (typeof document !== 'undefined') {
  const $ = id => document.getElementById(id), arm = makeArm(), cv = $('six'), pv = $('joints');
  const RMIN = .28, RMAX = .68;
  let q = [...arm.HOME], target = arm.fk(q).p, plan = null, other = null, t = 1, T = 1, mode = 'joint', yaw = -.75, pitch = .42, trail = [];
  const tip = p => arm.fk(p).p;
  let view = {};

  function project(p) {
    const cy = Math.cos(yaw), sy = Math.sin(yaw), cp = Math.cos(pitch), sp = Math.sin(pitch);
    const x = p[0] * cy - p[1] * sy, y = p[0] * sy + p[1] * cy, z = p[2] - .3;
    const depth = 2.7 + y * cp - z * sp, up = z * cp + y * sp, k = view.f / depth;
    return [view.w / 2 + x * k, view.h * .52 - up * k, depth, k];
  }
  function pick(mx, my, h) {                 // where does this pixel meet the plane z = h?
    const a = (mx - view.w / 2) / view.f, b = (view.h * .52 - my) / view.f, cp = Math.cos(pitch), sp = Math.sin(pitch), z = h - .3;
    const y = (b * (2.7 - z * sp) - z * cp) / (sp - b * cp); if (sp - b * cp < .02) return null;
    const x = a * (2.7 + y * cp - z * sp), cy = Math.cos(yaw), sy = Math.sin(yaw);
    return [x * cy + y * sy, -x * sy + y * cy, h];
  }

  function go(p) {
    const r = Math.hypot(p[0], p[1]) || 1e-6, k = Math.max(RMIN, Math.min(RMAX, r)) / r;
    target = [p[0] * k, p[1] * k, p[2]];
    const j = arm.joint(q, target), l = arm.line(q, target);
    plan = mode === 'line' && l ? l : j; other = plan === l ? j : l;
    if (!plan) { $('sixsay').textContent = 'The arm cannot reach that point. Try another.'; return; }
    const turn = Math.max(...q.map((v, i) => Math.abs(plan[arm.N][i] - v)));
    T = Math.max(1.4, turn / .9); t = 0; trail = [tip(q)];
    const far = plan.reduce((s, v, i) => i ? s + Math.hypot(...arm.add(tip(v), tip(plan[i - 1]), -1)) : 0, 0);
    const at = `x ${target[0].toFixed(2)}, y ${target[1].toFixed(2)}, z ${target[2].toFixed(2)} m`;
    $('sixsay').textContent = mode === 'line' && !l ? `No straight line to ${at}: it passes too close to the base. Using a joint move.`
      : `${plan === l ? 'Straight line' : 'Joint move'} to ${at}. Path length ${far.toFixed(2)} m.`;
    main.on = true; side.paint();
  }
  function tick(dt) {
    if (!plan || t >= 1) return;
    t = Math.min(1, t + dt / T);
    const f = t * arm.N, i = Math.min(arm.N - 1, Math.floor(f)), u = f - i;
    q = plan[i].map((v, k) => v + (plan[i + 1][k] - v) * u); trail.push(tip(q)); side.paint();
  }

  const main = stage(cv, (cx, w, h, col) => {
    view = { w, h, f: Math.min(w, h * 1.25) * 1.42 };
    const path = (pts, c, wd, dash = []) => { cx.strokeStyle = c; cx.lineWidth = wd; cx.setLineDash(dash); cx.beginPath(); pts.forEach(p => { const a = project(p); cx.lineTo(a[0], a[1]); }); cx.stroke(); cx.setLineDash([]); };
    const ring = r => Array.from({ length: 73 }, (_, i) => [r * Math.cos(i * Math.PI / 36), r * Math.sin(i * Math.PI / 36), 0]);
    cx.fillStyle = col('tint'); cx.beginPath(); ring(RMAX).forEach(p => { const a = project(p); cx.lineTo(a[0], a[1]); }); cx.fill();
    for (let i = -4; i <= 4; i++) { path([[i * .2, -.8, 0], [i * .2, .8, 0]], col('line'), 1); path([[-.8, i * .2, 0], [.8, i * .2, 0]], col('line'), 1); }
    path(ring(RMAX), col('soft'), 1.2, [4, 5]);

    const f = arm.fk(q), o = f.o, z = f.z, out = arm.add, OFF = .135;
    const P = [o[0], o[1], out(o[1], z[1], OFF), out(o[2], z[1], OFF), out(o[2], z[1], .01), out(o[3], z[1], .01), o[4], o[5], o[6]];
    cx.globalAlpha = .14; path(P.map(p => [p[0], p[1], 0]), col('ink'), 14); cx.globalAlpha = 1;
    // target with a drop line to the floor
    path([target, [target[0], target[1], 0]], '#b3456a', 1.5, [3, 4]);
    if (other) path(other.map(tip), col('soft'), 1.5, [2, 6]);
    if (plan) path(plan.map(tip), col('accent'), 2, [7, 6]);
    if (trail.length > 1) path(trail, col('accent'), 4);

    const parts = [], seg = (a, b, r, c) => parts.push({ d: (project(a)[2] + project(b)[2]) / 2, go() { const p = project(a), s = project(b); cx.strokeStyle = c; cx.lineWidth = r * (p[3] + s[3]); cx.beginPath(); cx.moveTo(p[0], p[1]); cx.lineTo(s[0], s[1]); cx.stroke(); } });
    const ball = (a, r, c) => parts.push({ d: project(a)[2] - .03, go() { const p = project(a); cx.fillStyle = c; cx.beginPath(); cx.arc(p[0], p[1], r * p[3], 0, 7); cx.fill(); } });
    const band = col('band'), acc = col('accent'), pale = '#8fb4de';
    seg(P[0], P[1], .062, band); seg(P[1], P[2], .055, band); seg(P[2], P[3], .045, pale); seg(P[3], P[4], .046, band); seg(P[4], P[5], .036, pale);
    seg(P[5], P[6], .036, band); seg(P[6], P[7], .034, acc); seg(P[7], P[8], .03, band);
    ball(P[2], .056, band); ball(P[3], .048, acc); ball(P[5], .038, acc);
    for (const s of [-1, 1]) { const a = out(o[6], f.X, .028 * s); seg(o[6], a, .012, col('ink')); seg(a, out(a, z[6], .055), .01, col('ink')); }
    parts.sort((a, b) => b.d - a.d).forEach(p => p.go());
    const g = project(target); cx.strokeStyle = '#b3456a'; cx.lineWidth = 2.5; cx.beginPath(); cx.arc(g[0], g[1], 9, 0, 7); cx.moveTo(g[0] - 14, g[1]); cx.lineTo(g[0] + 14, g[1]); cx.moveTo(g[0], g[1] - 14); cx.lineTo(g[0], g[1] + 14); cx.stroke();
  }, tick);

  const names = ['Base', 'Shoulder', 'Elbow', 'Wrist 1', 'Wrist 2', 'Wrist 3'];
  const side = stage(pv, (cx, w, h, col) => {
    const row = h / 6, l = 78, r = w - 58;
    cx.font = `400 15px ${col('body')}`;
    for (let i = 0; i < 6; i++) {
      const y = i * row, vals = plan ? plan.map(p => p[i]) : [q[i], q[i]], lo = Math.min(...vals), hi = Math.max(...vals), mid = (lo + hi) / 2, span = Math.max(hi - lo, .35);
      const Y = v => y + row / 2 - (v - mid) / span * (row - 18), X = u => l + u * (r - l);
      cx.strokeStyle = col('line'); cx.lineWidth = 1; if (i) { cx.beginPath(); cx.moveTo(8, y); cx.lineTo(w - 8, y); cx.stroke(); }
      cx.fillStyle = col('ink'); cx.fillText(names[i], 8, y + row / 2 + 5);
      cx.strokeStyle = col('line'); cx.lineWidth = 2; cx.beginPath(); vals.forEach((v, k) => cx.lineTo(X(k / (vals.length - 1)), Y(v))); cx.stroke();
      if (plan) { cx.strokeStyle = col('accent'); cx.lineWidth = 2.5; cx.beginPath(); for (let k = 0; k <= t * arm.N; k++) cx.lineTo(X(k / arm.N), Y(plan[k][i])); cx.lineTo(X(t), Y(q[i])); cx.stroke(); }
      cx.fillStyle = col('ink'); cx.beginPath(); cx.arc(X(plan ? t : 1), Y(q[i]), 4, 0, 7); cx.fill();
      cx.textAlign = 'right'; cx.fillText(Math.round(q[i] * 180 / Math.PI) + '°', w - 8, y + row / 2 + 5); cx.textAlign = 'left';
    }
  });

  let hold = null;
  cv.addEventListener('pointerdown', e => { hold = { x: e.clientX, y: e.clientY, yaw, pitch, moved: false }; cv.setPointerCapture(e.pointerId); });
  cv.addEventListener('pointermove', e => {
    if (!hold) return; const dx = e.clientX - hold.x, dy = e.clientY - hold.y;
    if (Math.hypot(dx, dy) > 6) hold.moved = true;
    if (hold.moved) { yaw = hold.yaw - dx * .008; pitch = Math.max(.15, Math.min(1.3, hold.pitch + dy * .006)); main.paint(); }
  });
  cv.addEventListener('pointercancel', () => { hold = null; });
  cv.addEventListener('pointerup', e => {
    if (hold && !hold.moved) { const b = cv.getBoundingClientRect(), p = pick(e.clientX - b.left, e.clientY - b.top, +$('high').value); if (p) go(p); }
    hold = null;
  });
  cv.addEventListener('keydown', e => {
    const d = { ArrowLeft: [-.08, 0], ArrowRight: [.08, 0], ArrowUp: [0, .08], ArrowDown: [0, -.08] }[e.key]; if (!d) return;
    e.preventDefault(); const c = Math.cos(yaw), s = Math.sin(yaw); go([target[0] + d[0] * c + d[1] * s, target[1] - d[0] * s + d[1] * c, target[2]]);
  });
  const any = () => { const a = Math.random() * 6.28, r = RMIN + .05 + Math.random() * (RMAX - RMIN - .05), z = .1 + Math.random() * .4; $('high').value = z; $('highval').textContent = z.toFixed(2) + ' m'; go([r * Math.cos(a), r * Math.sin(a), z]); };
  $('any').addEventListener('click', any);
  $('high').addEventListener('input', e => { $('highval').textContent = (+e.target.value).toFixed(2) + ' m'; });
  $('high').addEventListener('change', e => go([target[0], target[1], +e.target.value]));
  for (const m of ['joint', 'line']) $('by' + m).addEventListener('click', () => { mode = m; for (const k of ['joint', 'line']) $('by' + k).setAttribute('aria-pressed', k === m); });
  go([.1, .6, .3]); if (matchMedia('(prefers-reduced-motion: reduce)').matches) { t = 1; q = plan[arm.N]; trail = plan.map(tip); main.on = false; }
}
