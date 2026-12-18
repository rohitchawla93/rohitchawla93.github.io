/* Quadcopter with the cascaded controller used on real flight controllers:
   position P -> velocity PI -> attitude P -> body-rate P -> four motors.
   Rigid body with quaternion attitude, first-order motors and linear drag. SI units, z up, x forward, y left. */
function makeDrone() {
  const G = 9.81, M = 1, J = [.0102, .0102, .0185], ARM = .16, KM = .016, TMAX = 6, LAG = .04, DT = 1 / 500, BOX = 1.7, HMAX = 2.4;
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v)), wrap = a => a - 2 * Math.PI * Math.round(a / 2 / Math.PI);
  // motors: front-left, front-right, rear-right, rear-left; spin directions alternate so that yaw torque can cancel
  const POS = [[1, 1], [1, -1], [-1, -1], [-1, 1]].map(p => p.map(v => v * ARM * Math.SQRT1_2)), SPIN = [-1, 1, -1, 1];
  const s = { G, M, TMAX, DT, BOX, HMAX, POS, SPIN, ARM, mode: 'hold', goal: [0, 0, 1.2], yawGoal: 0, stick: { roll: 0, pitch: 0, yaw: 0, climb: 0 } };
  s.reset = () => Object.assign(s, { p: [-1, -.8, .6], v: [0, 0, 0], q: [1, 0, 0, 0], w: [0, 0, 0], u: [0, 0, 0, 0].map(() => M * G / 4), iv: [0, 0, 0], t: 0, gust: 0, gdir: [1, 0, 0], ref: [0, 0, 0], yawGoal: 0 });
  const rot = ([w, x, y, z]) => [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]];
  s.rot = rot;
  s.angles = () => { const R = rot(s.q); return [Math.atan2(R[2][1], R[2][2]), Math.asin(clamp(-R[2][0], -1, 1)), Math.atan2(R[1][0], R[0][0])]; };
  s.path = t => { const a = 2 * Math.PI * t / 9; return [1.25 * Math.sin(a), .85 * Math.sin(2 * a), 1.25 + .3 * Math.sin(a), a]; };
  function control() {
    let goal = s.goal, ff = [0, 0, 0];
    if (s.mode === 'eight') { const a = s.path(s.t), b = s.path(s.t + .01); goal = a.slice(0, 3); ff = [0, 1, 2].map(k => (b[k] - a[k]) / .01); }
    s.now = goal;
    let vd = [0, 1, 2].map(k => ff[k] + 1.8 * (goal[k] - s.p[k])); const sp = Math.hypot(vd[0], vd[1]); if (sp > 2.2) { vd[0] *= 2.2 / sp; vd[1] *= 2.2 / sp; } vd[2] = clamp(vd[2], -1.2, 1.5);
    const [roll, pitch, yaw] = s.angles(), you = s.mode === 'you'; let a;
    if (you) { vd[2] = s.p[2] > HMAX && s.stick.climb > 0 || s.p[2] < .25 && s.stick.climb < 0 ? 0 : 1.2 * s.stick.climb; s.yawGoal = wrap(s.yawGoal + 1.6 * s.stick.yaw * DT); }
    for (let k = 0; k < 3; k++) s.iv[k] = you && k < 2 ? 0 : clamp(s.iv[k] + 1.2 * (vd[k] - s.v[k]) * DT, -3, 3);
    a = [0, 1, 2].map(k => 3.6 * (vd[k] - s.v[k]) + s.iv[k]);
    const cy = Math.cos(yaw), sy = Math.sin(yaw); let pd, rd;
    if (you) {
      pd = .38 * s.stick.pitch; rd = .38 * s.stick.roll;
      // the cage: near an edge, the autopilot takes over the outward direction
      const push = [0, 1].map(k => Math.abs(s.p[k] + .35 * s.v[k]) > BOX ? 3 * (Math.sign(s.p[k]) * BOX - s.p[k]) - 2.6 * s.v[k] : null);
      if (push[0] !== null || push[1] !== null) { const ax = push[0] ?? G * (pd * cy + rd * sy), ay = push[1] ?? G * (pd * sy - rd * cy); pd = (ax * cy + ay * sy) / G; rd = (ax * sy - ay * cy) / G; }
    } else { pd = (a[0] * cy + a[1] * sy) / G; rd = (a[0] * sy - a[1] * cy) / G; }
    pd = clamp(pd, -.5, .5); rd = clamp(rd, -.5, .5); s.ref = [rd, pd, s.yawGoal];
    const T = clamp(M * (G + a[2]) / Math.max(.6, Math.cos(roll) * Math.cos(pitch)), .8, 4 * TMAX * .85);
    const e = [9 * (rd - roll), 9 * (pd - pitch), 3 * clamp(wrap(s.yawGoal - yaw), -.6, .6)];
    const tq = [0, 1, 2].map(k => J[k] * [22, 22, 9][k] * (e[k] - s.w[k])); tq[2] = clamp(tq[2], -.06, .06);
    // mixer: solve thrust and three torques for the four motors
    const l = ARM * Math.SQRT1_2; return POS.map((p, i) => clamp(T / 4 + tq[0] * Math.sign(p[1]) / 4 / l - tq[1] * Math.sign(p[0]) / 4 / l + tq[2] * SPIN[i] / 4 / KM, 0, TMAX));
  }
  s.step = () => {
    const cmd = control(); s.u = s.u.map((u, i) => u + (cmd[i] - u) * DT / LAG);
    const R = rot(s.q), T = s.u.reduce((a, b) => a + b), l = ARM * Math.SQRT1_2;
    const tq = [0, 0, 0]; POS.forEach((p, i) => { tq[0] += p[1] * s.u[i]; tq[1] -= p[0] * s.u[i]; tq[2] += SPIN[i] * KM * s.u[i]; });
    s.gust = Math.max(0, s.gust - DT); const g = s.gust > 0 ? 7 * Math.sin(Math.PI * Math.min(1, s.gust / .6)) : 0;
    if (g) { tq[0] += .05 * s.gdir[1] * g / 7; tq[1] -= .05 * s.gdir[0] * g / 7; }
    for (let k = 0; k < 3; k++) { s.v[k] += (R[k][2] * T / M - (k === 2 ? G : 0) - .25 * s.v[k] + g * s.gdir[k]) * DT; s.p[k] += s.v[k] * DT; }
    const [p, q, r] = s.w; s.w = [p + (tq[0] - (J[2] - J[1]) * q * r) / J[0] * DT, q + (tq[1] - (J[0] - J[2]) * p * r) / J[1] * DT, r + (tq[2] - (J[1] - J[0]) * p * q) / J[2] * DT];
    const [a, b, c, d] = s.q, [x, y, z] = s.w, h = DT / 2; const n = [a - h * (b * x + c * y + d * z), b + h * (a * x + c * z - d * y), c + h * (a * y - b * z + d * x), d + h * (a * z + b * y - c * x)], m = Math.hypot(...n); s.q = n.map(v => v / m);
    if (s.p[2] < .06) { s.p[2] = .06; s.v[2] = Math.max(0, s.v[2]); }
    s.t += DT;
  };
  s.hit = () => { const a = Math.random() * 6.283; s.gdir = [Math.cos(a), Math.sin(a), 0]; s.gust = .6; };
  s.reset(); return s;
}
if (typeof document !== 'undefined') {
  const $ = id => document.getElementById(id), d = makeDrone(), cv = $('drone'), T = window.THREE, D = 180 / Math.PI;
  const ANG = ['#b3456a', '#0f7a66', '#1559b0'], MOT = ['#14202e', '#4aa3df', '#d08a1d', '#8a5fc0'], keys = new Set();
  let owed = 0, n = 0, log = [], trail = [], body, props = [], bars = [], goal, path, route, shown = 0;
  const world = stage3d(cv, { eye: [-4.5, -3, 2.9], look: [0, 0, .8], size: 2, grid: .5, tick });
  if (world) {
    const { scene, mat, mesh } = world, HALF = Math.PI / 2, dark = mat('#2b323b', .55), blue = mat('#1559b0', .45), pale = mat('#dfe6ee', .4);
    body = new T.Group(); scene.add(body); const K = new T.Group(); K.scale.setScalar(1.9); body.add(K);      // drawn larger than life so that its tilt is easy to see
    mesh(new T.BoxGeometry(.13, .08, .035), pale, K); mesh(new T.BoxGeometry(.07, .05, .02), blue, K, [-.01, 0, .026]); mesh(new T.SphereGeometry(.018, 20, 14), dark, K, [.068, 0, -.012]);
    d.POS.forEach(([x, y], i) => {
      const a = Math.atan2(y, x); mesh(new T.BoxGeometry(d.ARM, .014, .011), dark, K, [x / 2, y / 2, 0], [0, 0, a]); mesh(new T.CylinderGeometry(.014, .016, .03, 20), dark, K, [x, y, .012], [HALF, 0, 0]);
      mesh(new T.CylinderGeometry(.004, .004, .05, 8), dark, K, [x, y, -.025], [HALF, 0, 0]);
      const p = new T.Group(); p.position.set(x, y, .032); K.add(p); props.push(p); for (const s of [0, Math.PI]) { const b = mesh(new T.BoxGeometry(.066, .011, .002), mat(i === 0 || i === 1 ? '#b3456a' : '#39434f', .5), p); b.position.set(.034 * Math.cos(s), .034 * Math.sin(s), 0); b.rotation.z = s; }
      const disc = new T.Mesh(new T.CircleGeometry(.07, 40), new T.MeshBasicMaterial({ color: i < 2 ? '#b3456a' : '#39434f', transparent: true, opacity: .16, side: T.DoubleSide, depthWrite: false })); p.add(disc);
      const bar = new T.Mesh(new T.CylinderGeometry(.005, .005, 1, 10), new T.MeshBasicMaterial({ color: MOT[i] })); bar.rotation.x = HALF; bar.position.set(x, y, 0); K.add(bar); bars.push(bar);
    });
    world.triad(body, .42);
    goal = new T.Group(); const pink = new T.MeshBasicMaterial({ color: '#b3456a' }); goal.add(new T.Mesh(new T.TorusGeometry(.12, .008, 10, 48), pink)); goal.post = new T.Mesh(new T.CylinderGeometry(.005, .005, 1, 8), pink); goal.post.rotation.x = HALF; goal.add(goal.post); scene.add(goal);
    path = world.line('#1559b0', 3); route = world.line('#8a94a0', 2, .05); route.set(Array.from({ length: 121 }, (_, i) => d.path(i * 9 / 120).slice(0, 3))); route.visible = false;
  }
  function tick(dt) {
    const has = k => +keys.has(k);
    if (d.mode === 'you' && keys.size) d.stick = { pitch: has('ArrowUp') - has('ArrowDown'), roll: has('ArrowRight') - has('ArrowLeft'), climb: has('w') - has('s'), yaw: has('a') - has('d') };
    for (owed += dt; owed > d.DT; owed -= d.DT) { d.step(); if (n++ % 15 === 0) { const a = d.angles(); log.push([d.t, ...a.map(v => v * D), ...d.u, d.ref[0] * D, d.ref[1] * D]); if (log.length > 340) log.shift(); } }
    trail.push([...d.p]); if (trail.length > 260) trail.shift(); show(dt);
  }
  function show(dt) {
    body.position.set(...d.p); body.quaternion.set(d.q[1], d.q[2], d.q[3], d.q[0]); path.set(trail);
    props.forEach((p, i) => { p.rotation.z += d.SPIN[i] * -dt * 46; const u = Math.max(.01, d.u[i] * .05); bars[i].scale.y = u; bars[i].position.z = .035 + u / 2; });
    goal.visible = d.mode === 'hold'; goal.position.set(...d.goal); goal.post.scale.y = d.goal[2]; goal.post.position.z = -d.goal[2] / 2; route.visible = d.mode === 'eight';
    if ((shown += dt) > .05) { shown = 0; side.paint(); say(); }
    for (const [id, x, y] of [['lstick', -d.stick.yaw, d.stick.climb], ['rstick', d.stick.roll, d.stick.pitch]]) $(id).firstElementChild.style.transform = `translate(${x * 38}px,${-y * 38}px)`;
  }
  const say = () => { const e = d.now ? Math.hypot(...d.p.map((v, k) => v - d.now[k])) : 0, sp = Math.hypot(...d.v); $('dronesay').textContent = d.mode === 'you' ? `You: height ${d.p[2].toFixed(2)} m, speed ${sp.toFixed(1)} m/s` : `${d.mode === 'eight' ? 'Figure of eight' : 'Autopilot'}: ${(e * 100).toFixed(0)} cm from target, speed ${sp.toFixed(1)} m/s${d.gust > 0 ? ', gust!' : ''}`; };
  const side = stage($('attitude'), (cx, w, h, col) => {
    const half = (h - 40) / 2, t1 = Math.max(10, d.t), x = [t1 - 10, t1];
    legend(cx, 58, 16, [['Roll', ANG[0]], ['Pitch', ANG[1]], ['Yaw', ANG[2]]], col); if (w > 400) legend(cx, 250, 16, [['Command', col('soft'), 1]], col);
    const top = Math.max(20, ...log.map(v => Math.max(Math.abs(v[1]), Math.abs(v[2]), Math.abs(v[3])))), A = top > 90 ? 180 : top > 45 ? 90 : top > 30 ? 45 : 30;
    const a = axes(cx, { x: 0, y: 18, w, h: half }, { x, y: [-A, A], yt: A === 45 ? [-45, -30, -15, 0, 15, 30, 45] : [-A, -A / 2, 0, A / 2, A], xl: 'Time (s)', yl: 'Attitude (°)' }, col);
    const y2 = 22 + half; legend(cx, 58, y2 + 14, [['M1', MOT[0]], ['M2', MOT[1]], ['M3', MOT[2]], ['M4', MOT[3]]], col);
    const b = axes(cx, { x: 0, y: y2 + 14, w, h: half }, { x, y: [0, 6], xl: 'Time (s)', yl: 'Motor thrust (N)', ny: 3 }, col);
    a.clip(() => { for (const k of [0, 1]) a.line(log.map(v => [v[0], v[8 + k]]), col('soft'), 1.3, [4, 4]); ANG.forEach((c, i) => { let part = []; log.forEach((v, j) => { if (j && Math.abs(v[i + 1] - log[j - 1][i + 1]) > 180) { a.line(part, c); part = []; } part.push([v[0], v[i + 1]]); }); a.line(part, c); }); });
    b.clip(() => MOT.forEach((c, i) => b.line(log.map(v => [v[0], v[4 + i]]), c, 1.8)));
  });
  function mode(m) {
    if (d.mode === 'eight') d.yawGoal = d.angles()[2]; if (m === 'you') { d.yawGoal = d.angles()[2]; cv.focus({ preventScroll: true }); } if (m === 'eight') { log = []; d.t = 0; trail = []; }
    d.mode = m; d.stick = { roll: 0, pitch: 0, yaw: 0, climb: 0 }; keys.clear(); world.on = true; $('sticks').hidden = m !== 'you';
    for (const k of ['hold', 'eight', 'you']) $('d' + k).setAttribute('aria-pressed', k === m);
  }
  if (world) {
    for (const k of ['hold', 'eight', 'you']) $('d' + k).addEventListener('click', () => mode(k));
    $('gust').addEventListener('click', () => { world.on = true; d.hit(); });
    world.onpick(e => { if (d.mode === 'you') return; const p = world.pick(e, 0); if (!p) return; const z = +$('dz').value; d.goal = [Math.max(-1.7, Math.min(1.7, p[0])), Math.max(-1.7, Math.min(1.7, p[1])), z]; mode('hold'); });
    $('dz').addEventListener('input', e => { $('dzval').textContent = (+e.target.value).toFixed(1) + ' m'; d.goal[2] = +e.target.value; world.on = true; });
    $('dyaw').addEventListener('input', e => { $('dyawval').textContent = e.target.value.replace('-', '−') + '°'; d.yawGoal = e.target.value / D; world.on = true; });
    const name = e => e.key.length === 1 ? e.key.toLowerCase() : e.key, USED = ['w', 'a', 's', 'd', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'];
    cv.addEventListener('keydown', e => { if (d.mode === 'you' && USED.includes(name(e)) && !e.ctrlKey && !e.metaKey) { e.preventDefault(); keys.add(name(e)); } });
    const let_go = () => { if (!keys.size) d.stick = { roll: 0, pitch: 0, yaw: 0, climb: 0 }; }; cv.addEventListener('keyup', e => { if (keys.delete(name(e))) let_go(); }); cv.addEventListener('blur', () => { if (keys.size) { keys.clear(); let_go(); } });
    for (const [id, fx, fy] of [['lstick', v => { d.stick.yaw = -v; }, v => { d.stick.climb = v; }], ['rstick', v => { d.stick.roll = v; }, v => { d.stick.pitch = v; }]]) {
      const b = $(id), move = e => { const r = b.getBoundingClientRect(), x = (e.clientX - r.left - r.width / 2) / 42, y = -(e.clientY - r.top - r.height / 2) / 42, k = Math.max(1, Math.hypot(x, y)); fx(x / k); fy(y / k); };
      b.addEventListener('pointerdown', e => { e.preventDefault(); b.setPointerCapture(e.pointerId); move(e); }); b.addEventListener('pointermove', e => { if (b.hasPointerCapture(e.pointerId)) move(e); });
      for (const ev of ['pointerup', 'pointercancel']) b.addEventListener(ev, () => { fx(0); fy(0); });
    }
    d.goal = [.5, .4, 1.2]; show(0); say(); if (!world.on) { for (let i = 0; i < 2500; i++) tick(d.DT); }
  }
}
