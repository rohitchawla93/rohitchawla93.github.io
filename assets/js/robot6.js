/* Six-axis arm. Pick a point and it moves there, tool pointing down.
   Geometry: Denavit-Hartenberg parameters of the Universal Robots UR5e (metres).
   Inverse kinematics: damped least squares on position and tool direction. */
function makeArm() {
  const FLANGE = .0996, TOOL = .13;       // gripper length beyond the flange
  const D = [.1625, 0, 0, .1333, .0997, FLANGE + TOOL], A = [0, -.425, -.3922, 0, 0, 0], AL = [Math.PI / 2, 0, 0, Math.PI / 2, -Math.PI / 2, 0];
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
  return { D, A, AL, TOOL, fk, ik, reach, joint, line, HOME, add, N };
}

if (typeof document !== 'undefined') {
  const $ = id => document.getElementById(id), arm = makeArm(), cv = $('six'), T = window.THREE, RMIN = .28, RMAX = .7;
  const HUES = ['#14202e', '#1559b0', '#4aa3df', '#0f7a66', '#d08a1d', '#b3456a'];
  let q = [...arm.HOME], target = arm.fk(q).p, plan = null, t = 1, dur = 1, mode = 'joint', speeds = [];
  const tip = p => arm.fk(p).p, joints = [], frames = [];
  const world = stage3d(cv, { eye: [1.65, -1.87, 1.36], look: [0, 0, .27], size: .8, grid: .2, tick });

  let done, ahead, rival, goal;
  if (world) {
    const { scene, mat, mesh } = world, HALF = Math.PI / 2;
    // the official UR5e description: joint origins (xyz, rpy) and the offset of each visual mesh
    const load = (name, parent, p, r) => { const g = new T.Group(); g.position.set(...p); g.rotation.set(...r, 'ZYX'); parent.add(g); const raw = b => Uint8Array.from(atob(b), c => c.charCodeAt(0)).buffer;
      for (const part of UR5E[name]) { const v = Float32Array.from(new Int16Array(raw(part.v)), x => x / 20000); let geo = new T.BufferGeometry(); geo.setAttribute('position', new T.BufferAttribute(v, 3)); geo.setIndex(new T.BufferAttribute(new Uint16Array(raw(part.i)), 1)); geo = T.toCreasedNormals(geo, .6); mesh(geo, mat(part.c, part.c === '#d1d1d1' ? .38 : .55, part.c === '#d1d1d1' ? .25 : 0), g); } };
    const joint = (parent, p, r) => { const f = new T.Group(); f.position.set(...p); f.rotation.set(...r, 'ZYX'); parent.add(f); const g = new T.Group(); f.add(g); joints.push(g); return g; };
    load('base', scene, [0, 0, 0], [0, 0, Math.PI]);
    const j1 = joint(scene, [0, 0, .1625], [0, 0, 0]), j2 = joint(j1, [0, 0, 0], [HALF, 0, 0]), j3 = joint(j2, [-.425, 0, 0], [0, 0, 0]), j4 = joint(j3, [-.3922, 0, .1333], [0, 0, 0]), j5 = joint(j4, [0, -.0997, 0], [HALF, 0, 0]), j6 = joint(j5, [0, .0996, 0], [HALF, Math.PI, Math.PI]);
    load('shoulder', j1, [0, 0, 0], [0, 0, Math.PI]); load('upperarm', j2, [0, 0, .138], [HALF, 0, -HALF]); load('forearm', j3, [0, 0, .007], [HALF, 0, -HALF]);
    load('wrist1', j4, [0, 0, -.127], [HALF, 0, 0]); load('wrist2', j5, [0, 0, -.0997], [0, 0, 0]); load('wrist3', j6, [0, -.0005, -.0989], [HALF, 0, 0]);
    // a plain two-finger gripper, 130 mm from flange to fingertip
    const dark = mat('#2b323b', .6), steel = mat('#b8c2cc', .35, .5);
    mesh(new T.CylinderGeometry(.034, .034, .02, 32), steel, j6, [0, 0, .01], [HALF, 0, 0]); mesh(new T.BoxGeometry(.088, .05, .05), dark, j6, [0, 0, .045]);
    for (const s of [-1, 1]) { mesh(new T.BoxGeometry(.012, .026, .06), steel, j6, [.03 * s, 0, .1]); mesh(new T.BoxGeometry(.006, .022, .026), dark, j6, [.022 * s, 0, .115]); }
    scene.updateMatrixWorld(true);
    [scene, ...joints].forEach((g, i) => { const f = world.triad(g, i === 6 ? .12 : .14); f.visible = false; if (i === 6) f.position.z = arm.TOOL; frames.push(f); });
    const ring = world.line('#4c5c6e', 1.5, .02); ring.set(Array.from({ length: 97 }, (_, i) => [RMAX * Math.cos(i * Math.PI / 48), RMAX * Math.sin(i * Math.PI / 48), .002]));
    done = world.line('#1559b0', 4.5); ahead = world.line('#1559b0', 2, .02); rival = world.line('#8a94a0', 2, .008);
    goal = new T.Group(); const pink = new T.MeshBasicMaterial({ color: '#b3456a' }); goal.add(new T.Mesh(new T.SphereGeometry(.011, 20, 14), pink)); const halo = new T.Mesh(new T.TorusGeometry(.034, .003, 10, 40), pink); goal.add(halo); goal.post = new T.Mesh(new T.CylinderGeometry(.0018, .0018, 1, 8), pink); goal.post.rotation.x = HALF; goal.add(goal.post); scene.add(goal);
    window.urcheck = () => { joints.forEach((g, i) => { g.rotation.z = q[i]; }); scene.updateMatrixWorld(true); const v = new T.Vector3(0, 0, arm.TOOL).applyMatrix4(j6.matrixWorld); return Math.hypot(v.x - tip(q)[0], v.y - tip(q)[1], v.z - tip(q)[2]); };
  }
  const pose = () => { joints.forEach((g, i) => { g.rotation.z = q[i]; }); if (world && plan) { done.visible = t > 0; done.geometry.instanceCount = Math.max(1, Math.ceil(t * arm.N)); world.paint(); } };

  function go(p) {
    if (!world) return;
    q = q.map((v, i) => i === 0 || i === 5 ? v - 2 * Math.PI * Math.round(v / 2 / Math.PI) : v);
    const r = Math.hypot(p[0], p[1]) || 1e-6, k = Math.max(RMIN, Math.min(RMAX, r)) / r;
    target = [p[0] * k, p[1] * k, p[2]]; const j = arm.joint(q, target), l = arm.line(q, target); plan = mode === 'line' && l ? l : j; const other = plan === l ? j : l;
    if (!plan) { $('sixsay').textContent = 'The arm cannot reach that point. Try another.'; return; }
    const top = Math.max(...plan.slice(1).map((v, i) => Math.max(...v.map((a, n) => Math.abs(a - plan[i][n])))));
    dur = Math.max(1.6, top * arm.N / 1.75); t = 0;      // keep every joint below about 100 degrees per second
    const D = 180 / Math.PI; speeds = plan.map((v, i) => { const a = plan[Math.max(0, i - 1)], b = plan[Math.min(arm.N, i + 1)], h = (Math.min(arm.N, i + 1) - Math.max(0, i - 1)) * dur / arm.N; return v.map((_, n) => (b[n] - a[n]) / h * D); });
    const pts = plan.map(tip); done.set(pts); ahead.set(pts); rival.set(other ? other.map(tip) : []);
    goal.position.set(...target); goal.post.scale.y = target[2]; goal.post.position.z = -target[2] / 2;
    const far = pts.reduce((s, v, i) => i ? s + Math.hypot(...arm.add(v, pts[i - 1], -1)) : 0, 0), mm = target.map(v => (v * 1000).toFixed(0).replace('-', '−'));
    $('sixsay').textContent = mode === 'line' && !l ? `No straight line to that point: it passes too close to the base. Using a joint move.` : `${plan === l ? 'Straight line' : 'Joint move'} to (${mm.join(', ')}) mm. Path ${(far * 1000).toFixed(0)} mm in ${dur.toFixed(1)} s.`;
    world.on = true; pose(); side.paint();
  }
  function tick(dt) {
    if (!plan || t >= 1) return false;
    t = Math.min(1, t + dt / dur); const f = t * arm.N, i = Math.min(arm.N - 1, Math.floor(f)), u = f - i;
    q = plan[i].map((v, k) => v + (plan[i + 1][k] - v) * u); pose(); side.paint();
  }
  const side = stage($('joints'), (cx, w, h, col) => {
    const D = 180 / Math.PI, half = (h - 24) / 2, rows = plan || [q, q], T1 = plan ? dur : 1, flat = rows.flat().map(v => v * D), sp = speeds.flat();
    const pad = (a, s) => { const lo = Math.min(...a), hi = Math.max(...a), m = Math.max((hi - lo) * .08, 5); return [Math.floor((lo - m) / s) * s, Math.ceil((hi + m) / s) * s]; };
    legend(cx, 58, 16, HUES.map((c, i) => ['q' + '₁₂₃₄₅₆'[i], c]), col);
    const a = axes(cx, { x: 0, y: 18, w, h: half }, { x: [0, T1], y: pad(flat, 45), xl: 'Time (s)', yl: 'Joint angle (°)' }, col), b = axes(cx, { x: 0, y: 18 + half, w, h: half }, { x: [0, T1], y: speeds.length ? pad(sp, 20) : [-100, 100], xl: 'Time (s)', yl: 'Joint speed (°/s)' }, col);
    const n = Math.floor(t * arm.N);
    const each = (g, data, k) => g.clip(() => { HUES.forEach((c, i) => { cx.globalAlpha = .22; g.line(data.map((v, j) => [j / arm.N * T1, v[i] * k]), c, 1.5); cx.globalAlpha = 1; g.line(data.slice(0, n + 1).map((v, j) => [j / arm.N * T1, v[i] * k]), c, 2.2); }); cx.strokeStyle = col('soft'); cx.lineWidth = 1; cx.beginPath(); cx.moveTo(g.X(t * T1), g.t); cx.lineTo(g.X(t * T1), g.b); cx.stroke(); });
    if (plan) { each(a, plan, D); each(b, speeds, 1); }
  });

  if (world) {
    world.onpick(e => { const p = world.pick(e, +$('high').value); if (p) go(p); });
    cv.addEventListener('keydown', e => { const d = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] }[e.key]; if (!d) return; e.preventDefault(); const a = Math.atan2(-world.cam.position.y, -world.cam.position.x), c = Math.cos(a), s = Math.sin(a); go([target[0] + .06 * (d[1] * c + d[0] * s), target[1] + .06 * (d[1] * s - d[0] * c), target[2]]); });
    $('any').addEventListener('click', () => { const a = Math.random() * 6.28, r = RMIN + .05 + Math.random() * (RMAX - RMIN - .05), z = .05 + Math.random() * .35; $('high').value = z; $('highval').textContent = (z * 1000).toFixed(0) + ' mm'; go([r * Math.cos(a), r * Math.sin(a), z]); });
    $('high').addEventListener('input', e => { $('highval').textContent = (e.target.value * 1000).toFixed(0) + ' mm'; });
    $('high').addEventListener('change', e => go([target[0], target[1], +e.target.value]));
    for (const m of ['joint', 'line']) $('by' + m).addEventListener('click', () => { mode = m; for (const k of ['joint', 'line']) $('by' + k).setAttribute('aria-pressed', k === m); });
    $('frames').addEventListener('click', e => { const on = e.target.getAttribute('aria-pressed') !== 'true'; e.target.setAttribute('aria-pressed', on); frames.forEach(f => { f.visible = on; }); world.paint(); });
    const quiet = !world.on; go([.12, .58, .25]); if (quiet) { t = 1; q = plan[arm.N]; pose(); side.paint(); world.on = false; }
  }
}
