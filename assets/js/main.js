/* Live impact oscillator: x'' + x = cos(wt), wall at x = 0.
   At each impact the velocity becomes -0.8 times what it was.
   Between impacts the motion has an exact solution, so no numerical integrator is needed. */
{
  const R = 0.8, STEP = 0.02;

  function makeOscillator(w) {
    const D = Math.abs(1 - w * w) < 1e-4 ? 1e-4 : 1 - w * w;
    const s = { t: 0, x: 0.1, v: 0, hit: false };
    s.step = () => {
      const { t } = s;
      const A = s.x - Math.cos(w * t) / D, B = s.v + w * Math.sin(w * t) / D;
      const X = h => A * Math.cos(h) + B * Math.sin(h) + Math.cos(w * (t + h)) / D;
      const V = h => -A * Math.sin(h) + B * Math.cos(h) - w * Math.sin(w * (t + h)) / D;
      s.hit = X(STEP) < 0;
      if (!s.hit) { s.x = X(STEP); s.v = V(STEP); s.t += STEP; return; }
      let a = 0, b = STEP;
      for (let k = 0; k < 36; k++) { const m = (a + b) / 2; if (X(m) < 0) b = m; else a = m; }
      s.t += a; s.x = 0; s.before = V(a); s.v = -R * s.before;
      if (s.v < 1e-5) {           // resting on the wall until the force pulls it away
        const ph = (w * s.t) % (2 * Math.PI);
        if (Math.cos(ph) <= 0) s.t += (1.5 * Math.PI - ph) / w;
        s.t += 1e-9; s.x = 1e-9; s.v = 0;
      }
    };
    return s;
  }
  window.makeOscillator = makeOscillator;   // also used by dynamics.js

  // How many impacts before the motion repeats? 0 means no repeat was found.
  function period(s) {
    const vs = [];
    for (let n = 0; vs.length < 900 && n < 400000; n++) { s.step(); if (s.hit) vs.push(s.v); }
    const e = vs.slice(-60);
    for (let p = 1; p <= 16; p++) {
      if (e.every((v, i) => i < p || Math.abs(v - e[i - p]) < 1e-3)) return p;
    }
    return 0;
  }

  const cv = document.getElementById('orbit'), cx = cv.getContext('2d');
  const slider = document.getElementById('omega'), state = document.getElementById('state');
  const cursor = document.getElementById('cursor');
  const still = matchMedia('(prefers-reduced-motion: reduce)');
  const KEEP = 5200;
  let osc, trail = [], W = 0, H = 0, visible = true, timer = 0;

  function draw() {
    const css = getComputedStyle(document.documentElement), col = n => css.getPropertyValue(n).trim();
    cx.clearRect(0, 0, W, H);
    const ax = axes(cx, { x: 0, y: 0, w: W, h: H - 34 }, { x: [-0.12, 2.75], y: [-2.7, 2.7], xl: 'Displacement, x (dimensionless)', yl: 'Velocity, ẋ (dimensionless)' }, n => col('--' + n));
    const px = ax.X, py = ax.Y, wall = px(0);
    cx.fillStyle = col('--wall');
    cx.fillRect(ax.l, ax.t, wall - ax.l, ax.b - ax.t); cx.fillRect(ax.l, H - 32, wall - ax.l, 32);
    cx.lineWidth = 1.5; cx.lineJoin = 'round';
    const bands = 8, n = trail.length, size = Math.ceil(n / bands);
    for (let b = 0; b < bands; b++) {
      cx.strokeStyle = col('--accent');
      cx.globalAlpha = 0.14 + 0.8 * ((b + 1) / bands) ** 2;
      cx.beginPath();
      for (let i = Math.max(0, b * size - 1); i < Math.min(n, (b + 1) * size); i++) {
        const p = trail[i];
        if (i === b * size - 1 || i === 0) cx.moveTo(px(p[0]), py(p[1])); else cx.lineTo(px(p[0]), py(p[1]));
      }
      cx.stroke();
    }
    const dot = (x, y, r) => { cx.beginPath(); cx.arc(x, y, r, 0, 7); cx.fill(); };
    cx.globalAlpha = 1;
    cx.fillStyle = col('--ink');
    dot(px(osc.x), py(osc.v), 5);
    // the mass itself, sliding along the floor
    cx.strokeStyle = col('--soft');
    cx.beginPath(); cx.moveTo(wall, H - 4); cx.lineTo(ax.r, H - 4); cx.stroke();
    dot(px(osc.x) + 11, H - 16, 11);
  }

  function advance(n) {
    for (let i = 0; i < n; i++) {
      osc.step();
      if (osc.hit) trail.push([0, osc.before]);
      trail.push([osc.x, osc.v]);
    }
    if (trail.length > KEEP) trail.splice(0, trail.length - KEEP);
  }

  function retune() {
    const w = +slider.value;
    cursor.style.left = (w - 0.35) / 0.95 * 100 + '%';
    clearTimeout(timer);
    timer = setTimeout(() => {
      osc = makeOscillator(w);
      const p = period(osc);
      const text = p === 0 ? 'aperiodic, likely chaotic' : `periodic, ${p} impact${p > 1 ? 's' : ''} per cycle`;
      state.textContent = `ω = ${w.toFixed(3)}: ${text}`;
      slider.setAttribute('aria-valuetext', state.textContent);
      trail = []; advance(KEEP); draw();
    }, 25);
  }

  function resize() {
    const d = Math.min(devicePixelRatio || 1, 2);
    W = cv.clientWidth; H = cv.clientHeight;
    cv.width = W * d; cv.height = H * d;
    cx.setTransform(d, 0, 0, d, 0, 0);
    if (osc) draw();
  }

  function frame() {
    if (osc && visible && !still.matches) { advance(3); draw(); }
    requestAnimationFrame(frame);
  }

  slider.addEventListener('input', retune);
  const sizeWatch = new ResizeObserver(resize); sizeWatch.observe(cv);
  const viewWatch = new IntersectionObserver(e => { visible = e[0].isIntersecting; }); viewWatch.observe(cv);
  resize(); retune(); requestAnimationFrame(frame);
}

/* Live path planner: a rapidly exploring random tree in the unit box, 8 wide by 5 high. */
{
  const cv = document.getElementById('rrt'), cx = cv.getContext('2d');
  const still = matchMedia('(prefers-reduced-motion: reduce)');
  const blocks = [[1.5, 0, .55, 3.1], [3, 2, .55, 3], [4.4, 0, .55, 2.2], [4.4, 3.1, 1.5, .5], [6, 1.2, .55, 2.4]];
  const start = [.5, .6], goal = [7.4, 2.6], STEP = .2, PAD = .1;
  let nodes, path, wait, visible = false;

  const blocked = (x, y) => x < PAD || y < PAD || x > 8 - PAD || y > 5 - PAD ||
    blocks.some(([a, b, w, h]) => x > a - PAD && x < a + w + PAD && y > b - PAD && y < b + h + PAD);
  const clear = (p, q) => { for (let i = 1; i <= 8; i++) if (blocked(p[0] + (q[0] - p[0]) * i / 8, p[1] + (q[1] - p[1]) * i / 8)) return false; return true; };

  function reset() { nodes = [{ p: start, up: -1 }]; path = null; wait = 0; }

  function grow() {
    const aim = Math.random() < .06 ? goal : [Math.random() * 8, Math.random() * 5];
    let near = 0, best = 1e9;
    nodes.forEach((n, i) => { const d = Math.hypot(n.p[0] - aim[0], n.p[1] - aim[1]); if (d < best) { best = d; near = i; } });
    if (best < 1e-6) return;
    const a = nodes[near].p, s = Math.min(1, STEP / best), q = [a[0] + (aim[0] - a[0]) * s, a[1] + (aim[1] - a[1]) * s];
    if (!clear(a, q)) return;
    nodes.push({ p: q, up: near });
    if (Math.hypot(q[0] - goal[0], q[1] - goal[1]) < STEP && clear(q, goal)) {
      path = [goal];
      for (let i = nodes.length - 1; i >= 0; i = nodes[i].up) path.push(nodes[i].p);
    }
  }

  function draw() {
    const d = Math.min(devicePixelRatio || 1, 2), w = cv.clientWidth, h = cv.clientHeight;
    if (cv.width !== Math.round(w * d)) { cv.width = Math.round(w * d); cv.height = Math.round(h * d); }
    const css = getComputedStyle(document.documentElement), col = n => css.getPropertyValue(n).trim(), k = w / 8;
    cx.setTransform(d * k, 0, 0, d * k, 0, 0);
    cx.clearRect(0, 0, 8, 5);
    cx.fillStyle = col('--soft');
    blocks.forEach(b => cx.fillRect(...b));
    cx.strokeStyle = col('--accent'); cx.globalAlpha = .55; cx.lineWidth = 1.2 / k;
    cx.beginPath();
    nodes.forEach(n => { if (n.up >= 0) { cx.moveTo(...nodes[n.up].p); cx.lineTo(...n.p); } });
    cx.stroke(); cx.globalAlpha = 1;
    if (path) { cx.strokeStyle = col('--ink'); cx.lineWidth = 4 / k; cx.lineJoin = 'round'; cx.beginPath(); path.forEach(p => cx.lineTo(...p)); cx.stroke(); }
    cx.fillStyle = col('--ink'); cx.font = `600 .24px ${col('--body')}`;
    for (const [p, name, dy] of [[start, 'Start', .42], [goal, 'Goal', .42]]) {
      cx.beginPath(); cx.arc(p[0], p[1], .11, 0, 7); cx.fill(); cx.textAlign = 'center'; cx.fillText(name, p[0], p[1] + dy);
    }
  }

  function solve() { reset(); for (let i = 0; i < 20000 && !path; i++) grow(); draw(); }
  function frame() {
    if (visible && !still.matches) {
      if (!path) { for (let i = 0; i < 4 && !path; i++) grow(); draw(); }
      else if (++wait > 420) reset();
    }
    requestAnimationFrame(frame);
  }
  document.getElementById('replan').addEventListener('click', () => still.matches ? solve() : reset());
  const look = new IntersectionObserver(e => { visible = e[0].isIntersecting; }); look.observe(cv);
  const size = new ResizeObserver(draw);
  if (still.matches) solve(); else reset();
  size.observe(cv); requestAnimationFrame(frame);
}

/* Click a figure to enlarge it. */
{
  const box = document.getElementById('viewer'), big = box.querySelector('img');
  document.querySelectorAll('.zoom').forEach(b => b.addEventListener('click', () => {
    const im = b.querySelector('img'); big.src = im.src; big.alt = im.alt; box.showModal();
  }));
  document.getElementById('shut').addEventListener('click', () => box.close());
  box.addEventListener('click', e => { if (e.target === box) box.close(); });
}
