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
    cx.clearRect(0, 0, W, H);
    const wall = 26, floor = H - 34;
    const px = x => wall + x / 2.75 * (W - wall - 16);
    const py = v => floor / 2 - v / 2.7 * (floor / 2 - 4);
    cx.fillStyle = '#9fd4ff';
    cx.fillRect(0, 0, wall, H);
    cx.lineWidth = 1.5; cx.lineJoin = 'round';
    const bands = 8, n = trail.length, size = Math.ceil(n / bands);
    for (let b = 0; b < bands; b++) {
      cx.strokeStyle = `rgba(255,205,216,${0.14 + 0.8 * ((b + 1) / bands) ** 2})`;
      cx.beginPath();
      for (let i = Math.max(0, b * size - 1); i < Math.min(n, (b + 1) * size); i++) {
        const p = trail[i];
        if (i === b * size - 1 || i === 0) cx.moveTo(px(p[0]), py(p[1])); else cx.lineTo(px(p[0]), py(p[1]));
      }
      cx.stroke();
    }
    const dot = (x, y, r) => { cx.beginPath(); cx.arc(x, y, r, 0, 7); cx.fill(); };
    cx.fillStyle = '#fff';
    dot(px(osc.x), py(osc.v), 5);
    // the mass itself, sliding along the floor
    cx.strokeStyle = 'rgba(255,255,255,.45)';
    cx.beginPath(); cx.moveTo(wall, H - 4); cx.lineTo(W, H - 4); cx.stroke();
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
      const text = p === 0 ? 'no repeat found, likely chaos' : p === 1 ? 'repeats every impact' : `repeats every ${p} impacts`;
      state.textContent = `Frequency ${w.toFixed(3)}: ${text}`;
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
