/* Robot juggling: a planar arm keeps a ball bouncing on a paddle.
   Units are metres and seconds. The ball is in free flight until it meets the paddle, where
   its velocity jumps:  v+ = v- - (1 + r) ((v- - w) . n) n   (w: paddle velocity, n: paddle normal).
   In robot mode the paddle mirrors the ball's height, scaled by a gain with energy feedback. */
function makeJuggler() {
  const G = 9.81, RB = .035, HALF = .13, WALL = .72, FLOOR = -.16, REST = .52, RISE = .5;
  const XM = .5, YLO = .34, YHI = .8, DT = 1 / 1500;
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  const s = { G, RB, HALF, WALL, FLOOR, REST, RISE, XM, YLO, YHI, r: .8, you: false, aim: { x: 0, y: REST },
    x: 0, y: 0, vx: 0, vy: 0, px: 0, py: REST, pvx: 0, pvy: 0, th: 0, rally: 0, best: 0, hits: [], wait: 0, down: false, flash: 0 };

  s.drop = () => { s.x = (Math.random() - .5) * .3; s.y = REST + RB + RISE; s.vx = 0; s.vy = 0; s.rally = 0; s.hits = []; s.down = false; };

  // Where, when and how fast will the ball come down to paddle height?
  function landing() {
    const h = s.y - RB - s.py, V = Math.sqrt(Math.max(.04, s.vy * s.vy + 2 * G * h)), t = Math.max(0, (s.vy + V) / G);
    let x = s.x + s.vx * t, vx = s.vx; const lim = WALL - RB;
    if (x > lim) { x = 2 * lim - x; vx = -vx; } else if (x < -lim) { x = -2 * lim - x; vx = -vx; }
    return { x, vx, V };
  }

  s.step = ev => {
    if (s.down) { s.wait -= DT; if (s.wait <= 0) s.drop(); }
    const L = landing(), V2 = 2 * G * RISE;
    let rx, ry, rvx = 0, rvy = 0, gain;
    if (s.you) { rx = s.aim.x; ry = s.aim.y; gain = .45; }
    else {
      const k = s.down ? 0 : clamp((1 - s.r) / (1 + s.r) + .22 * (1 - L.V * L.V / V2), -.1, .5);
      rx = s.down ? 0 : L.x; ry = REST - k * (s.y - RB - REST); rvy = -k * s.vy; gain = .6;
    }
    if (ry < YLO || ry > YHI) rvy = 0;
    rx = clamp(rx, -XM, XM); ry = clamp(ry, YLO, YHI);
    s.pvx += clamp(900 * (rx - s.px) + 60 * (rvx - s.pvx), -70, 70) * DT;
    s.pvy += clamp(900 * (ry - s.py) + 60 * (rvy - s.pvy), -70, 70) * DT;
    s.px += s.pvx * DT; s.py += s.pvy * DT;
    // the wrist tilts so that the next bounce heads back towards the middle
    const want = -gain * L.x * G / (2 * Math.sqrt(V2));
    const th = s.down ? 0 : clamp((L.vx - want) / ((1 + s.r) * Math.max(1, L.V)), -.35, .35);
    s.th += clamp(th - s.th, -8 * DT, 8 * DT);

    s.x += s.vx * DT; s.y += s.vy * DT - G * DT * DT / 2; s.vy -= G * DT;
    if (Math.abs(s.x) > WALL - RB && s.x * s.vx > 0) s.vx *= -.9;
    const nx = -Math.sin(s.th), ny = Math.cos(s.th), dx = s.x - s.px, dy = s.y - s.py;
    const gap = dx * nx + dy * ny - RB, along = dx * ny - dy * nx;
    const un = (s.vx - s.pvx) * nx + (s.vy - s.pvy) * ny;
    if (!s.down && gap < 0 && gap > -.05 && Math.abs(along) < HALF + RB / 2 && un < 0) {
      const before = s.vy;
      s.vx -= (1 + s.r) * un * nx; s.vy -= (1 + s.r) * un * ny;
      s.x -= gap * nx; s.y -= gap * ny;
      if (un < -.8) {                       // count real bounces, not the ball rattling on the paddle
        s.rally++; if (s.you) s.best = Math.max(s.best, s.rally);
        s.hits.push(s.vy); if (s.hits.length > 5) s.hits.shift();
        s.flash = 1;
      }
      if (ev) ev(before);
    }
    if (s.y < FLOOR + RB) {
      s.y = FLOOR + RB; s.vy = Math.abs(s.vy) * .5; s.vx *= .6;
      if (!s.down) { s.down = true; s.wait = .9; }
    }
  };
  s.knock = () => { if (!s.down) { s.vx += (Math.random() < .5 ? -1 : 1) * (.35 + Math.random() * .25); s.vy += .5 + Math.random() * .6; s.hits = []; } };
  s.settled = () => s.hits.length === 5 && Math.max(...s.hits) - Math.min(...s.hits) < .06;
  s.DT = DT; s.drop(); return s;
}

if (typeof document !== 'undefined') {
  const $ = id => document.getElementById(id);
  const cv = $('arm'), cx = cv.getContext('2d'), pv = $('phase'), pc = pv.getContext('2d');
  const still = matchMedia('(prefers-reduced-motion: reduce)');
  const SLOW = .55, L1 = .45, L2 = .45, keys = new Set();
  const s = makeJuggler();
  let trail = [], visible = false, last = 0, owed = 0, running = !still.matches, shown = '';

  const step = () => {
    s.step(before => trail.push([s.y, before]));
    if (trail.n = (trail.n || 0) + 1, trail.n % 6 === 0) trail.push([s.y, s.vy]);
    if (trail.length > 900) trail.splice(0, trail.length - 900);
  };

  function fit(c, g) {
    const d = Math.min(devicePixelRatio || 1, 2), w = c.clientWidth, h = c.clientHeight;
    if (c.width !== Math.round(w * d) || c.height !== Math.round(h * d)) { c.width = Math.round(w * d); c.height = Math.round(h * d); }
    g.setTransform(d, 0, 0, d, 0, 0); g.clearRect(0, 0, w, h);
    return [w, h];
  }
  const scale = () => Math.min(cv.clientWidth / 1.56, cv.clientHeight / 1.5);
  const toX = x => cv.clientWidth / 2 + x * scale(), toY = y => cv.clientHeight - 6 - (y - s.FLOOR) * scale();

  function draw() {
    const css = getComputedStyle(document.documentElement), col = n => css.getPropertyValue(n).trim();
    const accent = col('--accent'), ink = col('--ink'), soft = col('--soft'), line = col('--line'), band = col('--band');
    {
      const [w] = fit(cv, cx), k = scale();
      const seg = (pts, c, wd) => { cx.strokeStyle = c; cx.lineWidth = wd; cx.beginPath(); pts.forEach(p => cx.lineTo(toX(p[0]), toY(p[1]))); cx.stroke(); };
      const dot = (x, y, r, c) => { cx.fillStyle = c; cx.beginPath(); cx.arc(toX(x), toY(y), r, 0, 7); cx.fill(); };
      cx.lineCap = cx.lineJoin = 'round';
      const top = s.REST + s.RISE + s.RB;
      cx.setLineDash([5, 6]); seg([[-s.WALL, top], [s.WALL, top]], line, 2); cx.setLineDash([]);
      cx.fillStyle = soft; cx.font = `400 15px ${col('--body')}`; cx.fillText('Target height', toX(-s.WALL) + 4, toY(top) - 8);
      seg([[-s.WALL, s.FLOOR], [s.WALL, s.FLOOR]], soft, 2);
      seg([[-s.WALL, s.FLOOR], [-s.WALL, 1.3]], line, 3); seg([[s.WALL, s.FLOOR], [s.WALL, 1.3]], line, 3);
      // inverse kinematics for the two links; the wrist sits just under the paddle
      const ux = s.px + Math.sin(s.th) * .05, uy = s.py - Math.cos(s.th) * .05;
      const d = Math.min(Math.hypot(ux, uy), L1 + L2 - 1e-4), h = Math.sqrt(L1 * L1 - d * d / 4);
      const ex = ux / 2 - uy / d * h, ey = uy / 2 + ux / d * h;
      cx.fillStyle = band; cx.beginPath();
      cx.moveTo(toX(-.13), toY(s.FLOOR)); cx.lineTo(toX(-.07), toY(0)); cx.lineTo(toX(.07), toY(0)); cx.lineTo(toX(.13), toY(s.FLOOR)); cx.fill();
      seg([[0, 0], [ex, ey]], band, .075 * k); seg([[ex, ey], [ux, uy]], accent, .055 * k);
      for (const [x, y, r] of [[0, 0, .05], [ex, ey, .046], [ux, uy, .032]]) { dot(x, y, r * k, band); dot(x, y, r * k * .45, '#fff'); }
      const c = Math.cos(s.th) * s.HALF, q = Math.sin(s.th) * s.HALF;
      seg([[s.px - c, s.py - q - .008], [s.px + c, s.py + q - .008]], ink, .016 * k);
      if (s.flash > .02) { cx.globalAlpha = s.flash * .5; cx.strokeStyle = accent; cx.lineWidth = 2; cx.beginPath(); cx.arc(toX(s.x), toY(s.y), (s.RB + (1 - s.flash) * .07) * k, 0, 7); cx.stroke(); cx.globalAlpha = 1; }
      dot(s.x, s.y, s.RB * k, ink);
    }
    {
      const [w, h] = fit(pv, pc), l = 30, b = h - 30, Y0 = .3, Y1 = 1.3, VM = 4.4;
      const X = y => l + (y - Y0) / (Y1 - Y0) * (w - l - 8), Y = v => b / 2 - v / VM * (b / 2 - 4);
      pc.lineWidth = 1; pc.strokeStyle = line; pc.beginPath(); pc.moveTo(l, 4); pc.lineTo(l, b); pc.lineTo(w, b); pc.moveTo(l, Y(0)); pc.lineTo(w, Y(0)); pc.stroke();
      pc.fillStyle = soft; pc.font = `400 15px ${col('--body')}`;
      pc.textAlign = 'right'; pc.fillText('Ball height', w - 4, h - 9); pc.textAlign = 'left';
      pc.save(); pc.translate(19, b / 2); pc.rotate(-Math.PI / 2); pc.textAlign = 'center'; pc.fillText('Ball velocity', 0, 0); pc.restore();
      // the period-one orbit the robot aims for
      const lo = s.REST + s.RB, V = Math.sqrt(2 * s.G * s.RISE);
      pc.setLineDash([4, 5]); pc.strokeStyle = soft; pc.beginPath();
      for (let i = 0; i <= 60; i++) { const v = V - 2 * V * i / 60; pc.lineTo(X(lo + (V * V - v * v) / 2 / s.G), Y(v)); }
      pc.closePath(); pc.stroke(); pc.setLineDash([]);
      pc.save(); pc.beginPath(); pc.rect(l, 0, w - l, b); pc.clip();
      pc.strokeStyle = accent; pc.lineWidth = 2; pc.lineJoin = 'round';
      const n = trail.length, B = 10;
      for (let i = 0; i < B; i++) {
        pc.globalAlpha = .06 + .9 * ((i + 1) / B) ** 2; pc.beginPath();
        for (let j = Math.max(0, Math.floor(i * n / B) - 1); j < Math.floor((i + 1) * n / B); j++) trail[j] ? pc.lineTo(X(trail[j][0]), Y(trail[j][1])) : 0;
        pc.stroke();
      }
      pc.globalAlpha = 1; pc.fillStyle = ink; pc.beginPath(); pc.arc(X(s.y), Y(s.vy), 5, 0, 7); pc.fill(); pc.restore();
    }
  }

  function say() {
    const t = s.you
      ? (s.down ? `Dropped. Your best: ${s.best}` : `Your rally: ${s.rally}. Best: ${s.best}`)
      : (s.settled() ? 'Robot: settled on a period-one orbit' : 'Robot: correcting');
    if (t !== shown) $('rally').textContent = shown = t;
  }

  function frame(now) {
    const dt = Math.min(.05, (now - last) / 1000 || 0); last = now;
    if (visible && running) {
      if (s.you && keys.size) {
        const m = 1.1 * dt;
        s.aim.x += m * (keys.has('ArrowRight') - keys.has('ArrowLeft')); s.aim.y += m * 1.4 * (keys.has('ArrowUp') - keys.has('ArrowDown'));
        s.aim.x = Math.max(-s.XM, Math.min(s.XM, s.aim.x)); s.aim.y = Math.max(s.YLO, Math.min(s.YHI, s.aim.y));
      }
      for (owed += dt * SLOW; owed > s.DT; owed -= s.DT) step();
      s.flash *= Math.exp(-dt * 7); say(); draw();
    }
    requestAnimationFrame(frame);
  }

  function mode(you) {
    s.you = you; running = true; s.aim = { x: 0, y: s.REST }; s.drop(); trail = []; keys.clear();
    $('drive').setAttribute('aria-pressed', you); $('auto').setAttribute('aria-pressed', !you);
    $('knock').hidden = you; cv.classList.toggle('live', you);
    $('how').textContent = you
      ? 'Move over the arm to place the paddle, or use the arrow keys. Flick upwards as the ball lands, or it loses height.'
      : 'Knock the ball and watch the robot bring it back, or take over yourself.';
    if (you) cv.focus({ preventScroll: true });
  }
  const point = e => {
    if (!s.you) return;
    const b = cv.getBoundingClientRect(), lift = e.pointerType === 'touch' ? .16 : 0;   // keep the paddle visible above a finger
    s.aim.x = Math.max(-s.XM, Math.min(s.XM, (e.clientX - b.left - b.width / 2) / scale()));
    s.aim.y = Math.max(s.YLO, Math.min(s.YHI, (b.height - 6 - (e.clientY - b.top)) / scale() + s.FLOOR + lift));
  };
  cv.addEventListener('pointerdown', e => { if (s.you) cv.setPointerCapture(e.pointerId); point(e); });
  cv.addEventListener('pointermove', point);
  cv.addEventListener('keydown', e => { if (s.you && e.key.startsWith('Arrow')) { keys.add(e.key); e.preventDefault(); } });
  cv.addEventListener('keyup', e => keys.delete(e.key));
  cv.addEventListener('blur', () => keys.clear());
  $('drive').addEventListener('click', () => mode(true));
  $('auto').addEventListener('click', () => mode(false));
  $('knock').addEventListener('click', () => { running = true; s.knock(); });
  const rest = $('rest');
  rest.addEventListener('input', () => { s.r = +rest.value; s.hits = []; $('restval').textContent = s.r.toFixed(2); });
  const look = new IntersectionObserver(e => { visible = e[0].isIntersecting; }); look.observe(cv);
  const size = new ResizeObserver(draw); size.observe(cv);
  for (let i = 0; i < 9000; i++) step();
  say(); draw(); requestAnimationFrame(frame);
}
