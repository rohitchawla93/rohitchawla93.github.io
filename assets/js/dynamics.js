/* Three small live pictures for "Dynamics in three ideas". */
{
  // 1. Two double pendulums, released 0.1 degrees apart (unit masses and lengths, Runge-Kutta 4)
  const G = 9.81, f = ([a, b, u, v]) => {
    const d = a - b, c = Math.cos(d), s = Math.sin(d), k = 2 - c * c;
    return [u, v, (-G * (2 * Math.sin(a) - Math.sin(b) * c) - s * (v * v + u * u * c)) / k,
      (2 * s * u * u + s * c * v * v + 2 * G * (Math.sin(a) * c - Math.sin(b))) / k];
  };
  const rk = (y, h) => {
    const at = (k, m) => y.map((v, i) => v + m * k[i]), a = f(y), b = f(at(a, h / 2)), c = f(at(b, h / 2)), d = f(at(c, h));
    return y.map((v, i) => v + h / 6 * (a[i] + 2 * b[i] + 2 * c[i] + d[i]));
  };
  let two, tails, t, owed = 0;
  const drop = () => { two = [[2.1, 2.5, 0, 0], [2.1 + Math.PI / 1800, 2.5, 0, 0]]; tails = [[], []]; t = 0; };
  const ends = y => [[Math.sin(y[0]), Math.cos(y[0])], [Math.sin(y[0]) + Math.sin(y[1]), Math.cos(y[0]) + Math.cos(y[1])]];
  const st = stage(document.getElementById('pend'), (cx, w, h, col) => {
    const k = Math.min(w, h) / 4.3, X = x => w / 2 + x * k, Y = y => h / 2 + y * k, hue = ['#b3456a', col('accent')];
    two.forEach((y, i) => {
      const [a, b] = ends(y); cx.strokeStyle = hue[i]; cx.lineWidth = 1.6; cx.globalAlpha = .45;
      cx.beginPath(); tails[i].forEach(p => cx.lineTo(X(p[0]), Y(p[1]))); cx.stroke(); cx.globalAlpha = 1;
      cx.lineWidth = 3; cx.beginPath(); cx.moveTo(X(0), Y(0)); cx.lineTo(X(a[0]), Y(a[1])); cx.lineTo(X(b[0]), Y(b[1])); cx.stroke();
      cx.fillStyle = hue[i]; for (const p of [a, b]) { cx.beginPath(); cx.arc(X(p[0]), Y(p[1]), 7, 0, 7); cx.fill(); }
    });
    cx.fillStyle = col('ink'); cx.beginPath(); cx.arc(X(0), Y(0), 4, 0, 7); cx.fill();
  }, dt => {
    for (owed += dt * .8; owed > 1 / 600; owed -= 1 / 600) two = two.map(y => rk(y, 1 / 600));
    two.forEach((y, i) => { tails[i].push(ends(y)[1]); if (tails[i].length > 90) tails[i].shift(); });
  });
  drop(); st.paint();
  document.getElementById('again2').addEventListener('click', () => { drop(); st.on = true; });
}
{
  // 2. The impact oscillator from the top of the page, at four forcing frequencies
  const MODES = { p1: [.9, 'Period 1: the same loop on every push.'], p2: [.83, 'Period 2: it takes two pushes to repeat.'], p3: [1.08, 'Period 3: it takes three pushes to repeat.'], chaos: [.75, 'Chaos: it never settles into a repeat.'] };
  let osc, w0, orbit, dots, next;
  const st = stage(document.getElementById('pn'), (cx, w, h, col) => {
    const xs = orbit.map(p => p[0]), vs = orbit.map(p => p[1]), hi = Math.max(...xs), vm = Math.max(...vs.map(Math.abs));
    const g = axes(cx, { x: 0, y: 0, w, h }, { x: [-hi * .05, hi * 1.06], y: [-vm * 1.1, vm * 1.1], xl: 'Displacement, x (−)', yl: 'Velocity, ẋ (−)', nx: 4, ny: 4 }, col), X = g.X, Y = g.Y;
    cx.fillStyle = col('band'); cx.fillRect(g.l, g.t, X(0) - g.l, g.b - g.t);
    cx.strokeStyle = col('accent'); cx.lineWidth = 2; cx.globalAlpha = .75; cx.beginPath(); orbit.forEach(p => cx.lineTo(X(p[0]), Y(p[1]))); cx.stroke(); cx.globalAlpha = 1;
    cx.fillStyle = '#b3456a'; dots.forEach(p => { cx.beginPath(); cx.arc(X(p[0]), Y(p[1]), 5, 0, 7); cx.fill(); });
    cx.fillStyle = col('ink'); cx.beginPath(); cx.arc(X(osc.x), Y(osc.v), 6, 0, 7); cx.fill();
  }, dt => { for (let i = 0; i < Math.round(dt * 180); i++) osc.step(); });
  function pick(m) {
    w0 = MODES[m][0]; osc = makeOscillator(w0); const T = 2 * Math.PI / w0;
    while (osc.t < 260 * T) osc.step();
    orbit = []; dots = []; next = 261 * T;
    while (osc.t < 273 * T) { osc.step(); if (osc.hit) orbit.push([0, osc.before]); orbit.push([osc.x, osc.v]); if (osc.t >= next) { dots.push([osc.x, osc.v]); next += T; } }
    for (const k in MODES) document.getElementById(k).setAttribute('aria-pressed', k === m);
    document.getElementById('pnsay').textContent = MODES[m][1]; st.paint();
  }
  for (const k in MODES) document.getElementById(k).addEventListener('click', () => pick(k));
  pick('p1');
}
{
  // 3. A ball bouncing 0.5 m high, with perfect rebounds, above its velocity: every impact is a jump
  const G = 9.81, V = Math.sqrt(2 * G * .5), T = 2 * V / G, SPAN = 2; let t = SPAN;
  const at = u => { const k = (u % T + T) % T; return [V * k - G * k * k / 2, V - G * k]; };
  stage(document.getElementById('jump'), (cx, w, h, col) => {
    const x = [-SPAN, .12], a = axes(cx, { x: 0, y: 0, w, h: h / 2 }, { x, y: [0, .62], xl: 'Time from now (s)', yl: 'Height (m)', ny: 3 }, col), b = axes(cx, { x: 0, y: h / 2, w, h: h / 2 }, { x, y: [-4, 4], xl: 'Time from now (s)', yl: 'Velocity (m/s)', ny: 4 }, col);
    const pts = Array.from({ length: 601 }, (_, i) => [-SPAN + i / 600 * SPAN, ...at(t - SPAN + i / 600 * SPAN)]), now = at(t);
    a.clip(() => a.line(pts, col('accent'))); b.clip(() => b.line(pts.map(p => [p[0], p[2]]), '#b3456a'));
    cx.fillStyle = col('ink'); cx.beginPath(); cx.arc(a.X(0), a.Y(now[0]), 6, 0, 7); cx.fill(); cx.fillStyle = '#b3456a'; cx.beginPath(); cx.arc(b.X(0), b.Y(now[1]), 4.5, 0, 7); cx.fill();
  }, dt => { t += dt * .5; }).paint();
}
