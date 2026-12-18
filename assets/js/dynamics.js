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
    const X = x => 24 + x / hi * (w - 44), Y = v => h / 2 - v / vm * (h / 2 - 14);
    cx.fillStyle = col('band'); cx.fillRect(0, 0, 14, h);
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
  // 3. A bouncing ball above its velocity trace: every impact is a jump
  const T = 1.1, G = 2 / (T / 2) / (T / 2); let t = 0;
  const vel = u => 1 - 2 * ((u % T + T) % T) / T;
  stage(document.getElementById('jump'), (cx, w, h, col) => {
    const floor = h * .52, u = (t % T) / T, y = 4 * u * (1 - u), x = w - 46;
    cx.strokeStyle = col('soft'); cx.lineWidth = 2; cx.beginPath(); cx.moveTo(10, floor); cx.lineTo(w - 10, floor); cx.stroke();
    cx.strokeStyle = col('accent'); cx.lineWidth = 1.6; cx.globalAlpha = .4; cx.beginPath();
    const s = (w - 70) / 3.4; for (let q = 0; q <= 240; q++) { const a = t - 3.4 * q / 240, b = (a % T + T) % T / T; cx.lineTo(x - 3.4 * q / 240 * s, floor - 11 - 4 * b * (1 - b) * (floor - 30)); } cx.stroke(); cx.globalAlpha = 1;
    cx.fillStyle = col('ink'); cx.beginPath(); cx.arc(x, floor - 11 - y * (floor - 30), 10, 0, 7); cx.fill();
    const mid = h * .79, amp = h * .15; cx.font = `400 15px ${col('body')}`;
    cx.strokeStyle = col('line'); cx.lineWidth = 1; cx.beginPath(); cx.moveTo(10, mid); cx.lineTo(w - 10, mid); cx.stroke();
    cx.strokeStyle = '#b3456a'; cx.lineWidth = 2.5; cx.beginPath(); for (let q = 0; q <= 400; q++) cx.lineTo(x - 3.4 * q / 400 * s, mid - amp * vel(t - 3.4 * q / 400)); cx.stroke();
    cx.beginPath(); cx.fillStyle = '#b3456a'; cx.arc(x, mid - amp * vel(t), 5, 0, 7); cx.fill();
    cx.fillStyle = col('ink'); cx.fillText('Height', 10, 18); cx.fillText('Velocity', 10, floor + 20);
  }, dt => { t += dt * .6; }).paint();
}
