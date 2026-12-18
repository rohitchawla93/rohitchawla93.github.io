/* Shared by the demos: sharp canvases, and animation only while a canvas is on screen.
   With reduced motion switched on, a demo waits until the visitor starts it. */
function stage(cv, draw, tick) {
  const cx = cv.getContext('2d'), still = matchMedia('(prefers-reduced-motion: reduce)');
  const s = { on: !still.matches, seen: false }; let last = 0;
  s.paint = () => {
    const d = Math.min(devicePixelRatio || 1, 2), w = cv.clientWidth, h = cv.clientHeight;
    if (!w) return;
    if (cv.width !== Math.round(w * d) || cv.height !== Math.round(h * d)) { cv.width = Math.round(w * d); cv.height = Math.round(h * d); }
    cx.setTransform(d, 0, 0, d, 0, 0); cx.clearRect(0, 0, w, h);
    const css = getComputedStyle(document.documentElement);
    cx.lineCap = cx.lineJoin = 'round'; cx.textAlign = 'left'; cx.globalAlpha = 1;
    draw(cx, w, h, n => css.getPropertyValue('--' + n).trim());
  };
  const frame = now => {
    const dt = Math.min(.05, (now - last) / 1000 || 0); last = now;
    if (s.seen && s.on && tick) { tick(dt); s.paint(); }
    requestAnimationFrame(frame);
  };
  const look = new IntersectionObserver(e => { s.seen = e[e.length - 1].isIntersecting; }); look.observe(cv);
  const size = new ResizeObserver(s.paint); size.observe(cv);
  requestAnimationFrame(frame);
  return s;
}
