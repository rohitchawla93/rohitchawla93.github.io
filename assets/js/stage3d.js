/* Shared 3D scene (three.js): metres, z up, shadowed floor with a numbered grid, drag to orbit. */
function stage3d(cv, o) {
  const T = window.THREE, still = matchMedia('(prefers-reduced-motion: reduce)');
  let gl; try { gl = new T.WebGLRenderer({ canvas: cv, antialias: true }); } catch (e) { cv.insertAdjacentHTML('afterend', '<p class="more">This demo needs 3D graphics (WebGL), which this browser has switched off.</p>'); cv.hidden = true; return null; }
  gl.setPixelRatio(Math.min(devicePixelRatio || 1, 2)); gl.shadowMap.enabled = true; gl.shadowMap.type = T.PCFShadowMap; gl.setClearColor('#f4f7fb');
  const scene = new T.Scene(), cam = new T.PerspectiveCamera(o.fov || 34, 1, .05, 60); cam.up.set(0, 0, 1); cam.position.set(...o.eye);
  scene.add(new T.HemisphereLight('#ffffff', '#b9c4d2', 2.1));
  const sun = new T.DirectionalLight('#ffffff', 2.6), R = o.size; sun.position.set(R * 1.1, -R * 1.4, R * 2.6); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -R * 1.3, right: R * 1.3, top: R * 1.3, bottom: -R * 1.3, near: .1, far: R * 7 }); sun.shadow.normalBias = .004; scene.add(sun);
  const floor = new T.Mesh(new T.PlaneGeometry(R * 2, R * 2), new T.MeshBasicMaterial({ color: '#ffffff' })); floor.position.z = -.004; scene.add(floor);
  const shade = new T.Mesh(new T.PlaneGeometry(R * 2, R * 2), new T.ShadowMaterial({ opacity: .2 })); shade.position.z = .001; shade.receiveShadow = true; scene.add(shade);
  const seg = (step, color, z) => { const p = []; for (let i = -Math.round(R / step); i <= Math.round(R / step); i++) p.push(i * step, -R, z, i * step, R, z, -R, i * step, z, R, i * step, z); const g = new T.BufferGeometry(); g.setAttribute('position', new T.Float32BufferAttribute(p, 3)); scene.add(new T.LineSegments(g, new T.LineBasicMaterial({ color }))); };
  seg(o.grid / 2, '#e4eaf1', -.002); seg(o.grid, '#c3cfdd', -.001);
  const label = (text, x, y, z, h = R * .075, color = '#14202e') => {
    const c = document.createElement('canvas'), k = c.getContext('2d'), font = '400 44px "Source Sans 3",Arial,sans-serif'; k.font = font; c.width = k.measureText(text).width + 12; c.height = 56; k.font = font; k.fillStyle = color; k.fillText(text, 6, 42);
    const t = new T.CanvasTexture(c); t.colorSpace = T.SRGBColorSpace; const s = new T.Sprite(new T.SpriteMaterial({ map: t, depthTest: true })); s.scale.set(h * c.width / c.height, h, 1); s.position.set(x, y, z); scene.add(s); return s;
  };
  const n = Math.round(R / o.grid), num = v => v.toFixed(o.grid < 1 ? 1 : 0).replace('-', '−');
  for (let i = -n; i <= n; i++) { const v = i * o.grid; label(num(v), v, -R * 1.07, 0); label(num(v), -R * 1.08, v, 0); }
  label('x (m)', 0, -R * 1.2, 0, R * .085); label('y (m)', -R * 1.24, 0, 0, R * .085);

  const orbit = new T.OrbitControls(cam, cv); orbit.target.set(...o.look); orbit.enableZoom = orbit.enablePan = false; orbit.maxPolarAngle = 1.5; orbit.minPolarAngle = .15; cv.style.touchAction = 'pan-y'; orbit.update();
  const s = { scene, cam, orbit, label, on: !still.matches, seen: false }; let last = 0, stale = true;
  const size = () => { const w = cv.clientWidth, h = cv.clientHeight; if (!w) return; gl.setSize(w, h, false); cam.aspect = w / h; cam.zoom = Math.min(1, w / h / 1.18); cam.updateProjectionMatrix(); s.paint(); };
  s.paint = () => { stale = true; };
  orbit.addEventListener('change', s.paint);
  const frame = now => { const dt = Math.min(.05, (now - last) / 1000 || 0); last = now; if (s.seen) { if (s.on && o.tick(dt) !== false) stale = true; if (stale) { stale = false; gl.render(scene, cam); } } requestAnimationFrame(frame); };
  const ray = new T.Raycaster(), plane = new T.Plane(), hit = new T.Vector3();
  s.pick = (e, z) => { const b = cv.getBoundingClientRect(); ray.setFromCamera(new T.Vector2((e.clientX - b.left) / b.width * 2 - 1, 1 - (e.clientY - b.top) / b.height * 2), cam); plane.set(new T.Vector3(0, 0, 1), -z); return ray.ray.intersectPlane(plane, hit) ? [hit.x, hit.y, z] : null; };
  // a click that was not a drag
  s.onpick = fn => { let d = null; cv.addEventListener('pointerdown', e => { d = [e.clientX, e.clientY]; }); cv.addEventListener('pointerup', e => { if (d && Math.hypot(e.clientX - d[0], e.clientY - d[1]) < 6) fn(e); d = null; }); };
  s.line = (color, width, dash) => {
    const m = new T.LineMaterial({ color, linewidth: width, dashed: !!dash, dashSize: dash || 1, gapSize: dash ? dash * .8 : 0 }), l = new T.Line2(new T.LineGeometry(), m); l.frustumCulled = false; l.visible = false; scene.add(l);
    l.set = pts => { l.visible = pts.length > 1; if (!l.visible) return; l.geometry.dispose(); l.geometry = new T.LineGeometry(); l.geometry.setPositions(pts.flat()); if (dash) l.computeLineDistances(); }; return l;
  };
  s.mat = (color, rough = .5, metal = 0) => new T.MeshStandardMaterial({ color, roughness: rough, metalness: metal });
  s.mesh = (geo, mat, parent, p = [0, 0, 0], r = [0, 0, 0]) => { const m = new T.Mesh(geo, mat); m.position.set(...p); m.rotation.set(...r); m.castShadow = m.receiveShadow = true; parent.add(m); return m; };
  // red, green, blue axes of a coordinate frame
  s.triad = (parent, len) => { const g = new T.Group(); [['#d0334b', [0, 0, -Math.PI / 2]], ['#1f8f4e', [0, 0, 0]], ['#2060d0', [Math.PI / 2, 0, 0]]].forEach(([c, r], i) => { const m = new T.MeshBasicMaterial({ color: c, depthTest: false, transparent: true }), q = new T.Group(); q.rotation.set(...r); const a = new T.Mesh(new T.CylinderGeometry(len * .03, len * .03, len, 8), m); a.position.y = len / 2; const b = new T.Mesh(new T.ConeGeometry(len * .085, len * .24, 12), m); b.position.y = len * 1.1; a.renderOrder = b.renderOrder = 5; q.add(a, b); g.add(q); }); parent.add(g); return g; };
  new IntersectionObserver(e => { s.seen = e[e.length - 1].isIntersecting; }).observe(cv); new ResizeObserver(size).observe(cv); size(); requestAnimationFrame(frame);
  return s;
}
