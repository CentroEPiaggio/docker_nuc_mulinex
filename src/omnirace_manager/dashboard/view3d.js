// 3D view: a simple Omnicar (box + 4 wheels) driving on the course.
// ROS frame: x forward, y left, z up. Loaded as a module; if WebGL is missing, the 2D view stays.
import * as THREE from 'three';
import {OrbitControls} from './vendor/OrbitControls.js';

try { await document.fonts.load("700 38px 'CMU Typewriter Text'"); } catch (e) { /* labels fall back to monospace */ }
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const host = document.getElementById('view3d');
const WHEEL_R = 0.075;   // base_link sits one wheel radius above the floor
let renderer;
try { renderer = new THREE.WebGLRenderer({antialias: true}); } catch (e) { console.warn('no WebGL, 2D only', e); throw e; }
renderer.setPixelRatio(window.devicePixelRatio || 1);
renderer.setClearColor(0xeef2f7);
host.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.fog = new THREE.Fog(0xeef2f7, 9, 22);
scene.add(new THREE.HemisphereLight(0xffffff, 0xc9d3e0, 1.0));
const sun = new THREE.DirectionalLight(0xffffff, 1.6); sun.position.set(-2, -3, 5); scene.add(sun);

const floor = new THREE.Mesh(new THREE.PlaneGeometry(40, 40), new THREE.MeshBasicMaterial({color: 0xf8fafc}));
floor.position.set(1.8, 1.0, -0.001); scene.add(floor);
const grid = new THREE.GridHelper(8, 16, 0xaebacb, 0xdbe2ec); grid.rotation.x = Math.PI / 2; grid.position.set(1.8, 1.0, 0); scene.add(grid);

const camera = new THREE.PerspectiveCamera(45, 1, 0.05, 60);
camera.position.set(1.8, -1.2, 5.6);   // seen from high above, slightly tilted
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(1.8, 1.0, 0); controls.maxPolarAngle = Math.PI * 0.49; controls.update();

// ---- robot ----
// Deliberately simple: a box and four wheels at the real wheel positions (x +-0.235, y +-0.127, radius 0.075 m).
const bodyMat = new THREE.MeshStandardMaterial({color: 0x2b3340, roughness: 0.55, metalness: 0.2});
const wheelMat = new THREE.MeshStandardMaterial({color: 0x59657a, roughness: 0.7, metalness: 0.1});
function makeCar() {
  const car = new THREE.Group();
  const base = new THREE.Group(); base.position.z = WHEEL_R; car.add(base);   // base_link
  base.add(new THREE.Mesh(new THREE.BoxGeometry(0.48, 0.2, 0.06), bodyMat));
  for (const x of [0.235, -0.235]) for (const y of [0.127, -0.127]) {
    const w = new THREE.Mesh(new THREE.CylinderGeometry(WHEEL_R, WHEEL_R, 0.05, 32), wheelMat);
    w.position.set(x, y, 0); base.add(w);   // cylinder axis is y: the wheel axis
  }
  // heading marker on the floor so the front is obvious even from far away
  const nose = new THREE.Mesh(new THREE.ConeGeometry(0.05, 0.14, 16), new THREE.MeshBasicMaterial({color: 0x0891b2}));
  nose.rotation.z = -Math.PI / 2; nose.position.set(0.36, 0, 0.02); car.add(nose);
  return car;
}
const robot = makeCar(); scene.add(robot);

// ---- course ----
const course = new THREE.Group(); scene.add(course);
let courseKey = '', markers = [], shownReached = -2, ring = null;
function label(n) {
  const c = document.createElement('canvas'); c.width = c.height = 64;
  const g = c.getContext('2d'); g.fillStyle = '#0f172a'; g.font = "700 38px 'CMU Typewriter Text', monospace"; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.fillText(String(n), 32, 34);
  const sp = new THREE.Sprite(new THREE.SpriteMaterial({map: new THREE.CanvasTexture(c), depthTest: false}));
  sp.scale.set(0.14 * (String(n).length > 2 ? 1.7 : 1), 0.14, 1); return sp;
}
function buildCourse(wps) {
  course.clear(); markers = [];
  const pts = wps.map((w) => new THREE.Vector3(w[0], w[1], 0.004));
  course.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineBasicMaterial({color: 0xb9c4d3})));
  const seen = new Map();                         // waypoints on the same spot share one label
  wps.forEach((w, i) => { const k = w[0].toFixed(2) + ',' + w[1].toFixed(2); if (!seen.has(k)) seen.set(k, []); seen.get(k).push(i); });
  wps.forEach((w, i) => {
    const g = new THREE.Group(); g.position.set(w[0], w[1], 0.006);
    const dot = new THREE.Mesh(new THREE.CircleGeometry(0.045, 24), new THREE.MeshBasicMaterial({color: 0x94a3b8}));
    const arrow = new THREE.Mesh(new THREE.ConeGeometry(0.025, 0.09, 12), new THREE.MeshBasicMaterial({color: 0x64748b}));
    arrow.rotation.z = w[2] - Math.PI / 2; arrow.position.set(Math.cos(w[2]) * 0.09, Math.sin(w[2]) * 0.09, 0.01);
    g.add(dot, arrow); course.add(g); markers.push(dot);
  });
  seen.forEach((ids) => {
    const w = wps[ids[0]], t = label(ids.map((j) => j + 1).join('/'));
    t.position.set(w[0] + 0.07, w[1] + 0.07, 0.2); course.add(t);
  });
  ring = new THREE.Mesh(new THREE.RingGeometry(0.19, 0.2, 48), new THREE.MeshBasicMaterial({color: 0xd97706}));
  ring.position.z = 0.008; ring.visible = false; course.add(ring);
  shownReached = -2;
}
function colorCourse(reached, running) {
  const key = reached * 2 + (running ? 1 : 0);
  if (key === shownReached) return;
  shownReached = key;
  markers.forEach((d, i) => { d.material.color.set(i < reached ? 0x10b981 : (running && i === reached) ? 0xf59e0b : 0x94a3b8); });
  const cur = running && markers[reached];
  ring.visible = !!cur; if (cur) ring.position.set(cur.parent.position.x, cur.parent.position.y, 0.008);
}

// ---- trail ----
const MAX = 8000, tpos = new Float32Array(MAX * 3);
const tgeo = new THREE.BufferGeometry(); tgeo.setAttribute('position', new THREE.BufferAttribute(tpos, 3)); tgeo.setDrawRange(0, 0);
const tline = new THREE.Line(tgeo, new THREE.LineBasicMaterial({color: 0x0891b2})); tline.frustumCulled = false; scene.add(tline);
let trailLen = -1;

function resize() {
  const w = host.clientWidth, h = host.clientHeight;
  if (!w || !h) return;
  renderer.setSize(w, h, false); renderer.domElement.style.width = w + 'px'; renderer.domElement.style.height = h + 'px';
  camera.aspect = w / h; camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(host);
window.addEventListener('resize', resize);

function frame() {
  requestAnimationFrame(frame);
  if (host.hidden) return;
  const {last, trail} = window.OMNI.state();
  if (last) {
    const wps = last.waypoints || [];
    const key = JSON.stringify(wps);
    if (key !== courseKey) { courseKey = key; buildCourse(wps); }
    colorCourse(last.reached || 0, last.state === 'STARTED');
    if (last.pose) { robot.visible = true; robot.position.set(last.pose.x, last.pose.y, 0); robot.rotation.z = last.pose.yaw; }
  } else robot.visible = false;
  if (trail.length !== trailLen) {
    trailLen = trail.length;
    for (let i = 0; i < trail.length; i++) { tpos[3 * i] = trail[i][0]; tpos[3 * i + 1] = trail[i][1]; tpos[3 * i + 2] = 0.012; }
    tgeo.attributes.position.needsUpdate = true; tgeo.setDrawRange(0, trail.length);
  }
  controls.update(); renderer.render(scene, camera);
}
frame();
if (localStorage.getItem('omnirace-view') !== '"2d"') window.OMNI.setMode('3d');

// ---- winners window: the winning run replayed with the car, on its azure path ----
let win = null;
window.OMNI.winShow = (run, wps) => {
  const el = document.getElementById('win3d');
  if (!win) {
    const r = new THREE.WebGLRenderer({antialias: true}); r.setPixelRatio(window.devicePixelRatio || 1); r.setClearColor(0xf7f9fc);
    el.hidden = false; el.appendChild(r.domElement);
    document.getElementById('pathsvg').style.display = 'none';   // the flat drawing stays only as a fallback
    const sc = new THREE.Scene();
    sc.add(new THREE.HemisphereLight(0xffffff, 0xc9d3e0, 1.0));
    const sn = new THREE.DirectionalLight(0xffffff, 1.6); sn.position.set(-2, -3, 5); sc.add(sn);
    const gr = new THREE.GridHelper(8, 16, 0xaebacb, 0xdbe2ec); gr.rotation.x = Math.PI / 2; gr.position.set(1.8, 1.0, 0); sc.add(gr);
    const cam = new THREE.PerspectiveCamera(40, 4.2 / 2.9, 0.05, 60);
    cam.position.set(1.8, -0.9, 5.2);
    const ctl = new OrbitControls(cam, r.domElement); ctl.target.set(1.8, 1.0, 0); ctl.maxPolarAngle = Math.PI * 0.49; ctl.update();
    const path = new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(run.p.filter((_, i) => i % 3 === 0).map((q) => new THREE.Vector3(q[0], q[1], 0.02))), 600, 0.018, 6), new THREE.MeshBasicMaterial({color: 0x0ea5e9}));
    sc.add(path);
    wps.forEach((w, i) => {
      const d = new THREE.Mesh(new THREE.CircleGeometry(0.05, 24), new THREE.MeshBasicMaterial({color: 0x94a3b8})); d.position.set(w[0], w[1], 0.008); sc.add(d);
      const t = label(i + 1); t.position.set(w[0] + 0.07, w[1] + 0.07, 0.2); sc.add(t);
    });
    const car = makeCar(); sc.add(car);
    win = {r, sc, cam, ctl, car, t0: performance.now()};
    const loop = () => {
      requestAnimationFrame(loop);
      if (document.getElementById('win').hidden) return;
      const w = el.clientWidth, h = el.clientHeight;
      if (w && h && (win.w !== w || win.h !== h)) { win.w = w; win.h = h; r.setSize(w, h, false); r.domElement.style.width = w + 'px'; r.domElement.style.height = h + 'px'; }
      const n = run.p.length, k = ((performance.now() - win.t0) / 1000 / run.dt) % (n + 40);   // 40 samples (~2 s) rest at the end, then replay
      const q = run.p[Math.min(Math.floor(k), n - 1)];
      car.position.set(q[0], q[1], 0); car.rotation.z = q[2];
      ctl.update(); r.render(sc, cam);
    };
    loop();
  }
  win.t0 = performance.now();
};
