// Viewer and controls. The simulation itself runs in worker.js (sim-core.js); this file draws it.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { HANGAR, ROBOTS, poseAt } from './sim-core.js';

const $ = (id) => document.getElementById(id);
let stlBuf = null, result = null, playing = true, simT = 0, lastFrame = performance.now(), mode = 'live';

// ------------------------------------------------------------------ scene (z up, metres)
const view = $('view');
let renderer = null;
try {
  renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(window.devicePixelRatio);
  view.appendChild(renderer.domElement);
} catch (err) { // no WebGL: the simulation, results and downloads still work
  view.innerHTML = '<p style="padding:24px;color:#6b7385">This browser has no WebGL, so the 3D view is off. The simulation, results and downloads still work.</p>';
}
const scene = new THREE.Scene(); scene.background = new THREE.Color(0xe9ecf1);
const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 1000); camera.up.set(0, 0, 1); camera.position.set(-70, -75, 55);
const controls = new OrbitControls(camera, renderer ? renderer.domElement : view); controls.target.set(0, 0, 6);
scene.add(new THREE.HemisphereLight(0xffffff, 0x8890a0, 1.2));
const sun = new THREE.DirectionalLight(0xffffff, 1.2); sun.position.set(30, -40, 80); scene.add(sun);
function resize() { const w = view.clientWidth, h = view.clientHeight; if (renderer) renderer.setSize(w, h); camera.aspect = w / h; camera.updateProjectionMatrix(); }
window.addEventListener('resize', resize); resize();

// hangar: floor, walls as lines, catwalks, crane runway rails
const W = HANGAR.x[1] - HANGAR.x[0], D = HANGAR.y[1] - HANGAR.y[0];
const floor = new THREE.Mesh(new THREE.PlaneGeometry(W, D), new THREE.MeshLambertMaterial({ color: 0xd4d8de })); scene.add(floor);
const grid = new THREE.GridHelper(Math.max(W, D), Math.max(W, D) / 4, 0xb8bec8, 0xc8cdd5); grid.rotation.x = Math.PI / 2; grid.position.z = 0.01; scene.add(grid);
const line = (pts, color, opacity = 1) => { const g = new THREE.BufferGeometry().setFromPoints(pts.map(p => new THREE.Vector3(...p))); return new THREE.Line(g, new THREE.LineBasicMaterial({ color, transparent: opacity < 1, opacity })); };
const hx = HANGAR.x, hy = HANGAR.y;
for (const z of [HANGAR.eave]) scene.add(line([[hx[0], hy[0], z], [hx[1], hy[0], z], [hx[1], hy[1], z], [hx[0], hy[1], z], [hx[0], hy[0], z]], 0x8a93a3));
for (const [x, y] of [[hx[0], hy[0]], [hx[1], hy[0]], [hx[1], hy[1]], [hx[0], hy[1]]]) scene.add(line([[x, y, 0], [x, y, HANGAR.eave]], 0x8a93a3));
for (const x of [hx[0], hx[1]]) scene.add(line([[x, hy[0], HANGAR.eave], [x, 0, HANGAR.ridge], [x, hy[1], HANGAR.eave]], 0x8a93a3));
for (const z of HANGAR.catwalks) for (const y of [hy[0] + 0.6, hy[1] - 0.6]) scene.add(line([[hx[0], y, z], [hx[1], y, z]], 0x7a8494, 0.7));
const railMat = new THREE.MeshLambertMaterial({ color: 0xf2b134 });
for (const y of [hy[0] + 1, hy[1] - 1]) { const r = new THREE.Mesh(new THREE.BoxGeometry(W, 0.4, 0.6), railMat); r.position.set(0, y, ROBOTS.crane.railZ); scene.add(r); }

// ------------------------------------------------------------------ robot models (dimensions from data sheets)
const scanMat = new THREE.MeshLambertMaterial({ color: 0xc92a2a }), darkMat = new THREE.MeshLambertMaterial({ color: 0x2b2f36 });
function rtc300() { // Leica RTC300: about 0.2 x 0.17 x 0.36 m, rotating upper body is the moving joint
  const g = new THREE.Group();
  const base = new THREE.Mesh(new THREE.CylinderGeometry(0.1, 0.11, 0.06, 24), darkMat); base.rotation.x = Math.PI / 2; g.add(base);
  const head = new THREE.Group(); head.position.z = 0.03;
  const body = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.17, 0.3), scanMat); body.position.z = 0.15; head.add(body);
  const mirror = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.05, 0.08, 16), darkMat); mirror.position.set(0, 0, 0.2); head.add(mirror);
  g.add(head); g.userData.head = head; return g;
}
function mir250() { // MiR250: 0.80 x 0.58 x 0.30 m, telescoping mast is the moving joint
  const g = new THREE.Group();
  const body = new THREE.Mesh(new THREE.BoxGeometry(0.8, 0.58, 0.3), new THREE.MeshLambertMaterial({ color: 0x3c4a5e })); body.position.z = 0.15; g.add(body);
  const top = new THREE.Mesh(new THREE.BoxGeometry(0.78, 0.56, 0.02), new THREE.MeshLambertMaterial({ color: 0xf0f0f0 })); top.position.z = 0.31; g.add(top);
  const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.05, 1, 12), new THREE.MeshLambertMaterial({ color: 0x9aa3b2 })); mast.rotation.x = Math.PI / 2; g.add(mast);
  const sc = rtc300(); g.add(sc);
  g.userData = { mast, scanner: sc }; return g;
}
function craneRig() { // bridge, trolley, hoist cable, inverted RTC300 with sway damper frame
  const g = new THREE.Group();
  const bridge = new THREE.Mesh(new THREE.BoxGeometry(0.8, D - 2, 0.8), railMat); g.add(bridge);
  const trolley = new THREE.Mesh(new THREE.BoxGeometry(1.4, 1.4, 0.6), darkMat); g.add(trolley);
  const cable = line([[0, 0, 0], [0, 0, -1]], 0x333333); g.add(cable);
  const frame = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.5, 0.15), darkMat); g.add(frame);
  const sc = rtc300(); sc.rotation.x = Math.PI; g.add(sc);
  g.userData = { bridge, trolley, cable, frame, scanner: sc }; return g;
}
// scanner field of view: a vertical 300 degree fan that turns with the head
function fovFan(r) {
  const shape = new THREE.Shape(); const a0 = -150 * Math.PI / 180, a1 = 150 * Math.PI / 180;
  shape.moveTo(0, 0); for (let a = a0; a <= a1 + 1e-6; a += Math.PI / 60) shape.lineTo(r * Math.cos(a), r * Math.sin(a)); shape.lineTo(0, 0);
  const m = new THREE.Mesh(new THREE.ShapeGeometry(shape), new THREE.MeshBasicMaterial({ color: 0xff5252, transparent: true, opacity: 0.12, side: THREE.DoubleSide, depthWrite: false }));
  const g = new THREE.Group(); m.rotation.x = Math.PI / 2; g.add(m); return g; // fan lies in the x-z plane of the group
}

// ------------------------------------------------------------------ dynamic layers
const layers = { mesh: new THREE.Group(), cloud: new THREE.Group(), paths: new THREE.Group(), fov: new THREE.Group(), fid: new THREE.Group(), robots: new THREE.Group(), col: new THREE.Group() };
Object.values(layers).forEach(l => scene.add(l));
let crane = null, amrs = [], fans = [], sightLines = null, cloudPts = null, fidMeshes = [];

function showMesh(tris) {
  layers.mesh.clear();
  const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(tris, 3)); g.computeVertexNormals();
  layers.mesh.add(new THREE.Mesh(g, new THREE.MeshLambertMaterial({ color: 0xf7f8fa, transparent: true, opacity: 0.55, side: THREE.DoubleSide, depthWrite: false })));
  g.computeBoundingBox(); const b = g.boundingBox;
  $('meshinfo').textContent = `${(tris.length / 9).toLocaleString()} triangles, ${(b.max.x - b.min.x).toFixed(1)} x ${(b.max.y - b.min.y).toFixed(1)} x ${(b.max.z - b.min.z).toFixed(1)} m`;
}

function buildScene(R) {
  ['cloud', 'paths', 'fov', 'fid', 'robots', 'col'].forEach(k => layers[k].clear());
  // paths
  const segPath = (segs, color) => { for (const s of segs) if (s.type === 'move') layers.paths.add(line(s.path.map(p => [p[0], p[1], s.z]), color, 0.8)); else if (s.type === 'hoist' || s.type === 'mast') layers.paths.add(line([s.a, s.b], color, 0.8)); };
  segPath(R.timeline.crane.segs, 0xf08c00);
  const amrColors = [0x1971c2, 0x2f9e44, 0x9c36b5];
  R.timeline.amrs.forEach((a, k) => segPath(a.segs, amrColors[k % 3]));
  // stops
  R.report.stations.forEach(s => { const m = new THREE.Mesh(new THREE.SphereGeometry(0.25, 10, 8), new THREE.MeshBasicMaterial({ color: s.kind === 'crane' ? 0xf08c00 : 0x1971c2 })); m.position.set(...s.xyz); layers.paths.add(m); });
  // robots
  crane = craneRig(); layers.robots.add(crane);
  amrs = R.timeline.amrs.map(() => { const m = mir250(); layers.robots.add(m); return m; });
  fans = [crane, ...amrs].map(() => { const f = fovFan(6); layers.fov.add(f); return f; });
  // fiducials
  fidMeshes = R.fiducials.map(f => { const m = new THREE.Mesh(new THREE.SphereGeometry(0.22, 12, 8), new THREE.MeshBasicMaterial({ color: 0x111111 })); m.position.set(...f); layers.fid.add(m); return m; });
  sightLines = new THREE.LineSegments(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0x00a3a3, transparent: true, opacity: 0.6 })); layers.fid.add(sightLines);
  // scanned points, revealed as each scan finishes
  const n = R.firstSeen.length; let m = 0; for (let i = 0; i < n; i++) if (R.firstSeen[i] >= 0) m++;
  const pos = new Float32Array(m * 3), col = new Float32Array(m * 3), t = new Float32Array(m); let k = 0;
  const order = []; for (let i = 0; i < n; i++) if (R.firstSeen[i] >= 0) order.push(i);
  order.sort((a, b) => R.firstSeen[a] - R.firstSeen[b]);
  for (const i of order) { pos.set(R.pts.subarray(i * 3, i * 3 + 3), k * 3); const c = R.src[i] === 0 ? [0.95, 0.55, 0.0] : [0.1, 0.45, 0.85]; col.set(c, k * 3); t[k] = R.firstSeen[i]; k++; }
  const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(pos, 3)); g.setAttribute('color', new THREE.BufferAttribute(col, 3));
  cloudPts = new THREE.Points(g, new THREE.PointsMaterial({ size: 0.06, vertexColors: true })); cloudPts.userData.t = t; layers.cloud.add(cloudPts);
  // collisions
  R.report.collision_events.forEach(e => { const s = new THREE.Mesh(new THREE.SphereGeometry(0.6, 16, 12), new THREE.MeshBasicMaterial({ color: 0xff0000, transparent: true, opacity: 0.6 })); s.position.set(...e.pos); s.userData.t0 = e.t0; layers.col.add(s); });
  applyToggles();
}

function placeRobots(t) {
  const R = result; if (!R) return;
  const tl = R.timeline, seen = [];
  const cp = poseAt(tl.crane, t, true), u = crane.userData;
  u.bridge.position.set(cp.pos[0], 0, ROBOTS.crane.railZ); u.trolley.position.set(cp.pos[0], cp.pos[1], ROBOTS.crane.railZ - 0.6);
  u.cable.geometry.setFromPoints([new THREE.Vector3(cp.pos[0], cp.pos[1], ROBOTS.crane.railZ - 0.9), new THREE.Vector3(cp.pos[0], cp.pos[1], cp.pos[2] + 0.45)]);
  u.frame.position.set(cp.pos[0], cp.pos[1], cp.pos[2] + 0.45); u.scanner.position.set(cp.pos[0], cp.pos[1], cp.pos[2] + 0.35);
  u.scanner.userData.head.rotation.z = cp.yaw;
  setFan(fans[0], cp, true); if (cp.phase === 'scan') seen.push([cp.pos, cp.station]);
  amrs.forEach((m, k) => {
    const p = poseAt(tl.amrs[k], t, false), d = m.userData;
    m.position.set(p.pos[0], p.pos[1], 0);
    const mastLen = Math.max(0.05, p.pos[2] - 0.35); d.mast.scale.set(1, mastLen, 1); d.mast.position.z = 0.32 + mastLen / 2;
    d.scanner.position.z = p.pos[2] - 0.05; d.scanner.userData.head.rotation.z = p.yaw;
    setFan(fans[k + 1], p, false); if (p.phase === 'scan') seen.push([p.pos, p.station]);
  });
  // sight lines from each scanning robot to the targets its scan registers to
  const v = [];
  for (const [o, si] of seen) for (const j of R.report.stations[si].targets) v.push(...o, ...R.fiducials[j]);
  sightLines.geometry.setAttribute('position', new THREE.Float32BufferAttribute(v, 3));
  // revealed points and collision markers
  const tt = cloudPts.userData.t; let lo = 0, hi = tt.length; while (lo < hi) { const mid = (lo + hi) >> 1; if (tt[mid] <= t) lo = mid + 1; else hi = mid; }
  cloudPts.geometry.setDrawRange(0, lo);
  layers.col.children.forEach(s => (s.visible = t >= s.userData.t0));
  $('clock').textContent = `${fmt(t)} of ${fmt(tl.total)}  |  crane: ${cp.phase}  |  ` + amrs.map((_, k) => `robot ${k + 1}: ${poseAt(tl.amrs[k], t, false).phase}`).join(', ');
}
function setFan(f, p, inverted) { f.visible = p.phase === 'scan' && $('showFov').checked; f.position.set(...p.pos); f.rotation.set(0, 0, p.yaw); f.children[0].rotation.set(Math.PI / 2, inverted ? Math.PI : 0, 0); }
const fmt = (s) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;

// ------------------------------------------------------------------ results panel
function showResults(R) {
  const r = R.report, pct = (x) => (x * 100).toFixed(1) + '%';
  const rows = [['Coverage within 100 mm', pct(r.coverage_100mm)], ['Coverage within 3 mm', pct(r.coverage_3mm)], ['RMS point error', r.rms_point_error_mm.toFixed(2) + ' mm'],
    ['Coverage to accuracy ratio', r.ratio.toFixed(1)], ['Time to full scan', r.time_to_full_scan_min.toFixed(1) + ' min'], ['Stops (crane + ground)', `${r.crane_stations} + ${r.ground_stations}`],
    ['Collisions', r.collisions], ['Minimum clearance', r.min_clearance_m.toFixed(2) + ' m'], ['Fewest targets in one scan', r.min_targets_per_scan]];
  $('mtable').innerHTML = rows.map(([a, b]) => `<tr><td>${a}</td><td>${b}</td></tr>`).join('');
  $('collog').innerHTML = r.collision_events.length ? r.collision_events.map(e => `<li class="bad">${fmt(e.t0)} ${e.robot} hit ${e.with}</li>`).join('') : '<li class="good">No collisions recorded. Checked every 0.5 s against the aircraft, the hangar and the other robots.</li>';
  // coverage over time
  const c = $('covchart'), x = c.getContext('2d'), T = R.timeline.total, fs = R.firstSeen, n = fs.length;
  x.clearRect(0, 0, c.width, c.height); x.strokeStyle = '#c5cbd5'; x.strokeRect(30, 5, c.width - 35, c.height - 25);
  const bins = 100, h = new Float64Array(bins + 1); for (let i = 0; i < n; i++) if (fs[i] >= 0) h[Math.min(bins, Math.ceil(fs[i] / T * bins))]++;
  x.beginPath(); let acc = 0; for (let b = 0; b <= bins; b++) { acc += h[b]; const px = 30 + (c.width - 35) * b / bins, py = 5 + (c.height - 25) * (1 - acc / n); b ? x.lineTo(px, py) : x.moveTo(px, py); }
  x.strokeStyle = '#2257d6'; x.lineWidth = 2; x.stroke(); x.fillStyle = '#6b7385'; x.font = '10px system-ui';
  x.fillText('100%', 2, 12); x.fillText('0', 18, c.height - 20); x.fillText('coverage over time', 34, c.height - 6); x.fillText(fmt(T), c.width - 30, c.height - 6);
  $('metrics').hidden = false;
}
function download(name, data, type) { const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([data], { type })); a.download = name; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 5000); }

// ------------------------------------------------------------------ controls
async function loadStl(buf) { stlBuf = buf; const { parseSTL } = await import('./sim-core.js'); showMesh(parseSTL(buf.slice(0))); $('live').disabled = $('bg').disabled = false; }
$('stl').onchange = async (e) => { const f = e.target.files[0]; if (f) loadStl(await f.arrayBuffer()); };
$('sample').onclick = async () => { $('meshinfo').textContent = 'Loading the sample aircraft...'; const r = await fetch(new URL('../../input/b787_10.stl', import.meta.url)).catch(() => null); if (!r || !r.ok) { $('meshinfo').textContent = 'The sample aircraft is not included here. Upload an STL instead.'; return; } loadStl(await r.arrayBuffer()); };
function start(m) {
  if (!stlBuf) return; mode = m; result = null; $('metrics').hidden = true; $('playback').hidden = true; $('live').disabled = $('bg').disabled = true;
  const w = new Worker(new URL('./worker.js', import.meta.url), { type: 'module' });
  w.onmessage = (e) => {
    const d = e.data;
    if (d.type === 'progress') $('progress').textContent = d.msg;
    if (d.type === 'error') { $('progress').textContent = 'Error: ' + d.msg; $('live').disabled = $('bg').disabled = false; }
    if (d.type === 'done') {
      result = d; buildScene(d); showResults(d); $('live').disabled = $('bg').disabled = false;
      $('progress').textContent = mode === 'live' ? 'Playing the run. Use the speed slider to fast-forward.' : 'Background run finished. The report and point cloud are ready to download.';
      $('playback').hidden = false; simT = mode === 'live' ? 0 : d.timeline.total; playing = mode === 'live'; $('play').textContent = playing ? 'Pause' : 'Play';
      if (mode === 'background') { download('scan.ply', d.ply, 'application/octet-stream'); download('report.html', d.html, 'text/html'); }
      w.terminate();
    }
  };
  w.postMessage({ stl: stlBuf.slice(0), opts: { nAmr: Number($('robots').value), evalSamples: Number($('samples').value) } });
}
$('live').onclick = () => start('live');
$('bg').onclick = () => start('background');
$('play').onclick = () => { if (result && simT >= result.timeline.total) simT = 0; playing = !playing; $('play').textContent = playing ? 'Pause' : 'Play'; };
$('speed').oninput = () => ($('speedv').textContent = $('speed').value + 'x');
$('scrub').oninput = () => { if (result) { simT = result.timeline.total * $('scrub').value / 1000; } };
$('dlply').onclick = () => result && download('scan.ply', result.ply, 'application/octet-stream');
$('dljson').onclick = () => result && download('report.json', JSON.stringify(result.report, null, 1), 'application/json');
$('dlhtml').onclick = () => result && download('report.html', result.html, 'text/html');
function applyToggles() { layers.mesh.visible = $('showMesh').checked; layers.cloud.visible = $('showCloud').checked; layers.paths.visible = $('showPaths').checked; layers.fid.visible = $('showFid').checked; }
['showMesh', 'showCloud', 'showPaths', 'showFov', 'showFid'].forEach(id => ($(id).onchange = applyToggles));

// ------------------------------------------------------------------ loop
function frame(now) {
  const dt = (now - lastFrame) / 1000; lastFrame = now;
  if (result) {
    if (playing) { simT = Math.min(result.timeline.total, simT + dt * Number($('speed').value)); if (simT >= result.timeline.total) { playing = false; $('play').textContent = 'Play'; } }
    $('scrub').value = Math.round(1000 * simT / result.timeline.total); placeRobots(simT);
  }
  controls.update(); if (renderer) renderer.render(scene, camera); requestAnimationFrame(frame);
}
requestAnimationFrame(frame);
