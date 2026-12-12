// Hangar Scan Challenge: robotic laser-scanner simulation core.
// Plain JavaScript with no dependencies, so it runs in a browser Web Worker and in Node (cli.js).
// Pipeline: STL -> BVH -> plan scan stops -> simulate scans with sensor errors -> timeline with robot
// motion and joints -> collision checks -> stitched point cloud (PLY) and report.

// ------------------------------------------------------------------ configuration
export const HANGAR = {
  x: [-40, 40], y: [-36, 36], eave: 24, ridge: 31,
  catwalks: [6, 12], hookMinZ: 19.5, keepClearZ: 18,
};

// Leica RTC300 (sensors.json has the same figures with the data-sheet link)
export const SENSOR = {
  name: 'Leica RTC300', rMin: 0.5, rMax: 40, angStepMrad: 0.6, rangeNoiseMm: 0.2, rangeBiasMm: 0.6,
  angSigmaUrad: 48.5, ptsPerS: 1.0e6, incMaxDeg: 80, blindHalfDeg: 30, overheadS: 8,
  regPosMm: 0.5, regRotUrad: 35, craneSwayMm: 0.3,
};

export const ROBOTS = {
  amr: { name: 'MiR250', len: 0.80, wid: 0.58, hgt: 0.30, speed: 1.0, mastSpeed: 0.1, settle: 5 },
  crane: { speed: 1.0, hoistSpeed: 0.5, settle: 20, railZ: 22.0 },
};

export const DEFAULTS = {
  grid: 3.0, craneZ: [3.0, 5.0, 7.0, 9.5, 12.0], groundZ: [1.0, 1.8], planSamples: 24000,
  evalSamples: 200000, qRange: 20, qIncDeg: 70, minGain: 0.006, fillGain: 0.002, nAmr: 2, seed: 7,
  stationClear: 1.0, minTargets: 3,
};

export const REGIONS = ['fuselage_upper', 'fuselage_lower', 'wing_left_upper', 'wing_left_lower',
  'wing_right_upper', 'wing_right_lower', 'htail_upper', 'htail_lower', 'fin',
  'nacelle_left', 'nacelle_right', 'pylons', 'nose_gear', 'main_gear'];

// ------------------------------------------------------------------ small helpers
export function mulberry32(a) {
  return function () {
    a |= 0; a = (a + 0x6D2B79F5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
function makeGauss(rand) {
  let spare = null;
  return function (sigma = 1) {
    if (spare !== null) { const s = spare; spare = null; return s * sigma; }
    let u = 0, v = 0; while (u === 0) u = rand(); v = rand();
    const m = Math.sqrt(-2 * Math.log(u));
    spare = m * Math.sin(2 * Math.PI * v);
    return m * Math.cos(2 * Math.PI * v) * sigma;
  };
}
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const len = (a) => Math.hypot(a[0], a[1], a[2]);
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

// ------------------------------------------------------------------ STL
export function parseSTL(buf) {
  const dv = new DataView(buf);
  const n = buf.byteLength >= 84 ? dv.getUint32(80, true) : 0;
  if (n > 0 && 84 + n * 50 === buf.byteLength) {
    const pos = new Float32Array(n * 9);
    for (let i = 0; i < n; i++) {
      const o = 84 + i * 50 + 12;
      for (let k = 0; k < 9; k++) pos[i * 9 + k] = dv.getFloat32(o + k * 4, true);
    }
    return pos;
  }
  const text = new TextDecoder().decode(new Uint8Array(buf));
  const re = /vertex\s+([-\d.eE+]+)\s+([-\d.eE+]+)\s+([-\d.eE+]+)/g;
  const v = []; let m;
  while ((m = re.exec(text))) v.push(+m[1], +m[2], +m[3]);
  if (v.length === 0 || v.length % 9) throw new Error('Could not read the STL file (neither binary nor ASCII).');
  return new Float32Array(v);
}

// ------------------------------------------------------------------ mesh + BVH
export class Mesh {
  constructor(pos) {
    const T = pos.length / 9; this.T = T;
    this.v0 = new Float64Array(T * 3); this.e1 = new Float64Array(T * 3); this.e2 = new Float64Array(T * 3);
    this.nrm = new Float64Array(T * 3); this.area = new Float64Array(T);
    const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
    const cen = new Float64Array(T * 3), bmin = new Float64Array(T * 3), bmax = new Float64Array(T * 3);
    let total = 0;
    for (let t = 0; t < T; t++) {
      const a = [pos[t * 9], pos[t * 9 + 1], pos[t * 9 + 2]];
      const b = [pos[t * 9 + 3], pos[t * 9 + 4], pos[t * 9 + 5]];
      const c = [pos[t * 9 + 6], pos[t * 9 + 7], pos[t * 9 + 8]];
      const e1 = sub(b, a), e2 = sub(c, a), n = cross(e1, e2), l = len(n);
      for (let k = 0; k < 3; k++) {
        this.v0[t * 3 + k] = a[k]; this.e1[t * 3 + k] = e1[k]; this.e2[t * 3 + k] = e2[k];
        this.nrm[t * 3 + k] = l > 0 ? n[k] / l : 0;
        bmin[t * 3 + k] = Math.min(a[k], b[k], c[k]); bmax[t * 3 + k] = Math.max(a[k], b[k], c[k]);
        cen[t * 3 + k] = (a[k] + b[k] + c[k]) / 3;
        lo[k] = Math.min(lo[k], bmin[t * 3 + k]); hi[k] = Math.max(hi[k], bmax[t * 3 + k]);
      }
      this.area[t] = l / 2; total += l / 2;
    }
    this.totalArea = total; this.lo = lo; this.hi = hi;
    this._build(cen, bmin, bmax);
  }

  _build(cen, bmin, bmax) {
    const T = this.T, LEAF = 4;
    const idx = new Int32Array(T); for (let i = 0; i < T; i++) idx[i] = i;
    const maxNodes = 2 * Math.ceil(T / LEAF) * 2 + 8;
    const nb = new Float64Array(maxNodes * 6), left = new Int32Array(maxNodes), start = new Int32Array(maxNodes), count = new Int32Array(maxNodes);
    let nNodes = 0;
    const self = this;
    function build(s, e) {
      const node = nNodes++;
      let x0 = Infinity, y0 = Infinity, z0 = Infinity, x1 = -Infinity, y1 = -Infinity, z1 = -Infinity;
      let c0 = [Infinity, Infinity, Infinity], c1 = [-Infinity, -Infinity, -Infinity];
      for (let i = s; i < e; i++) {
        const t = idx[i];
        x0 = Math.min(x0, bmin[t * 3]); y0 = Math.min(y0, bmin[t * 3 + 1]); z0 = Math.min(z0, bmin[t * 3 + 2]);
        x1 = Math.max(x1, bmax[t * 3]); y1 = Math.max(y1, bmax[t * 3 + 1]); z1 = Math.max(z1, bmax[t * 3 + 2]);
        for (let k = 0; k < 3; k++) { c0[k] = Math.min(c0[k], cen[t * 3 + k]); c1[k] = Math.max(c1[k], cen[t * 3 + k]); }
      }
      nb.set([x0, y0, z0, x1, y1, z1], node * 6);
      if (e - s <= LEAF) { left[node] = -1; start[node] = s; count[node] = e - s; return node; }
      let ax = 0; const ext = [c1[0] - c0[0], c1[1] - c0[1], c1[2] - c0[2]];
      if (ext[1] > ext[ax]) ax = 1; if (ext[2] > ext[ax]) ax = 2;
      const sub = Array.from(idx.subarray(s, e)).sort((a, b) => cen[a * 3 + ax] - cen[b * 3 + ax]);
      idx.set(sub, s);
      const mid = (s + e) >> 1;
      const l = build(s, mid); const r = build(mid, e);
      left[node] = l; start[node] = r; count[node] = 0;
      return node;
    }
    build(0, T);
    this.idx = idx; this.nb = nb; this.left = left; this.start = start; this.count = count; this.nNodes = nNodes;
    self.stack = new Int32Array(256);
  }

  _rayTri(t, ox, oy, oz, dx, dy, dz, tmax) {
    const i = t * 3, e1 = this.e1, e2 = this.e2, v0 = this.v0;
    const px = dy * e2[i + 2] - dz * e2[i + 1], py = dz * e2[i] - dx * e2[i + 2], pz = dx * e2[i + 1] - dy * e2[i];
    const det = e1[i] * px + e1[i + 1] * py + e1[i + 2] * pz;
    if (det > -1e-12 && det < 1e-12) return -1;
    const inv = 1 / det;
    const tx = ox - v0[i], ty = oy - v0[i + 1], tz = oz - v0[i + 2];
    const u = (tx * px + ty * py + tz * pz) * inv; if (u < 0 || u > 1) return -1;
    const qx = ty * e1[i + 2] - tz * e1[i + 1], qy = tz * e1[i] - tx * e1[i + 2], qz = tx * e1[i + 1] - ty * e1[i];
    const v = (dx * qx + dy * qy + dz * qz) * inv; if (v < 0 || u + v > 1) return -1;
    const d = (e2[i] * qx + e2[i + 1] * qy + e2[i + 2] * qz) * inv;
    return d > 1e-6 && d < tmax ? d : -1;
  }

  // nearest hit distance along a unit ray (Infinity if none); anyHit=true returns as soon as one is found
  ray(o, d, tmax = Infinity, anyHit = false) {
    const ox = o[0], oy = o[1], oz = o[2], dx = d[0], dy = d[1], dz = d[2];
    const ix = 1 / dx, iy = 1 / dy, iz = 1 / dz, nb = this.nb;
    let best = tmax, sp = 0; const st = this.stack; st[sp++] = 0;
    while (sp > 0) {
      const n = st[--sp], b = n * 6;
      let t0 = (nb[b] - ox) * ix, t1 = (nb[b + 3] - ox) * ix; if (t0 > t1) { const q = t0; t0 = t1; t1 = q; }
      let u0 = (nb[b + 1] - oy) * iy, u1 = (nb[b + 4] - oy) * iy; if (u0 > u1) { const q = u0; u0 = u1; u1 = q; }
      if (u0 > t0) t0 = u0; if (u1 < t1) t1 = u1;
      let w0 = (nb[b + 2] - oz) * iz, w1 = (nb[b + 5] - oz) * iz; if (w0 > w1) { const q = w0; w0 = w1; w1 = q; }
      if (w0 > t0) t0 = w0; if (w1 < t1) t1 = w1;
      if (t1 < Math.max(t0, 0) || t0 > best) continue;
      if (this.left[n] < 0) {
        const s = this.start[n], e = s + this.count[n];
        for (let k = s; k < e; k++) {
          const h = this._rayTri(this.idx[k], ox, oy, oz, dx, dy, dz, best);
          if (h > 0) { best = h; if (anyHit) return h; }
        }
      } else { st[sp++] = this.left[n]; st[sp++] = this.start[n]; }
    }
    return best < tmax ? best : Infinity;
  }

  // closest distance from point p to the mesh, searching no further than rmax (returns rmax if none closer)
  distance(p, rmax = 5) {
    let best2 = rmax * rmax, sp = 0; const st = this.stack, nb = this.nb; st[sp++] = 0;
    while (sp > 0) {
      const n = st[--sp], b = n * 6;
      let d2 = 0;
      for (let k = 0; k < 3; k++) {
        const v = p[k] < nb[b + k] ? nb[b + k] - p[k] : p[k] > nb[b + 3 + k] ? p[k] - nb[b + 3 + k] : 0; d2 += v * v;
      }
      if (d2 >= best2) continue;
      if (this.left[n] < 0) {
        const s = this.start[n], e = s + this.count[n];
        for (let k = s; k < e; k++) { const q = this._pointTri2(this.idx[k], p); if (q < best2) best2 = q; }
      } else { st[sp++] = this.left[n]; st[sp++] = this.start[n]; }
    }
    return Math.sqrt(best2);
  }

  _pointTri2(t, p) { // squared distance point-triangle (Ericson, Real-Time Collision Detection 5.1.5)
    const i = t * 3;
    const a = [this.v0[i], this.v0[i + 1], this.v0[i + 2]];
    const ab = [this.e1[i], this.e1[i + 1], this.e1[i + 2]], ac = [this.e2[i], this.e2[i + 1], this.e2[i + 2]];
    const ap = sub(p, a); const d1 = dot(ab, ap), d2 = dot(ac, ap);
    let q;
    if (d1 <= 0 && d2 <= 0) q = a;
    else {
      const bp = [ap[0] - ab[0], ap[1] - ab[1], ap[2] - ab[2]]; const d3 = dot(ab, bp), d4 = dot(ac, bp);
      if (d3 >= 0 && d4 <= d3) q = [a[0] + ab[0], a[1] + ab[1], a[2] + ab[2]];
      else {
        const vc = d1 * d4 - d3 * d2;
        if (vc <= 0 && d1 >= 0 && d3 <= 0) { const v = d1 / (d1 - d3); q = [a[0] + v * ab[0], a[1] + v * ab[1], a[2] + v * ab[2]]; }
        else {
          const cp = [ap[0] - ac[0], ap[1] - ac[1], ap[2] - ac[2]]; const d5 = dot(ab, cp), d6 = dot(ac, cp);
          if (d6 >= 0 && d5 <= d6) q = [a[0] + ac[0], a[1] + ac[1], a[2] + ac[2]];
          else {
            const vb = d5 * d2 - d1 * d6;
            if (vb <= 0 && d2 >= 0 && d6 <= 0) { const w = d2 / (d2 - d6); q = [a[0] + w * ac[0], a[1] + w * ac[1], a[2] + w * ac[2]]; }
            else {
              const va = d3 * d6 - d5 * d4;
              if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
                const w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                q = [a[0] + ab[0] + w * (ac[0] - ab[0]), a[1] + ab[1] + w * (ac[1] - ab[1]), a[2] + ab[2] + w * (ac[2] - ab[2])];
              } else {
                const den = 1 / (va + vb + vc), v = vb * den, w = vc * den;
                q = [a[0] + ab[0] * v + ac[0] * w, a[1] + ab[1] * v + ac[1] * w, a[2] + ab[2] * v + ac[2] * w];
              }
            }
          }
        }
      }
    }
    const d = sub(p, q); return dot(d, d);
  }

  // area-weighted surface samples with face normals
  sample(n, rand) {
    const cum = new Float64Array(this.T); let s = 0;
    for (let t = 0; t < this.T; t++) { s += this.area[t]; cum[t] = s; }
    const P = new Float64Array(n * 3), N = new Float64Array(n * 3);
    for (let i = 0; i < n; i++) {
      const r = rand() * s; let lo = 0, hi = this.T - 1;
      while (lo < hi) { const m = (lo + hi) >> 1; if (cum[m] < r) lo = m + 1; else hi = m; }
      const t = lo; let u = rand(), v = rand(); if (u + v > 1) { u = 1 - u; v = 1 - v; }
      for (let k = 0; k < 3; k++) {
        P[i * 3 + k] = this.v0[t * 3 + k] + u * this.e1[t * 3 + k] + v * this.e2[t * 3 + k];
        N[i * 3 + k] = this.nrm[t * 3 + k];
      }
    }
    return { P, N, n };
  }
}

// ------------------------------------------------------------------ regions (787 heuristics, same as sim/geom.py)
export function labelRegions(P, N, n) {
  const lab = new Int8Array(n).fill(-1);
  for (let i = 0; i < n; i++) {
    const x = P[i * 3], y = P[i * 3 + 1], z = P[i * 3 + 2], ay = Math.abs(y), nz = N[i * 3 + 2], ny = N[i * 3 + 1];
    const gear = z < 1.85 && ay < 6 && x > -6 && x < 6;
    const noseGear = z < 1.85 && ay < 1.5 && x > 15;
    const rn = Math.hypot(ay - 10, z - 2.7);
    const box = x > 0.5 && x < 13.5 && ay > 6.5 && ay < 13.5;
    const nac = box && rn < 2.05 && !gear;
    const pylon = box && !nac && rn < 3.3 && z > 3.6 && Math.abs(nz) < 0.55;
    const fin = x < -20 && ay < 1.0 && z > 7.4 && Math.abs(ny) > 0.6;
    const htail = x < -24 && ay > 1.8 && z > 4.0 && !fin;
    const fus = ay <= 3.35 && !gear && !noseGear && !fin && !htail;
    const up = nz >= 0;
    let r;
    if (gear) r = 13; else if (noseGear) r = 12; else if (pylon) r = 11;
    else if (nac) r = y > 0 ? 9 : 10; else if (fin) r = 8; else if (htail) r = up ? 6 : 7;
    else if (fus) r = up ? 0 : 1; else r = y > 0 ? (up ? 2 : 3) : (up ? 4 : 5);
    lab[i] = r;
  }
  return lab;
}

// ------------------------------------------------------------------ scanner visibility
export function scanSeconds() {
  const step = SENSOR.angStepMrad * 1e-3;
  return (Math.PI / step) * ((300 * Math.PI / 180) / step) / SENSOR.ptsPerS + SENSOR.overheadS;
}

// returns arrays of visible sample indices with range and cosine of incidence
function visibleFrom(mesh, S, o, kind, cosMax) {
  const out = [], rs = [], cs = [];
  const lim = Math.cos(SENSOR.blindHalfDeg * Math.PI / 180);
  const { P, N, n } = S;
  for (let i = 0; i < n; i++) {
    const dx = o[0] - P[i * 3], dy = o[1] - P[i * 3 + 1], dz = o[2] - P[i * 3 + 2];
    const r = Math.sqrt(dx * dx + dy * dy + dz * dz);
    if (r < SENSOR.rMin || r > SENSOR.rMax) continue;
    const ux = dx / r, uy = dy / r, uz = dz / r;
    const ci = ux * N[i * 3] + uy * N[i * 3 + 1] + uz * N[i * 3 + 2];
    if (ci <= cosMax) continue;
    const vz = -uz; // direction scanner -> point
    if (kind === 'crane' ? vz >= lim : vz <= -lim) continue; // blind cone at the mount
    const e = 2e-3;
    const st = [P[i * 3] + N[i * 3] * e, P[i * 3 + 1] + N[i * 3 + 1] * e, P[i * 3 + 2] + N[i * 3 + 2] * e];
    if (mesh.ray(st, [ux, uy, uz], r - 1e-3, true) < Infinity) continue;
    out.push(i); rs.push(r); cs.push(ci);
  }
  return { idx: out, r: rs, c: cs };
}

// ------------------------------------------------------------------ planner
function underside(mesh, x, y) { // lowest aircraft surface above floor point (x, y)
  const h = mesh.ray([x, y, -0.5], [0, 0, 1]);
  return h === Infinity ? Infinity : h - 0.5;
}

export function candidates(mesh, cfg) {
  const C = [];
  const lo = mesh.lo, hi = mesh.hi;
  for (let x = lo[0] - 2; x <= hi[0] + 2.01; x += cfg.grid)
    for (let y = lo[1] - 2; y <= hi[1] + 2.01; y += cfg.grid)
      for (const z of cfg.craneZ) {
        if (z >= HANGAR.keepClearZ - 0.5) continue;
        if (x < HANGAR.x[0] + 1 || x > HANGAR.x[1] - 1 || y < HANGAR.y[0] + 1 || y > HANGAR.y[1] - 1) continue;
        const o = [x, y, z];
        if (mesh.distance(o, cfg.stationClear) < cfg.stationClear) continue;
        if (mesh.ray([x, y, z + 0.05], [0, 0, 1]) < Infinity) continue; // cables need a clear line up
        C.push({ kind: 'crane', o });
      }
  for (let x = HANGAR.x[0] + 1.5; x <= HANGAR.x[1] - 1.5; x += cfg.grid)
    for (let y = HANGAR.y[0] + 2; y <= HANGAR.y[1] - 2; y += cfg.grid)
      for (const z of cfg.groundZ) {
        const o = [x, y, z];
        if (mesh.distance(o, cfg.stationClear) < cfg.stationClear) continue;
        let ok = true;
        for (const [ddx, ddy] of [[0, 0], [0.6, 0], [-0.6, 0], [0, 0.6], [0, -0.6]])
          if (underside(mesh, x + ddx, y + ddy) < z + 0.6) { ok = false; break; }
        if (ok && mesh.distance([x, y, 0.2], 0.85) < 0.85) ok = false; // robot body clears the gear
        if (ok) C.push({ kind: 'ground', o });
      }
  // every stop must see at least 3 fixed targets, so its scan can be registered on its own
  const F = fiducials();
  return C.filter(c => targetsSeen(mesh, c.o, c.kind, F).length >= cfg.minTargets);
}

export function plan(mesh, cfg, progress = () => {}) {
  const rand = mulberry32(cfg.seed);
  const S = mesh.sample(cfg.planSamples, rand);
  const C = candidates(mesh, cfg);
  progress(`Planner: ${C.length} candidate stops`, 0.1);
  const cosMax = Math.cos(SENSOR.incMaxDeg * Math.PI / 180), cosQ = Math.cos(cfg.qIncDeg * Math.PI / 180);
  const rowsQ = [], rowsV = [];
  for (let i = 0; i < C.length; i++) {
    const v = visibleFrom(mesh, S, C[i].o, C[i].kind, cosMax);
    const q = [];
    for (let k = 0; k < v.idx.length; k++) if (v.r[k] <= cfg.qRange && v.c[k] > cosQ) q.push(v.idx[k]);
    rowsQ.push(Int32Array.from(q)); rowsV.push(Int32Array.from(v.idx));
    if (i % 100 === 0) progress(`Planner: visibility ${i}/${C.length}`, 0.1 + 0.6 * i / C.length);
  }
  const ts = scanSeconds();
  const cost = C.map(c => (ts + (c.kind === 'crane' ? 45 : 20)) / 60);
  const w = 1 / S.n;
  function greedy(rows, covered, minGain, maxN) {
    const chosen = [];
    while (chosen.length < maxN) {
      let best = 0, bi = -1;
      for (let i = 0; i < rows.length; i++) {
        if (chosen.includes(i)) continue;
        const r = rows[i]; let g = 0;
        for (let k = 0; k < r.length; k++) if (!covered[r[k]]) g += w;
        g /= cost[i];
        if (g > best) { best = g; bi = i; }
      }
      if (bi < 0 || best * cost[bi] < minGain) break;
      chosen.push(bi); for (const k of rows[bi]) covered[k] = 1;
    }
    return chosen;
  }
  const covQ = new Uint8Array(S.n);
  const ch1 = greedy(rowsQ, covQ, cfg.minGain, 200);
  const covV = new Uint8Array(S.n); for (const i of ch1) for (const k of rowsV[i]) covV[k] = 1;
  const ch2 = greedy(rowsV, covV, cfg.fillGain, 60);
  const chosen = [...new Set([...ch1, ...ch2])];
  progress(`Planner: chose ${chosen.length} stops`, 0.75);
  return chosen.map(i => C[i]);
}

// ------------------------------------------------------------------ fiducials (fixed targets)
export function fiducials() {
  const F = [];
  for (const x of [-30, -10, 10, 30]) { F.push([x, HANGAR.y[0] + 0.05, 3]); F.push([x, HANGAR.y[1] - 0.05, 3]); }
  for (const y of [-18, 18]) { F.push([HANGAR.x[0] + 0.05, y, 3]); F.push([HANGAR.x[1] - 0.05, y, 3]); }
  for (const z of HANGAR.catwalks) for (const x of [-25, 25]) { F.push([x, HANGAR.y[0] + 1.2, z + 1.1]); F.push([x, HANGAR.y[1] - 1.2, z + 1.1]); }
  for (const [x, y] of [[-36, -32], [36, -32], [-36, 32], [36, 32]]) F.push([x, y, 0.01]);
  return F; // 24 targets
}
function targetsSeen(mesh, o, kind, F) {
  const lim = Math.cos(SENSOR.blindHalfDeg * Math.PI / 180); const seen = [];
  F.forEach((f, j) => {
    const d = sub(f, o), r = len(d); if (r > SENSOR.rMax || r < SENSOR.rMin) return;
    const u = [d[0] / r, d[1] / r, d[2] / r];
    if (kind === 'crane' ? u[2] >= lim : u[2] <= -lim) return;
    if (mesh.ray(o, u, r - 0.05, true) < Infinity) return;
    seen.push(j);
  });
  return seen;
}

// ------------------------------------------------------------------ scan simulation and scoring
export function simulateScans(mesh, stations, cfg, scanEnd, progress = () => {}) {
  const rand = mulberry32(cfg.seed + 2), gauss = makeGauss(rand);
  const S = mesh.sample(cfg.evalSamples, rand);
  const n = S.n, { P, N } = S;
  const bestErr = new Float64Array(n).fill(Infinity), normErr = new Float64Array(n);
  const meas = new Float32Array(n * 3), src = new Uint8Array(n), station = new Int16Array(n).fill(-1);
  const firstSeen = new Float64Array(n).fill(Infinity);
  const cosMax = Math.cos(SENSOR.incMaxDeg * Math.PI / 180), step = SENSOR.angStepMrad * 1e-3;
  stations.forEach((s, si) => {
    const v = visibleFrom(mesh, S, s.o, s.kind, cosMax);
    const t = [gauss(SENSOR.regPosMm / 1000), gauss(SENSOR.regPosMm / 1000), gauss(SENSOR.regPosMm / 1000)];
    if (s.kind === 'crane') for (let k = 0; k < 3; k++) t[k] += gauss(SENSOR.craneSwayMm / 1000);
    const a = [gauss(SENSOR.regRotUrad * 1e-6), gauss(SENSOR.regRotUrad * 1e-6), gauss(SENSOR.regRotUrad * 1e-6)];
    const bias = gauss(SENSOR.rangeBiasMm / 1000);
    for (let k = 0; k < v.idx.length; k++) {
      const i = v.idx[k], r = v.r[k], ci = v.c[k];
      const p = [P[i * 3], P[i * 3 + 1], P[i * 3 + 2]], nn = [N[i * 3], N[i * 3 + 1], N[i * 3 + 2]];
      const u = [(p[0] - s.o[0]) / r, (p[1] - s.o[1]) / r, (p[2] - s.o[2]) / r];
      const er = bias * (1 + r / 100) + gauss(SENSOR.rangeNoiseMm / 1000 * Math.max(1, r / 10));
      let e1 = cross(u, [0, 0, 1]); const l1 = len(e1) || 1; e1 = [e1[0] / l1, e1[1] / l1, e1[2] / l1];
      const e2 = cross(u, e1);
      const p1 = gauss(SENSOR.angSigmaUrad * 1e-6) * r, p2 = gauss(SENSOR.angSigmaUrad * 1e-6) * r;
      const lever = [p[0] - s.o[0], p[1] - s.o[1], p[2] - s.o[2]], rot = cross(a, lever);
      const err = [0, 1, 2].map(j => u[j] * er + e1[j] * p1 + e2[j] * p2 + t[j] + rot[j]);
      // nearest scan point lies up to half the point spacing away in the surface plane
      const sp = r * step / Math.max(ci, 0.17);
      let tg = cross(nn, [gauss(), gauss(), gauss()]); const lt = len(tg) || 1; tg = [tg[0] / lt, tg[1] / lt, tg[2] / lt];
      const off = rand() * 0.5 * sp;
      const tot = Math.hypot(err[0] + tg[0] * off, err[1] + tg[1] * off, err[2] + tg[2] * off);
      if (scanEnd && scanEnd[si] < firstSeen[i]) firstSeen[i] = scanEnd[si];
      if (tot < bestErr[i]) {
        bestErr[i] = tot; normErr[i] = dot(err, nn); station[i] = si; src[i] = s.kind === 'crane' ? 0 : 1;
        for (let j = 0; j < 3; j++) meas[i * 3 + j] = p[j] + err[j] + tg[j] * off;
      }
    }
    progress(`Scanning: stop ${si + 1}/${stations.length}`, 0.8 + 0.15 * (si + 1) / stations.length);
  });
  const lab = labelRegions(P, N, n);
  let seen = 0, c3 = 0, se = 0;
  const reg = REGIONS.map(() => ({ n: 0, seen: 0, c3: 0 }));
  for (let i = 0; i < n; i++) {
    const r = reg[lab[i]]; r.n++;
    if (bestErr[i] < Infinity) { seen++; r.seen++; se += normErr[i] * normErr[i]; }
    if (bestErr[i] <= 0.003) { c3++; r.c3++; }
  }
  const regions = {};
  REGIONS.forEach((name, k) => { if (reg[k].n) regions[name] = { area_m2: reg[k].n / n * mesh.totalArea, cov100: reg[k].seen / reg[k].n, cov3: reg[k].c3 / reg[k].n }; });
  const rms = Math.sqrt(se / Math.max(seen, 1)) * 1000;
  return {
    samples: n, coverage_100mm: seen / n, coverage_3mm: c3 / n, rms_point_error_mm: rms, ratio: (seen / n * 100) / rms, regions,
    cloud: { meas, src, station, bestErr, firstSeen, n },
  };
}

// ------------------------------------------------------------------ robot motion
function nnTour(points, startPt) {
  const rem = points.map((_, i) => i), order = []; let cur = startPt;
  while (rem.length) {
    let bk = 0, bd = Infinity;
    rem.forEach((j, k) => { const d = Math.hypot(points[j][0] - cur[0], points[j][1] - cur[1]); if (d < bd) { bd = d; bk = k; } });
    const j = rem.splice(bk, 1)[0]; order.push(j); cur = points[j];
  }
  return order;
}

// occupancy grid for AMR driving (mast lowered, scanner at 1.0 m)
function amrGrid(mesh) {
  const res = 0.5, x0 = HANGAR.x[0] + 0.75, y0 = HANGAR.y[0] + 0.75;
  const nx = Math.floor((HANGAR.x[1] - 0.75 - x0) / res) + 1, ny = Math.floor((HANGAR.y[1] - 0.75 - y0) / res) + 1;
  const free = new Uint8Array(nx * ny);
  for (let i = 0; i < nx; i++) for (let j = 0; j < ny; j++) {
    const x = x0 + i * res, y = y0 + j * res;
    let ok = true;
    if (mesh.distance([x, y, 0.2], 0.85) < 0.85) ok = false; // body 0.80 x 0.58 m plus 0.5 m margin
    for (const z of [0.6, 1.0, 1.25]) if (ok && mesh.distance([x, y, z], 0.7) < 0.7) { ok = false; break; }
    free[i * ny + j] = ok ? 1 : 0;
  }
  return { res, x0, y0, nx, ny, free };
}
function astar(G, a, b) {
  const { res, x0, y0, nx, ny, free } = G;
  const cell = (p) => [Math.min(nx - 1, Math.max(0, Math.round((p[0] - x0) / res))), Math.min(ny - 1, Math.max(0, Math.round((p[1] - y0) / res)))];
  const snap = (c) => {
    if (free[c[0] * ny + c[1]]) return c;
    for (let r = 1; r < 12; r++) for (let di = -r; di <= r; di++) for (let dj = -r; dj <= r; dj++) {
      const i = c[0] + di, j = c[1] + dj; if (i >= 0 && j >= 0 && i < nx && j < ny && free[i * ny + j]) return [i, j];
    }
    return c;
  };
  const s = snap(cell(a)), g = snap(cell(b));
  const N = nx * ny, gs = new Float64Array(N).fill(Infinity), came = new Int32Array(N).fill(-1), closed = new Uint8Array(N);
  const heap = []; const push = (f, k) => { heap.push([f, k]); let i = heap.length - 1; while (i > 0) { const p = (i - 1) >> 1; if (heap[p][0] <= heap[i][0]) break; [heap[p], heap[i]] = [heap[i], heap[p]]; i = p; } };
  const pop = () => { const top = heap[0], last = heap.pop(); if (heap.length) { heap[0] = last; let i = 0; for (;;) { const l = 2 * i + 1, r = l + 1; let m = i; if (l < heap.length && heap[l][0] < heap[m][0]) m = l; if (r < heap.length && heap[r][0] < heap[m][0]) m = r; if (m === i) break; [heap[m], heap[i]] = [heap[i], heap[m]]; i = m; } } return top; };
  const sk = s[0] * ny + s[1], gk = g[0] * ny + g[1];
  gs[sk] = 0; push(0, sk);
  while (heap.length) {
    const [, k] = pop(); if (closed[k]) continue; closed[k] = 1; if (k === gk) break;
    const i = Math.floor(k / ny), j = k % ny;
    for (let di = -1; di <= 1; di++) for (let dj = -1; dj <= 1; dj++) {
      if (!di && !dj) continue; const ii = i + di, jj = j + dj;
      if (ii < 0 || jj < 0 || ii >= nx || jj >= ny) continue; const kk = ii * ny + jj;
      if (!free[kk] || closed[kk]) continue;
      const ng = gs[k] + Math.hypot(di, dj);
      if (ng < gs[kk]) { gs[kk] = ng; came[kk] = k; push(ng + Math.hypot(ii - g[0], jj - g[1]), kk); }
    }
  }
  if (gs[gk] === Infinity) return { path: [[a[0], a[1]], [b[0], b[1]]], ok: false };
  const cells = []; for (let k = gk; k !== -1; k = came[k]) cells.push(k); cells.reverse();
  let pts = cells.map(k => [x0 + Math.floor(k / ny) * res, y0 + (k % ny) * res]);
  // line-of-sight smoothing on the grid
  const clear = (p, q) => { const L = Math.hypot(q[0] - p[0], q[1] - p[1]), m = Math.ceil(L / (res / 2)); for (let t = 0; t <= m; t++) { const x = p[0] + (q[0] - p[0]) * t / m, y = p[1] + (q[1] - p[1]) * t / m; const c = cell([x, y]); if (!free[c[0] * ny + c[1]]) return false; } return true; };
  const out = [pts[0]]; let i = 0;
  while (i < pts.length - 1) { let j = pts.length - 1; while (j > i + 1 && !clear(pts[i], pts[j])) j--; out.push(pts[j]); i = j; }
  out[0] = [a[0], a[1]]; out[out.length - 1] = [b[0], b[1]];
  return { path: out, ok: true };
}
const polyLen = (pts) => pts.slice(1).reduce((s, p, i) => s + Math.hypot(p[0] - pts[i][0], p[1] - pts[i][1]), 0);

function craneTravelZ(mesh, a, b) {
  const L = Math.hypot(b[0] - a[0], b[1] - a[1]), m = Math.max(1, Math.ceil(L / 0.5)); let top = -Infinity;
  for (let k = 0; k <= m; k++) {
    const x = a[0] + (b[0] - a[0]) * k / m, y = a[1] + (b[1] - a[1]) * k / m;
    for (const [dx, dy] of [[0, 0], [0.8, 0], [-0.8, 0], [0, 0.8], [0, -0.8], [0.6, 0.6], [-0.6, 0.6], [0.6, -0.6], [-0.6, -0.6]]) {
      const h = mesh.ray([x + dx, y + dy, HANGAR.keepClearZ], [0, 0, -1]);
      if (h < Infinity) top = Math.max(top, HANGAR.keepClearZ - h);
    }
  }
  return top + 1.2; // scanner head clears the highest surface within 0.8 m of its path by 1.2 m
}

export function buildTimeline(mesh, stations, cfg, progress = () => {}) {
  const ts = scanSeconds();
  const crane = [], amrs = [];
  // crane: park at the aft end, hoist up
  const cIdx = stations.map((s, i) => i).filter(i => stations[i].kind === 'crane');
  const park = [HANGAR.x[0] + 3, HANGAR.y[1] - 3, 17.0]; // parked in the side lane, clear of the aircraft
  let blockedMoves = 0;
  let t = 0, cur = park.slice();
  const order = nnTour(cIdx.map(i => stations[i].o), park).map(k => cIdx[k]);
  const scanEnd = new Array(stations.length).fill(Infinity);
  const segC = [];
  for (const si of order) {
    const g = stations[si].o;
    let zt = Math.max(cur[2], g[2], craneTravelZ(mesh, cur, g));
    let via = [];
    const zCap = HANGAR.keepClearZ - 0.5;
    if (zt > zCap) { // too high to pass over: try the two L-shaped routes, then the side lane outside the wingspan
      const c1 = [g[0], cur[1]], c2 = [cur[0], g[1]];
      const z1 = Math.max(craneTravelZ(mesh, cur, c1), craneTravelZ(mesh, c1, g)), z2 = Math.max(craneTravelZ(mesh, cur, c2), craneTravelZ(mesh, c2, g));
      if (Math.min(z1, z2) <= zCap) { via = [z1 <= z2 ? c1 : c2]; zt = Math.max(cur[2], g[2], Math.min(z1, z2)); }
      else {
        const lane = g[1] + cur[1] >= 0 ? HANGAR.y[1] - 3 : HANGAR.y[0] + 3;
        const a1 = [cur[0], lane], a2 = [g[0], lane];
        via = [a1, a2]; zt = Math.max(cur[2], g[2], craneTravelZ(mesh, cur, a1), craneTravelZ(mesh, a1, a2), craneTravelZ(mesh, a2, g));
      }
    }
    if (zt > zCap) blockedMoves++;
    zt = Math.min(zt, zCap);
    const up = [cur[0], cur[1], zt];
    if (zt > cur[2]) { const d = (zt - cur[2]) / ROBOTS.crane.hoistSpeed; segC.push({ type: 'hoist', t0: t, t1: t + d, a: cur.slice(), b: up }); t += d; }
    const pts = [[up[0], up[1]], ...via, [g[0], g[1]]];
    const L = polyLen(pts);
    if (L > 0) { const d = L / ROBOTS.crane.speed; segC.push({ type: 'move', t0: t, t1: t + d, z: zt, path: pts }); t += d; }
    const at = [g[0], g[1], zt];
    if (zt > g[2]) { const d = (zt - g[2]) / ROBOTS.crane.hoistSpeed; segC.push({ type: 'hoist', t0: t, t1: t + d, a: at, b: g.slice() }); t += d; }
    segC.push({ type: 'settle', t0: t, t1: t + ROBOTS.crane.settle, a: g.slice() }); t += ROBOTS.crane.settle;
    segC.push({ type: 'scan', t0: t, t1: t + ts, a: g.slice(), station: si }); t += ts; scanEnd[si] = t;
    cur = g.slice();
  }
  crane.push(...segC);
  const craneEnd = t;
  // AMRs: split ground stops into zones along x, each robot starts at its dock
  progress('Paths: building the floor map for the robots', 0.96);
  const G = amrGrid(mesh);
  const gIdx = stations.map((s, i) => i).filter(i => stations[i].kind === 'ground').sort((a, b) => stations[a].o[0] - stations[b].o[0]);
  const nA = Math.max(1, cfg.nAmr);
  const docks = Array.from({ length: nA }, (_, k) => [HANGAR.x[0] + 4 + k * (HANGAR.x[1] - HANGAR.x[0] - 8) / Math.max(1, nA - 1) * (nA > 1 ? 1 : 0), HANGAR.y[0] + 1.5, 1.0]);
  let pathFailures = 0;
  const ends = [];
  for (let k = 0; k < nA; k++) {
    const zone = gIdx.slice(Math.floor(k * gIdx.length / nA), Math.floor((k + 1) * gIdx.length / nA));
    const segs = []; let tt = 0, p = docks[k].slice();
    const ord = nnTour(zone.map(i => stations[i].o), p).map(j => zone[j]);
    for (const si of ord) {
      const g = stations[si].o;
      if (p[2] > 1.0) { const d = (p[2] - 1.0) / ROBOTS.amr.mastSpeed; segs.push({ type: 'mast', t0: tt, t1: tt + d, a: p.slice(), b: [p[0], p[1], 1.0] }); tt += d; p = [p[0], p[1], 1.0]; }
      const r = astar(G, p, g); if (!r.ok) pathFailures++;
      const d = polyLen(r.path) / ROBOTS.amr.speed;
      segs.push({ type: 'move', t0: tt, t1: tt + d, z: 1.0, path: r.path }); tt += d; p = [g[0], g[1], 1.0];
      if (g[2] > 1.0) { const dm = (g[2] - 1.0) / ROBOTS.amr.mastSpeed; segs.push({ type: 'mast', t0: tt, t1: tt + dm, a: p.slice(), b: g.slice() }); tt += dm; }
      segs.push({ type: 'settle', t0: tt, t1: tt + ROBOTS.amr.settle, a: g.slice() }); tt += ROBOTS.amr.settle;
      segs.push({ type: 'scan', t0: tt, t1: tt + ts, a: g.slice(), station: si }); tt += ts; scanEnd[si] = tt;
      p = g.slice();
    }
    amrs.push({ dock: docks[k], segs }); ends.push(tt);
  }
  return { crane: { park, segs: crane }, amrs, scanEnd, craneEnd, amrEnds: ends, total: Math.max(craneEnd, ...ends), pathFailures, blockedMoves, scanSeconds: ts };
}

// pose of a robot at time t: { pos:[x,y,z], phase, yaw (scanner head rotation), station }
export function poseAt(robot, t, isCrane) {
  const segs = robot.segs;
  if (!segs.length) return { pos: (robot.park || robot.dock).slice(), phase: 'idle', yaw: 0 };
  if (t <= segs[0].t0) return { pos: (robot.park || robot.dock).slice(), phase: 'idle', yaw: 0 };
  let s = segs[segs.length - 1];
  let lo = 0, hi = segs.length - 1;
  while (lo < hi) { const m = (lo + hi + 1) >> 1; if (segs[m].t0 <= t) lo = m; else hi = m - 1; }
  s = segs[lo];
  const f = Math.min(1, Math.max(0, (t - s.t0) / Math.max(1e-9, s.t1 - s.t0)));
  if (s.type === 'move') {
    const L = polyLen(s.path); let target = f * L, pos = s.path[s.path.length - 1];
    for (let i = 1; i < s.path.length; i++) {
      const a = s.path[i - 1], b = s.path[i], l = Math.hypot(b[0] - a[0], b[1] - a[1]);
      if (target <= l) { const q = l ? target / l : 0; pos = [a[0] + (b[0] - a[0]) * q, a[1] + (b[1] - a[1]) * q]; break; }
      target -= l;
    }
    return { pos: [pos[0], pos[1], s.z], phase: 'move', yaw: 0 };
  }
  if (s.type === 'hoist' || s.type === 'mast') return { pos: [0, 1, 2].map(k => s.a[k] + (s.b[k] - s.a[k]) * f), phase: s.type, yaw: 0 };
  if (s.type === 'scan') return { pos: s.a.slice(), phase: t > s.t1 ? 'done' : 'scan', yaw: Math.PI * f, station: s.station, progress: f };
  return { pos: s.a.slice(), phase: s.type, yaw: 0 };
}

// ------------------------------------------------------------------ collision checking
function amrSpheres(p) { // p = scanner centre
  const S = [];
  for (const dx of [-0.25, 0.25]) S.push([p[0] + dx, p[1], 0.18, 0.33]);
  for (let z = 0.45; z < p[2] - 0.15; z += 0.3) S.push([p[0], p[1], z, 0.08]);
  S.push([p[0], p[1], p[2], 0.2]);
  return S;
}
function craneSpheres(p) {
  const S = [[p[0], p[1], p[2], 0.25], [p[0], p[1], p[2] + 0.45, 0.3]];
  for (let z = p[2] + 0.9; z < HANGAR.hookMinZ; z += 1.0) S.push([p[0], p[1], z, 0.05]);
  return S;
}
export function checkCollisions(mesh, TL, dt = 0.5, progress = () => {}) {
  const events = []; let minClear = Infinity, minAt = null;
  const robots = [{ name: 'Crane scanner head', r: TL.crane, crane: true }, ...TL.amrs.map((r, k) => ({ name: `Ground robot ${k + 1}`, r, crane: false }))];
  const open = new Map();
  const steps = Math.ceil(TL.total / dt);
  for (let s = 0; s <= steps; s++) {
    const t = s * dt;
    const sph = robots.map(R => { const P = poseAt(R.r, t, R.crane); return { R, P, S: R.crane ? craneSpheres(P.pos) : amrSpheres(P.pos) }; });
    const hits = new Set();
    for (const { R, P, S } of sph) {
      for (const q of S) {
        const d = mesh.distance([q[0], q[1], q[2]], q[3] + 3) - q[3];
        if (d < minClear) { minClear = d; minAt = { t, robot: R.name, pos: [q[0], q[1], q[2]] }; }
        if (d < 0) hits.add(`${R.name}|aircraft|${q[0].toFixed(1)},${q[1].toFixed(1)},${q[2].toFixed(1)}`);
        const outside = q[0] - q[3] < HANGAR.x[0] || q[0] + q[3] > HANGAR.x[1] || q[1] - q[3] < HANGAR.y[0] || q[1] + q[3] > HANGAR.y[1] || q[2] + q[3] > HANGAR.eave;
        if (outside) hits.add(`${R.name}|hangar|${q[0].toFixed(1)},${q[1].toFixed(1)},${q[2].toFixed(1)}`);
      }
    }
    for (let i = 0; i < sph.length; i++) for (let j = i + 1; j < sph.length; j++)
      for (const a of sph[i].S) for (const b of sph[j].S)
        if (Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) < a[3] + b[3]) hits.add(`${sph[i].R.name}|${sph[j].R.name}|${a[0].toFixed(1)},${a[1].toFixed(1)},${a[2].toFixed(1)}`);
    // merge consecutive samples into one event per robot pair and object
    const keys = new Set([...hits].map(h => h.split('|').slice(0, 2).join('|')));
    for (const k of keys) if (!open.has(k)) { const h = [...hits].find(x => x.startsWith(k)); const pos = h.split('|')[2].split(',').map(Number); const ev = { t0: t, t1: t, robot: k.split('|')[0], with: k.split('|')[1], pos }; open.set(k, ev); events.push(ev); } else open.get(k).t1 = t;
    for (const k of [...open.keys()]) if (!keys.has(k)) open.delete(k);
    if (s % 200 === 0) progress(`Collision check: ${Math.round(t)} of ${Math.round(TL.total)} s`, 0.96 + 0.03 * s / steps);
  }
  return { events, minClearance_m: minClear, minAt, dt };
}

// ------------------------------------------------------------------ whole run
export function run(positions, opts = {}, progress = () => {}) {
  const cfg = { ...DEFAULTS, ...opts };
  const t0 = Date.now();
  progress('Building the mesh search tree', 0.02);
  const mesh = new Mesh(positions);
  progress(`Mesh: ${mesh.T.toLocaleString()} triangles, ${mesh.totalArea.toFixed(0)} m²`, 0.05);
  const stations = plan(mesh, cfg, progress);
  progress('Timeline: crane and robot motion', 0.78);
  const TL = buildTimeline(mesh, stations, cfg, progress);
  const sim = simulateScans(mesh, stations, cfg, TL.scanEnd, progress);
  const F = fiducials();
  const stationInfo = stations.map((s, i) => ({ kind: s.kind, xyz: s.o, scanEnd: TL.scanEnd[i], targets: targetsSeen(mesh, s.o, s.kind, F) }));
  const col = checkCollisions(mesh, TL, 0.5, progress);
  const minTargets = Math.min(...stationInfo.map(s => s.targets.length));
  const report = {
    generated: new Date().toISOString(), triangles: mesh.T, area_m2: mesh.totalArea, bounds: { lo: mesh.lo, hi: mesh.hi },
    sensor: SENSOR.name, n_amr: cfg.nAmr, samples: sim.samples,
    coverage_100mm: sim.coverage_100mm, coverage_3mm: sim.coverage_3mm, rms_point_error_mm: sim.rms_point_error_mm, ratio: sim.ratio,
    time_to_full_scan_min: TL.total / 60, crane_min: TL.craneEnd / 60, amr_min: TL.amrEnds.map(x => x / 60),
    crane_stations: stations.filter(s => s.kind === 'crane').length, ground_stations: stations.filter(s => s.kind === 'ground').length,
    scan_seconds_per_stop: TL.scanSeconds, collisions: col.events.length, collision_events: col.events,
    min_clearance_m: col.minClearance_m, min_clearance_at: col.minAt, min_targets_per_scan: minTargets,
    path_failures: TL.pathFailures, crane_blocked_moves: TL.blockedMoves, regions: sim.regions, stations: stationInfo, compute_s: (Date.now() - t0) / 1000,
  };
  progress('Done', 1);
  return { report, timeline: TL, cloud: sim.cloud, fiducials: F, mesh };
}

// ------------------------------------------------------------------ outputs
export function plyBytes(cloud) {
  let m = 0; for (let i = 0; i < cloud.n; i++) if (cloud.station[i] >= 0) m++;
  const hdr = `ply\nformat binary_little_endian 1.0\ncomment Hangar Scan Challenge: robot-carried Leica RTC300 scans, target-registered\nelement vertex ${m}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar sensor\nend_header\n`;
  const h = new TextEncoder().encode(hdr);
  const buf = new ArrayBuffer(h.length + m * 13), u8 = new Uint8Array(buf), dv = new DataView(buf);
  u8.set(h, 0); let o = h.length;
  for (let i = 0; i < cloud.n; i++) {
    if (cloud.station[i] < 0) continue;
    dv.setFloat32(o, cloud.meas[i * 3], true); dv.setFloat32(o + 4, cloud.meas[i * 3 + 1], true); dv.setFloat32(o + 8, cloud.meas[i * 3 + 2], true);
    dv.setUint8(o + 12, cloud.src[i]); o += 13;
  }
  return u8;
}

export function reportHTML(R) {
  const pct = (v) => (v * 100).toFixed(1) + '%';
  const rows = Object.entries(R.regions).map(([k, v]) => `<tr><td>${k.replace(/_/g, ' ')}</td><td>${v.area_m2.toFixed(0)}</td><td>${pct(v.cov100)}</td><td>${pct(v.cov3)}</td></tr>`).join('');
  const ev = R.collision_events.length ? R.collision_events.map(e => `<li>${e.robot} with ${e.with} at ${e.t0.toFixed(1)} to ${e.t1.toFixed(1)} s, near (${e.pos.join(', ')})</li>`).join('') : '<li>None</li>';
  return `<!doctype html><html><head><meta charset="utf-8"><title>Hangar scan report</title>
<style>body{font:14px system-ui,sans-serif;max-width:820px;margin:24px auto;color:#222}td,th{padding:4px 10px;border-bottom:1px solid #ddd;text-align:left}h1{font-size:20px}</style></head><body>
<h1>Hangar scan report</h1><p>Generated ${R.generated}. ${R.triangles.toLocaleString()} triangles, ${R.area_m2.toFixed(0)} m² surface. ${R.crane_stations} crane stops and ${R.ground_stations} ground stops with ${R.n_amr} ground robot(s).</p>
<table><tr><th>Measure</th><th>Value</th></tr>
<tr><td>Coverage within 100 mm</td><td>${pct(R.coverage_100mm)}</td></tr><tr><td>Coverage within 3 mm</td><td>${pct(R.coverage_3mm)}</td></tr>
<tr><td>RMS point error</td><td>${R.rms_point_error_mm.toFixed(2)} mm</td></tr><tr><td>Coverage to accuracy ratio</td><td>${R.ratio.toFixed(1)}</td></tr>
<tr><td>Time to full scan</td><td>${R.time_to_full_scan_min.toFixed(1)} min</td></tr><tr><td>Collisions</td><td>${R.collisions}</td></tr>
<tr><td>Minimum clearance</td><td>${R.min_clearance_m.toFixed(2)} m</td></tr><tr><td>Fewest targets seen by one scan</td><td>${R.min_targets_per_scan}</td></tr></table>
<h2>Coverage by region</h2><table><tr><th>Region</th><th>Area (m²)</th><th>100 mm</th><th>3 mm</th></tr>${rows}</table>
<h2>Collision log</h2><ul>${ev}</ul></body></html>`;
}
