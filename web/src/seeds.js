// Repeat the run with several random seeds to show run-to-run spread: node src/seeds.js ../input/b787_10.stl 5
import { readFileSync, writeFileSync } from 'node:fs';
import { parseSTL, run } from './sim-core.js';
const b = readFileSync(process.argv[2]); const n = Number(process.argv[3] || 5);
const tris = parseSTL(b.buffer.slice(b.byteOffset, b.byteOffset + b.byteLength));
const rows = [];
for (let k = 0; k < n; k++) {
  const r = run(tris, { seed: 7 + k * 4 }).report;
  rows.push({ seed: 7 + k * 4, crane: r.crane_stations, ground: r.ground_stations, cov100: r.coverage_100mm, cov3: r.coverage_3mm, rms: r.rms_point_error_mm, ratio: r.ratio, min: r.time_to_full_scan_min, collisions: r.collisions, clearance: r.min_clearance_m, targets: r.min_targets_per_scan });
  console.log(JSON.stringify(rows[rows.length - 1]));
}
writeFileSync('out_full/seeds.json', JSON.stringify(rows, null, 1));
