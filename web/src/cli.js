// Local run: node web/src/cli.js <aircraft.stl> [outDir] [--robots 2] [--samples 200000]
import { readFileSync, writeFileSync, mkdirSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { parseSTL, run, plyBytes, reportHTML, DEFAULTS } from './sim-core.js';

const args = process.argv.slice(2);
const pos = args.filter((a, i) => !a.startsWith('--') && !(i > 0 && args[i - 1].startsWith('--')));
const opt = (k, d) => { const i = args.indexOf('--' + k); return i >= 0 ? Number(args[i + 1]) : d; };
if (!pos[0]) { console.log('usage: node web/src/cli.js <aircraft.stl> [outDir] [--robots 2] [--samples 200000] [--plan 24000] [--seed 7]'); process.exit(1); }
const out = resolve(pos[1] || 'out_web'); mkdirSync(out, { recursive: true });
const buf = readFileSync(pos[0]);
const tris = parseSTL(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength));
const R = run(tris, { nAmr: opt('robots', DEFAULTS.nAmr), evalSamples: opt('samples', DEFAULTS.evalSamples), planSamples: opt('plan', DEFAULTS.planSamples), seed: opt('seed', DEFAULTS.seed) },
  (msg, f) => { if (!/visibility|Scanning|Collision/.test(msg)) console.log(msg); });
console.log('');
writeFileSync(join(out, 'scan.ply'), plyBytes(R.cloud));
writeFileSync(join(out, 'report.json'), JSON.stringify(R.report, null, 1));
writeFileSync(join(out, 'report.html'), reportHTML(R.report));
const r = R.report;
console.log(`coverage 100 mm ${(r.coverage_100mm * 100).toFixed(1)}%  3 mm ${(r.coverage_3mm * 100).toFixed(1)}%  RMS ${r.rms_point_error_mm.toFixed(2)} mm  ratio ${r.ratio.toFixed(1)}`);
console.log(`time ${r.time_to_full_scan_min.toFixed(1)} min (crane ${r.crane_min.toFixed(1)}, ground ${r.amr_min.map(x => x.toFixed(1)).join('/')})  stops ${r.crane_stations}+${r.ground_stations}`);
console.log(`collisions ${r.collisions}  min clearance ${r.min_clearance_m.toFixed(2)} m  fewest targets per scan ${r.min_targets_per_scan}  path failures ${r.path_failures}  compute ${r.compute_s.toFixed(0)} s`);
console.log(`wrote ${out}/scan.ply, report.json, report.html`);
