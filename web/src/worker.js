// Runs the whole simulation off the main thread and sends back the plan, timeline, cloud and report.
import { parseSTL, run, plyBytes, reportHTML } from './sim-core.js';

self.onmessage = (e) => {
  const { stl, opts } = e.data;
  try {
    const tris = parseSTL(stl);
    const R = run(tris, opts, (msg, frac) => self.postMessage({ type: 'progress', msg, frac }));
    const ply = plyBytes(R.cloud);
    const tl = R.timeline;
    const firstSeen = Float32Array.from(R.cloud.firstSeen, v => (v === Infinity ? -1 : v));
    const pts = R.cloud.meas, src = R.cloud.src, station = R.cloud.station;
    self.postMessage({
      type: 'done', report: R.report, html: reportHTML(R.report), ply,
      timeline: { crane: tl.crane, amrs: tl.amrs, total: tl.total, scanSeconds: tl.scanSeconds },
      fiducials: R.fiducials, tris, pts, src, station, firstSeen,
    }, [ply.buffer]);
  } catch (err) {
    self.postMessage({ type: 'error', msg: String(err && err.message || err) });
  }
};
