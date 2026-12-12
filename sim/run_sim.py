"""Hangar Scan Challenge simulation: 787-10 mesh, crane-hung Gocator bar + ground cobot-on-lift Zivid,
laser-tracker 6DoF poses. Produces coverage by region at 3 mm and 100 mm, scan time, PLY, charts.
Run: python3 -I run_sim.py --mesh ../input/b787_10.stl --out ../out [--samples 1200000]
"""
import argparse, json, time, sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from scipy.spatial import cKDTree
import geom
from sensors import Gocator2490 as GO, ZividLR110 as ZV

T0 = time.time()
def log(*a):
    print(f"[{time.time()-T0:7.1f}s]", *a, flush=True)

# ---------------------------------------------------------------- visibility helpers
def occluded(m, pts, nrm, origins, eps=2e-3):
    """True where the segment sample->origin is blocked by the mesh."""
    if len(pts) == 0:
        return np.zeros(0, bool)
    start = pts + nrm * eps
    d = origins - start
    dist = np.linalg.norm(d, axis=1)
    d = d / dist[:, None]
    loc, ri, ti = m.ray.intersects_location(start, d, multiple_hits=False)
    occ = np.zeros(len(pts), bool)
    if len(ri):
        hd = np.linalg.norm(loc - start[ri], axis=1)
        occ[ri] = hd < dist[ri] - 1e-3
    return occ

def up_blocked(m, origins):
    """True where a vertical line up from origin (hoist cables) hits the aircraft."""
    hit = m.ray.intersects_first(origins + [0, 0, 0.05], np.tile([0, 0, 1.0], (len(origins), 1)))
    return hit >= 0

# ---------------------------------------------------------------- crane / Gocator passes
def crane_candidates(m, P, N, clear_tree, args):
    """Candidate sensor-passes: tilt theta about x, lateral offset c. Returns list of dicts."""
    R0 = args.go_standoff
    cands = []
    xs_step = 0.5
    xmin, xmax = P[:, 0].min() - 0.5, P[:, 0].max() + 0.5
    xg = np.arange(xmin, xmax + xs_step, xs_step)
    for th_deg in args.go_tilts:
        th = np.radians(th_deg)
        v = np.array([0, np.sin(th), -np.cos(th)])   # boresight
        u = np.array([0, np.cos(th), np.sin(th)])    # lateral (fan) direction
        # lateral coordinate of samples
        cs = P @ u
        for c in np.arange(cs.min() - 0.6, cs.max() + 0.6, args.go_c_step):
            # boresight targets along x
            far = np.c_[xg, np.full_like(xg, 0), np.full_like(xg, 0)] + c * u - 40 * v
            hit = m.ray.intersects_location(far, np.tile(v, (len(xg), 1)), multiple_hits=False)
            loc, ri, _ = hit
            if len(ri) < 4:
                continue
            org = np.full((len(xg), 3), np.nan)
            org[ri] = loc - R0 * v
            # fill gaps by holding along x (head keeps height between targets)
            ok = ~np.isnan(org[:, 0])
            idx = np.where(ok)[0]
            org = org[np.clip(np.searchsorted(idx, np.arange(len(xg))), 0, len(idx) - 1)].copy() if False else org
            # simple: only keep x where target exists +- 1 m (head lifts away elsewhere)
            xs_ok = xg[ok]
            o = org[ok]
            # safety: back away along -v until clearance >= 0.6 m from surface points
            dd, _ = clear_tree.query(o)
            bad = dd < 0.6
            if bad.any():
                o[bad] = o[bad] - v * (0.6 - dd[bad])[:, None]
            # crane: hoist cables go straight up; head must be under 18 m keep-clear zone
            reach = (~up_blocked(m, o)) & (o[:, 2] < 17.5) & (o[:, 2] > 0.5) & (np.abs(o[:, 1]) < 34.0)
            if reach.sum() < 4:
                continue
            cands.append(dict(theta=th_deg, c=float(c), v=v, u=u, xs=xs_ok[reach], org=o[reach]))
    return cands

def crane_pass_visibility(m, P, N, cand):
    """Indices of samples a candidate sensor-pass measures, and their sensor origins."""
    xs, org, v, u = cand['xs'], cand['org'], cand['v'], cand['u']
    # samples within x span of reachable origins (nearest origin within 0.5 m)
    k = np.searchsorted(xs, P[:, 0]).clip(1, len(xs) - 1)
    k = np.where(np.abs(xs[k - 1] - P[:, 0]) < np.abs(xs[k] - P[:, 0]), k - 1, k)
    near = np.abs(xs[k] - P[:, 0]) <= 0.3
    # origin at the sample's own x (laser plane is perpendicular to travel)
    o = org[k].copy(); o[:, 0] = P[:, 0]
    d = P - o
    r = d @ v
    lat = d @ u
    w = GO.width_at(np.clip(r, GO.clearance, GO.clearance + GO.mrange))
    dn = d / np.linalg.norm(d, axis=1)[:, None]
    cosinc = -(dn * N).sum(1)
    sel = near & (r >= GO.clearance) & (r <= GO.clearance + GO.mrange) & (np.abs(lat) <= w / 2) \
          & (cosinc >= np.cos(np.radians(GO.max_incidence_deg)))
    idx = np.where(sel)[0]
    if len(idx) == 0:
        return idx, o[idx]
    occ = occluded(m, P[idx], N[idx], o[idx])
    return idx[~occ], o[idx[~occ]]

# ---------------------------------------------------------------- ground / Zivid stations
def underside_map(m, bounds, step=0.25):
    xs = np.arange(bounds[0][0] - 2, bounds[1][0] + 2, step)
    ys = np.arange(bounds[0][1] - 2, bounds[1][1] + 2, step)
    X, Y = np.meshgrid(xs, ys, indexing='ij')
    o = np.c_[X.ravel(), Y.ravel(), np.full(X.size, -0.5)]
    loc, ri, _ = m.ray.intersects_location(o, np.tile([0, 0, 1.0], (len(o), 1)), multiple_hits=False)
    Z = np.full(len(o), np.inf); Z[ri] = loc[:, 2]
    return xs, ys, Z.reshape(X.shape)

def min_underside(umap, x, y, rad=0.8):
    xs, ys, Z = umap
    step = xs[1] - xs[0]
    n = int(np.ceil(rad / step))
    i = np.round((x - xs[0]) / step).astype(int); j = np.round((y - ys[0]) / step).astype(int)
    best = np.full(len(x), np.inf)
    for di in range(-n, n + 1):
        for dj in range(-n, n + 1):
            if (di * step) ** 2 + (dj * step) ** 2 > rad ** 2:
                continue
            ii = np.clip(i + di, 0, len(xs) - 1); jj = np.clip(j + dj, 0, len(ys) - 1)
            best = np.minimum(best, Z[ii, jj])
    return best

def robot_reach(cam, umap, lift, stack_min=1.2):
    """Can a ground robot (AMR + lift column + UR20) place the camera here?
    Returns (ok, base_xy). lift = (top_min, top_max) of lift column top (m above floor)."""
    top_min, top_max = lift
    arm = 1.55     # practical UR20 reach (1.75 m nominal)
    shoulder = 0.25
    offsets = [(0, 0), (0.8, 0), (-0.8, 0), (0, 0.8), (0, -0.8), (1.2, 0), (-1.2, 0), (0, 1.2), (0, -1.2)]
    ok = np.zeros(len(cam), bool); base = np.full((len(cam), 2), np.nan)
    for ox, oy in offsets:
        bx, by = cam[:, 0] + ox, cam[:, 1] + oy
        h = np.hypot(ox, oy)
        # choose lift top so the camera is within arm reach, as low as possible
        need_dz = np.sqrt(np.maximum(arm ** 2 - h ** 2, 0))
        top = np.clip(cam[:, 2] - shoulder - need_dz * 0.6, top_min, top_max)
        dz = cam[:, 2] - (top + shoulder)
        reach = np.hypot(h, dz) <= arm
        stack = np.maximum(top + shoulder + 0.15, stack_min)  # base + lift + folded shoulder
        clear = min_underside(umap, bx, by) >= stack + 0.15
        inside = (np.abs(bx) < 39) & (np.abs(by) < 35)
        good = reach & clear & inside & ~ok
        ok |= good; base[good] = np.c_[bx, by][good]
    return ok, base

def zivid_visibility(m, P, N, tree, cam, axis):
    idx = np.array(tree.query_ball_point(cam, ZV.r_max), dtype=int)
    if len(idx) == 0:
        return idx
    d = P[idx] - cam
    dist = np.linalg.norm(d, axis=1)
    dn = d / dist[:, None]
    along = dn @ axis
    cosinc = -(dn * N[idx]).sum(1)
    rr = dist * along
    sel = (rr >= ZV.r_min) & (rr <= ZV.r_max) & (along >= np.cos(np.radians(ZV.half_angle_deg))) \
          & (cosinc >= np.cos(np.radians(ZV.max_incidence_deg)))
    idx = idx[sel]
    if len(idx) == 0:
        return idx
    occ = occluded(m, P[idx], N[idx], np.tile(cam, (len(idx), 1)))
    return idx[~occ]

def _variants(n):
    """Camera directions to try: along the normal, then tilted 35 deg toward 6 directions."""
    out = [n]
    for dvec in ((0, 0, -1), (0, 0, 1), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0)):
        dvec = np.array(dvec, float)
        if abs(dvec @ n) > 0.9:
            continue
        t = n + 0.7 * (dvec - (dvec @ n) * n)
        out.append(t / np.linalg.norm(t))
    return out

def plan_ground(m, P, N, tree, clear_tree, umap, todo_mask, lift, args, rng, w, stack_min=1.2):
    """Greedy capture-station planner on samples not yet covered (two passes: big gains, then gaps)."""
    stations = []
    todo = todo_mask.copy()
    for D, min_m2, variants in ((args.zv_standoff, 0.20, False), (args.zv_standoff, 0.03, True), (0.85, 0.02, True)):
        min_gain = max(3, int(min_m2 / w))
        tried = np.zeros(len(P), bool)
        for s in rng.permutation(np.where(todo)[0]):
            if not todo[s] or tried[s]:
                continue
            tried[s] = True
            dirs = _variants(N[s]) if variants else [N[s]]
            cams = np.array([P[s] + d * D for d in dirs])
            okc = cams[:, 2] >= 0.3
            okc &= clear_tree.query(cams)[0] >= 0.45
            if not okc.any():
                continue
            reach, base = robot_reach(cams, umap, lift, stack_min)
            okc &= reach
            best = None
            for k in np.where(okc)[0]:
                cam = cams[k]
                axis = (P[s] - cam) / np.linalg.norm(P[s] - cam)
                vis = zivid_visibility(m, P, N, tree, cam, axis)
                gain = todo[vis].sum()
                if best is None or gain > best[0]:
                    best = (gain, cam, axis, vis, base[k])
                if not variants:
                    break
            if best is None or best[0] < min_gain:
                continue
            gain, cam, axis, vis, b = best
            todo[vis] = False
            tried[vis] = True
            stations.append(dict(cam=cam, axis=axis, idx=vis, base=b))
        log(f"  ground pass D={D} min {min_m2} m2: {len(stations)} stations, {todo.sum()*w:.1f} m2 left")
    return stations

# ---------------------------------------------------------------- error model / coverage
def rot_small(rx, ry, rz):
    return np.array([[1, -rz, ry], [rz, 1, -rx], [-ry, rx, 1]])

def pose_sigma(args):
    if args.pose == 'tracker':
        # Leica AT960 + T-Mac: +-15 um + 6 um/m MPE (~2 sigma), orientation ~0.01 deg assumed,
        # plus hand-eye calibration and time-sync residuals.
        return dict(pos=0.00015, ang=np.radians(0.012), sync=0.00030)
    if args.pose == 'sample':
        # GMR sample run noise (platform + sensor head), no tracker
        return dict(pos=0.016, ang=np.radians(0.25), sync=0.003)
    raise ValueError(args.pose)

def apply_capture_error(Pc, origin, rng, sig, point_sig, scale_sig=0.0, center=None):
    """Rigid pose error about the sensor origin + per-point noise + optional scale error."""
    R = rot_small(*rng.normal(0, sig['ang'], 3))
    t = rng.normal(0, sig['pos'], 3)
    q = Pc - origin
    if scale_sig and center is not None:
        q = (center - origin) + (Pc - center) * (1 + rng.normal(0, scale_sig))
    out = origin + q @ R.T + t
    out += rng.normal(0, point_sig, out.shape)
    out += rng.normal(0, sig['sync'], out.shape) * 0.0
    return out

def write_ply(path, xyz, sensor):
    hdr = ("ply\nformat binary_little_endian 1.0\ncomment Hangar Scan Challenge simulated scan (crane Gocator head + ground Zivid, laser-tracker poses)\n"
           f"element vertex {len(xyz)}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar sensor\nend_header\n")
    rec = np.zeros(len(xyz), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('s', 'u1')])
    rec['x'], rec['y'], rec['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    rec['s'] = sensor
    with open(path, 'wb') as f:
        f.write(hdr.encode('ascii')); f.write(rec.tobytes())

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mesh', default=os.path.join(os.path.dirname(__file__), '..', 'input', 'b787_10.stl'))
    ap.add_argument('--out', default=os.path.join(os.path.dirname(__file__), '..', 'out'))
    ap.add_argument('--samples', type=int, default=1_200_000)
    ap.add_argument('--seed', type=int, default=7)
    ap.add_argument('--pose', default='tracker', choices=['tracker', 'sample'])
    ap.add_argument('--go_standoff', type=float, default=1.0)
    ap.add_argument('--go_tilts', type=float, nargs='+', default=[0, 30, -30, 60, -60, 90, -90])
    ap.add_argument('--go_c_step', type=float, default=0.8)
    ap.add_argument('--go_speed', type=float, default=0.5)      # m/s crane travel during a pass
    ap.add_argument('--go_heads', type=int, default=3)          # Gocators per crane head
    ap.add_argument('--zv_standoff', type=float, default=1.45)
    ap.add_argument('--zv_min_gain', type=int, default=40)
    ap.add_argument('--lift', default='mixed', choices=['short', 'tall', 'mixed'])
    ap.add_argument('--n_ground', type=int, default=1)   # low-lift units
    ap.add_argument('--ply_points', type=int, default=3_000_000)
    ap.add_argument('--tag', default='')
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)
    os.makedirs(args.out, exist_ok=True)

    m = geom.load_mesh(args.mesh)
    A = m.area
    P, N, _ = geom.sample_surface(m, args.samples, seed=args.seed)
    lab = geom.label_regions(P, N)
    w = A / len(P)
    log(f"mesh {len(m.faces)} tris, area {A:.1f} m2, {len(P)} samples ({w*1e4:.1f} cm2 each)")
    tree = cKDTree(P)
    Pc, _, _ = geom.sample_surface(m, 300_000, seed=args.seed + 1)
    clear_tree = cKDTree(Pc)

    seen_by = np.full(len(P), -1, int)            # 0 crane, 1 ground
    meas = np.full((len(P), 3), np.nan)
    err = np.full(len(P), np.inf)
    sig = pose_sigma(args)

    # ---------------- crane passes (greedy set cover)
    cands = crane_candidates(m, P, N, clear_tree, args)
    log(f"{len(cands)} candidate crane sensor-passes")
    vis = []
    for c in cands:
        idx, org = crane_pass_visibility(m, P, N, c)
        vis.append((idx, org))
    covered = np.zeros(len(P), bool)
    chosen = []
    gains = np.array([len(v[0]) for v in vis], float)
    while True:
        j = int(np.argmax(gains))
        if gains[j] <= 0:
            break
        g = (~covered[vis[j][0]]).sum()
        if g != gains[j]:
            gains[j] = g; continue
        if g * w < args.min_pass_gain_m2 if hasattr(args, 'min_pass_gain_m2') else g * w < 1.0:
            break
        chosen.append(j); covered[vis[j][0]] = True; gains[j] = 0
    log(f"crane: {len(chosen)} sensor-passes cover {covered.sum()*w:.1f} m2")
    crane_len = 0.0
    for j in chosen:
        idx, org = vis[j]
        c = cands[j]
        crane_len += (c['xs'].max() - c['xs'].min()) + 1.0
        new = idx[seen_by[idx] < 0] if True else idx
        # error per pass: draw pose error per 2 m segment of travel (tracker samples at 1 kHz)
        seg = np.floor(P[idx, 0] / 2.0).astype(int)
        for sgi in np.unique(seg):
            mm = seg == sgi
            ii = idx[mm]
            o = org[mm].mean(0)
            q = apply_capture_error(P[ii], o, rng, sig, GO.sig_point)
            q += rng.normal(0, sig['sync'], q.shape) * np.array([1, 0.3, 0.3])
            e = np.linalg.norm(q - P[ii], axis=1)
            better = e < err[ii]
            meas[ii[better]] = q[better]; err[ii[better]] = e[better]; seen_by[ii[better]] = 0
    # passes grouped by heads: sensors on one head share a crane pass
    n_crane_passes = int(np.ceil(len(chosen) / args.go_heads))
    crane_time = (crane_len / args.go_speed) / args.go_heads + n_crane_passes * 45.0
    log(f"crane time {crane_time/3600:.2f} h for {n_crane_passes} passes")

    # ---------------- ground stations
    umap = underside_map(m, m.bounds)
    # ground fleet: 'short' = low robots only; 'mixed' = low robot(s) + one tall-lift robot for high undersides
    fleets = [('low', (1.0, 1.9), 1.2)]
    if args.lift == 'mixed':
        fleets.append(('high', (2.0, 5.5), 2.3))
    if args.lift == 'tall':
        fleets = [('tall', (1.0, 5.0), 1.2)]
    st = []
    for fname, lift, smin in fleets:
        todo = seen_by < 0
        for s_ in st:
            todo[s_['idx']] = False
        new_st = plan_ground(m, P, N, tree, clear_tree, umap, todo, lift, args, rng, w, smin)
        for s_ in new_st:
            s_['robot'] = fname
        st += new_st
        log(f"ground fleet '{fname}': {len(new_st)} stations")
    log(f"ground: {len(st)} Zivid stations")
    for s in st:
        ii = s['idx']
        q = apply_capture_error(P[ii], s['cam'], rng, sig, ZV.sig_point, ZV.trueness_rel / 2,
                                center=s['cam'] + s['axis'] * args.zv_standoff)
        e = np.linalg.norm(q - P[ii], axis=1)
        better = e < err[ii]
        meas[ii[better]] = q[better]; err[ii[better]] = e[better]; seen_by[ii[better]] = 1
    bases = np.array([s['base'] for s in st]) if st else np.zeros((0, 2))
    robot_times = {}
    for fname, _, _ in fleets:
        b = np.array([s['base'] for s in st if s['robot'] == fname])
        n_st = len(b)
        n_stops = len(np.unique(np.floor(b / 1.5), axis=0)) if n_st else 0
        units = args.n_ground if fname != 'high' else 1
        robot_times[fname] = dict(stations=n_st, base_stops=n_stops, units=units,
                                  hours=(n_stops * 20.0 + n_st * (ZV.capture_s + 2.5 + 1.0)) / units / 3600)
    n_stops = sum(v['base_stops'] for v in robot_times.values())
    ground_time = max(v['hours'] for v in robot_times.values()) * 3600
    log(f"ground time {ground_time/3600:.2f} h {robot_times}")

    # ---------------- coverage: nearest measured point to each truth sample
    have = np.isfinite(meas[:, 0])
    mt = cKDTree(meas[have])
    dist, _ = mt.query(P, distance_upper_bound=0.2)
    # native sensor point spacing (<=1.1 mm) adds an in-plane offset to the nearest point
    inplane = rng.uniform(0, 0.0011, len(P)) / np.sqrt(2)
    d3 = np.where(have, np.sqrt(err ** 2 + inplane ** 2), dist)
    cov3 = d3 <= 0.003
    cov100 = dist <= 0.100
    res = dict(args={k: v for k, v in vars(args).items()}, area_m2=A, samples=len(P),
               coverage_3mm=float(cov3.mean()), coverage_100mm=float(cov100.mean()),
               crane_sensor_passes=len(chosen), crane_passes=n_crane_passes, crane_time_h=crane_time / 3600,
               ground_stations=len(st), ground_base_stops=n_stops, ground_time_h=ground_time / 3600,
               total_time_h=max(crane_time, ground_time) / 3600, robots=robot_times,
               serial_time_h=(crane_time + ground_time) / 3600,
               rms_point_error_mm=float(np.sqrt(np.mean(err[have] ** 2)) * 1000),
               regions={})
    for i, r in enumerate(geom.REGIONS):
        mk = lab == i
        res['regions'][r] = dict(area_m2=float(mk.sum() * w), cov3=float(cov3[mk].mean()) if mk.any() else 0,
                                 cov100=float(cov100[mk].mean()) if mk.any() else 0,
                                 crane_share=float((seen_by[mk] == 0).mean()) if mk.any() else 0,
                                 ground_share=float((seen_by[mk] == 1).mean()) if mk.any() else 0)
    tag = args.tag or f"{args.pose}_{args.lift}"
    # ---------------- point cloud output (PLY like the GMR sample: float x,y,z + uchar sensor)
    if args.ply_points > 0:
        Q, _, _ = geom.sample_surface(m, args.ply_points, seed=args.seed + 11)
        _, nn = tree.query(Q)
        keep = seen_by[nn] >= 0
        out = Q[keep] + (meas[nn[keep]] - P[nn[keep]])
        out += rng.normal(0, 0.0002, out.shape)
        sensor = seen_by[nn[keep]].astype(np.uint8)     # 0 = crane Gocator head, 1 = ground Zivid
        write_ply(os.path.join(args.out, f"scan_{tag}.ply"), out, sensor)
        log(f"wrote PLY with {len(out)} points")
    json.dump(res, open(os.path.join(args.out, f"results_{tag}.json"), 'w'), indent=1, default=float)
    np.savez_compressed(os.path.join(args.out, f"state_{tag}.npz"), P=P.astype(np.float32), N=N.astype(np.float16),
                        lab=lab.astype(np.int8), seen_by=seen_by.astype(np.int8), err=err.astype(np.float32),
                        meas=meas.astype(np.float32), cov3=cov3, cov100=cov100,
                        cams=np.array([s['cam'] for s in st]) if st else np.zeros((0, 3)),
                        axes=np.array([s['axis'] for s in st]) if st else np.zeros((0, 3)),
                        bases=bases, robot=np.array([s['robot'] for s in st]),
                        crane_org=np.concatenate([vis[j][1][::50] for j in chosen]) if chosen else np.zeros((0, 3)))
    log(json.dumps({k: v for k, v in res.items() if k not in ('regions', 'args')}, default=float))
    for r, v in res['regions'].items():
        log(f"  {r:18s} {v['area_m2']:6.1f} m2  3mm {v['cov3']*100:5.1f}%  100mm {v['cov100']*100:5.1f}%  crane {v['crane_share']*100:4.0f}%  ground {v['ground_share']*100:4.0f}%")

if __name__ == '__main__':
    main()
