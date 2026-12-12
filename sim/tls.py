"""Robot-carried terrestrial laser scanners (TLS): one inverted scanner hung from the hangar crane for the top,
scanners on mast-carrying AMRs for everything underneath. Stations are fixed stop-and-scan; every scan is tied
to the hangar frame through fixed registration targets. Plans stations by greedy set cover, then scores the
plan on a dense sample set: coverage at 100 mm and 3 mm, RMS point-to-surface error, scan time, PLY.
Run: python3 -I sim/tls.py --tag tls --n_ground 2
"""
import argparse, json, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from scipy.spatial import cKDTree
import geom
from run_sim import occluded, up_blocked, underside_map, min_underside, write_ply

T0 = time.time()
def log(*a):
    print(f"[{time.time()-T0:7.1f}s]", *a, flush=True)

# Leica RTC300 data-sheet figures (atgusa.com / Leica rcdocs RTC series spec table)
TLS = dict(r_min=0.5, r_max=40.0,            # usable range here; spec max 85 m at 3.5% albedo
           ang_step_mrad=0.6,                 # "6 mm @ 10 m" resolution setting
           range_noise_mm=0.2,                # single shot, @10 m
           range_bias_mm=0.6,                 # per-station share of "1.2 mm + 10 ppm" range accuracy (1 sigma assumed half of spec)
           ang_sigma_urad=48.5,               # 10 arc-seconds
           pts_per_s=1.0e6, inc_max_deg=80.0,
           blind_half_deg=30.0)               # 300 deg vertical field: 30 deg blind cone at the mount
REG = dict(pos_mm=0.5, rot_urad=35.0)         # per-station registration to fixed targets (assumption)
SECTOR_DEG = 30.0   # crane scans from straight down to 30 deg above horizontal; ground from 30 deg below up
SECTOR_FRAC = (90 + SECTOR_DEG) * 2 / 300
SWAY_MM = 0.3                                 # residual crane-head motion during a scan after settle (assumption)

def dome_seconds(frac=1.0):
    n = (np.pi / (TLS['ang_step_mrad'] * 1e-3)) * (np.radians(300) / (TLS['ang_step_mrad'] * 1e-3))
    return n * frac / TLS['pts_per_s'] + 8.0   # + start/stop overhead

def visible(m, P, N, o, kind):
    d = o - P
    r = np.linalg.norm(d, axis=1)
    u = d / r[:, None]
    cosi = np.einsum('ij,ij->i', u, N)
    ok = (r > TLS['r_min']) & (r < TLS['r_max']) & (cosi > np.cos(np.radians(TLS['inc_max_deg'])))
    # blind cone: up (cable side) for the inverted crane scanner, down (mast) for ground scanners
    vz = -u[:, 2]   # direction from scanner to point, z component
    lim = np.cos(np.radians(TLS['blind_half_deg']))
    ok &= (vz < lim) if kind == 'crane' else (vz > -lim)
    el = np.degrees(np.arcsin(np.clip(-vz, -1, 1)))     # elevation of the point seen from the scanner
    ok &= (el <= SECTOR_DEG) if kind == 'crane' else (el >= -SECTOR_DEG)
    idx = np.where(ok)[0]
    if len(idx):
        occ = occluded(m, P[idx], N[idx], np.tile(o, (len(idx), 1)))
        ok[idx[occ]] = False
    return ok, r, cosi

def heads(kind, o, bar):
    if kind == 'crane' and bar > 0:
        return [o + [0, bar / 2, 0], o - [0, bar / 2, 0]]
    return [o]

def spacing_mm(r, cosi):
    return r * TLS['ang_step_mrad'] / np.maximum(cosi, 0.17)   # mm, along the steeper direction

QUAL = dict(r=20.0, inc=70.0)
def quality(r, cosi):
    return (r <= QUAL['r']) & (cosi > np.cos(np.radians(QUAL['inc'])))

def candidates(m, P, clear_tree, umap, args):
    lo, hi = m.bounds
    C = []
    # crane: inverted scanner hung from the hoist; cables must have a clear line up, hook zone z >= 18 kept clear
    for x in np.arange(lo[0] - 2, hi[0] + 2.01, args.grid):
        for y in np.arange(lo[1] - 2, hi[1] + 2.01, args.grid):
            top = -np.inf
            for z in (3.0, 5.0, 7.0, 9.5, 12.0):
                C.append(('crane', np.array([x, y, z])))
    # ground: scanner on an AMR mast at fixed height
    for x in np.arange(-40, 40.01, args.grid):
        for y in np.arange(-34, 34.01, args.grid):
            for z in args.ground_h:
                C.append(('ground', np.array([x, y, z])))
    kinds = np.array([c[0] for c in C]); O = np.array([c[1] for c in C])
    keep = clear_tree.query(O)[0] >= 1.0
    cr = kinds == 'crane'
    if args.bar > 0:
        for f in np.linspace(-0.5, 0.5, 9):
            keep[cr] &= clear_tree.query(O[cr] + [0, f * args.bar, 0])[0] >= 1.0
    keep[cr] &= (O[cr, 2] < 17.5) & ~up_blocked(m, O[cr])
    gr = kinds == 'ground'
    us = min_underside(umap, O[gr, 0], O[gr, 1], rad=0.6)
    keep[gr] &= us > O[gr, 2] + 0.6      # mast and scanner fit under the aircraft
    log(f"candidates: crane {int((keep & cr).sum())}, ground {int((keep & gr).sum())}")
    return kinds[keep], O[keep]

def greedy(score_rows, w, cost, max_n, min_gain):
    covered = np.zeros(len(w), bool); chosen = []
    while len(chosen) < max_n:
        best, bi = 0.0, -1
        for i, rows in enumerate(score_rows):
            if i in chosen or len(rows) == 0:
                continue
            g = w[rows[~covered[rows]]].sum() / cost[i]
            if g > best:
                best, bi = g, i
        if bi < 0 or best * cost[bi] < min_gain:
            break
        chosen.append(bi); covered[score_rows[bi]] = True
    return chosen, covered

def tour_seconds(O, settle, v):
    if len(O) == 0:
        return 0.0, []
    rem = list(range(len(O))); cur = rem.pop(0); order = [cur]; dist = 0.0
    while rem:
        d = [np.linalg.norm(O[j] - O[cur]) for j in rem]
        k = int(np.argmin(d)); dist += d[k]; cur = rem.pop(k); order.append(cur)
    return dist / v + settle * len(O), order

def simulate(m, P, N, stations, rng):
    """Score: for each sample take up to 3 stations that see it; simulate a measured point near it."""
    n = len(P)
    best_err = np.full(n, np.inf); best_norm = np.full(n, np.nan); seen = np.zeros(n, bool)
    meas = np.full((n, 3), np.nan); src = np.zeros(n, np.uint8); best_s = np.full(n, np.inf)
    for kind, o in stations:
        ok, r, cosi = visible(m, P, N, o, kind)
        idx = np.where(ok)[0]
        if not len(idx):
            continue
        seen[idx] = True
        u = (P[idx] - o) / r[idx, None]
        # per-station errors
        t = rng.normal(0, REG['pos_mm'] / 1000, 3)
        if kind == 'crane':
            t = t + rng.normal(0, SWAY_MM / 1000, 3)
        a = rng.normal(0, REG['rot_urad'] * 1e-6, 3)
        bias = rng.normal(0, TLS['range_bias_mm'] / 1000)
        rr = r[idx]
        # per-point errors
        e_r = bias * (1 + rr / 100) + rng.normal(0, TLS['range_noise_mm'] / 1000 * np.maximum(1, rr / 10), len(idx))
        perp = rng.normal(0, TLS['ang_sigma_urad'] * 1e-6, (len(idx), 2)) * rr[:, None]
        e1 = np.cross(u, [0, 0, 1.0]); e1 /= np.maximum(np.linalg.norm(e1, axis=1)[:, None], 1e-9)
        e2 = np.cross(u, e1)
        lever = P[idx] - o
        err = u * e_r[:, None] + e1 * perp[:, :1] + e2 * perp[:, 1:] + t + np.cross(a, lever)
        # nearest scan point is offset in the surface plane by up to half the point spacing
        s = spacing_mm(rr, cosi[idx]) / 1000
        tng = np.cross(N[idx], rng.normal(size=(len(idx), 3))); tng /= np.linalg.norm(tng, axis=1)[:, None]
        off = tng * (rng.uniform(0, 0.5, len(idx)) * s)[:, None]
        tot = np.linalg.norm(err + off, axis=1)
        better = tot < best_err[idx]
        j = idx[better]
        best_err[j] = tot[better]; best_norm[j] = np.einsum('ij,ij->i', err[better], N[j])
        meas[j] = P[j] + err[better] + off[better]; src[j] = 0 if kind == 'crane' else 1
        best_s[j] = np.minimum(best_s[j], s[better])
    return seen, best_err, best_norm, meas, src

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mesh', default=os.path.join(os.path.dirname(__file__), '..', 'input', 'b787_10.stl'))
    ap.add_argument('--out', default=os.path.join(os.path.dirname(__file__), '..', 'out'))
    ap.add_argument('--plan_samples', type=int, default=150_000)
    ap.add_argument('--samples', type=int, default=1_000_000)
    ap.add_argument('--grid', type=float, default=3.0)
    ap.add_argument('--ground_h', type=float, nargs='+', default=[1.0, 1.8])
    ap.add_argument('--n_ground', type=int, default=2)
    ap.add_argument('--bar', type=float, default=0.0)   # crane spreader bar length (m), one scanner at each end
    ap.add_argument('--sector', type=float, default=90.0)   # 90 = full dome
    ap.add_argument('--q_range', type=float, default=20.0)
    ap.add_argument('--res_mm', type=float, default=6.0)   # scanner resolution setting, mm at 10 m
    ap.add_argument('--min_gain', type=float, default=0.004)
    ap.add_argument('--tag', default='tls')
    ap.add_argument('--seed', type=int, default=7)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    global SECTOR_DEG, SECTOR_FRAC
    SECTOR_DEG = a.sector; SECTOR_FRAC = min(1.0, (90 + SECTOR_DEG) * 2 / 300)
    QUAL['r'] = a.q_range; TLS['ang_step_mrad'] = a.res_mm / 10.0
    m = geom.load_mesh(a.mesh)
    Pp, Np, _ = geom.sample_surface(m, a.plan_samples, seed=a.seed)
    Pc, _, _ = geom.sample_surface(m, 300_000, seed=a.seed + 1)
    clear_tree = cKDTree(Pc)
    umap = underside_map(m, m.bounds)
    kinds, O = candidates(m, Pp, clear_tree, umap, a)
    w = np.full(len(Pp), 1.0 / len(Pp))
    rows_q, rows_v = [], []
    for i, (k, o) in enumerate(zip(kinds, O)):
        q = np.zeros(len(Pp), bool); ok = np.zeros(len(Pp), bool)
        for oo in heads(k, o, a.bar):
            ok_, r, cosi = visible(m, Pp, Np, oo, k)
            q |= ok_ & quality(r, cosi); ok |= ok_
        rows_q.append(np.where(q)[0]); rows_v.append(np.where(ok)[0])
        if i % 200 == 0:
            log(f"visibility {i}/{len(O)}")
    # cost of a station in seconds of its system's time (crane stations are slower to reach and settle)
    cost = np.where(kinds == 'crane', dome_seconds(SECTOR_FRAC) + 45, dome_seconds(SECTOR_FRAC) + 20) / 60.0
    ch, covq = greedy(rows_q, w, cost, 200, a.min_gain)
    ch2, covv = greedy([rows_v[i][~covq[rows_v[i]]] if True else rows_v[i] for i in range(len(O))], w, cost, 60, 0.002)
    chosen = list(dict.fromkeys(ch + ch2))
    log(f"chosen {len(chosen)} stations (quality pass {len(ch)}, fill pass {len(ch2)})")
    st = [(kinds[i], O[i]) for i in chosen]
    st_heads = [(k, oo) for k, o in st for oo in heads(k, o, a.bar)]
    # time: crane serial; ground stations split between n_ground AMRs by x-zone
    Oc = np.array([o for k, o in st if k == 'crane']); Og = np.array([o for k, o in st if k == 'ground'])
    t_scan = dome_seconds(SECTOR_FRAC)
    crane_s, _ = tour_seconds(Oc, 20 + t_scan, 1.0) if len(Oc) else (0, [])
    if len(Og):
        order = np.argsort(Og[:, 0]); parts = np.array_split(Og[order], a.n_ground)
        ground_s = max(tour_seconds(pp, 5 + t_scan, 1.0)[0] for pp in parts)
    else:
        ground_s = 0
    total_min = max(crane_s, ground_s) / 60
    log(f"crane {len(Oc)} stations {crane_s/60:.1f} min; ground {len(Og)} stations on {a.n_ground} AMRs {ground_s/60:.1f} min; total {total_min:.1f} min")
    # score on dense samples
    P, N, _ = geom.sample_surface(m, a.samples, seed=a.seed + 2)
    lab = geom.label_regions(P, N)
    seen, err, nerr, meas, src = simulate(m, P, N, st_heads, rng)
    cov100 = float(seen.mean()); cov3 = float((err <= 0.003).mean())
    rms = float(np.sqrt(np.nanmean(nerr[seen] ** 2)) * 1000)
    regions = {}
    area = m.area
    for li, name in enumerate(geom.REGIONS):
        s = lab == li
        if not s.any():
            continue
        regions[name] = dict(area_m2=float(s.mean() * area), cov3=float((err[s] <= 0.003).mean()), cov100=float(seen[s].mean()))
    R = dict(system='tls', bar_m=a.bar, sector_deg=SECTOR_DEG, res_mm_at_10m=a.res_mm, samples=a.samples, area_m2=float(area), coverage_100mm=cov100, coverage_3mm=cov3,
             rms_point_error_mm=rms, ratio=cov100 * 100 / rms, n_ground_amr=a.n_ground,
             crane_stations=int(len(Oc)), ground_stations=int(len(Og)), crane_min=crane_s / 60, ground_min=ground_s / 60,
             time_min=total_min, scan_s_per_station=t_scan, regions=regions,
             stations=[dict(kind=str(k), xyz=[float(v) for v in o]) for k, o in st])
    json.dump(R, open(os.path.join(a.out, f'results_{a.tag}.json'), 'w'), indent=1)
    sel = np.where(seen)[0]
    write_ply(os.path.join(a.out, f'scan_{a.tag}.ply'), meas[sel], src[sel])
    np.savez_compressed(os.path.join(a.out, f'state_{a.tag}.npz'), P=P, seen=seen, err=err, lab=lab, src=src)
    log(f"coverage 100 mm {cov100*100:.1f}%  3 mm {cov3*100:.1f}%  RMS {rms:.2f} mm  ratio {cov100*100/rms:.1f}  time {total_min:.1f} min")
    for k, v in regions.items():
        log(f"  {k:18s} {v['area_m2']:6.1f} m2  3mm {v['cov3']*100:5.1f}%  100mm {v['cov100']*100:5.1f}%")

if __name__ == '__main__':
    main()
