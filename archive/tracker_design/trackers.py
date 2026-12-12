"""Laser-tracker placement study: how many tracker stations see every sensor pose?
Leica AT960 + T-Mac: 6DoF tracking up to 30 m, needs clear line of sight. With wrist roll the T-Mac
is turned to face the tracker, so the test is range + line of sight past the aircraft.
Run after run_sim.py: python3 -I trackers.py --state ../out/state_<tag>.npz
"""
import argparse, json, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from scipy.spatial import cKDTree
import geom

RANGE_6DOF = 30.0

def sites(m, clear_tree):
    s = []
    for x in np.arange(-38, 38.1, 2.0):
        for y in np.arange(-34, 34.1, 2.0):
            s.append((x, y, 1.6, 'floor'))
    for z in (6.0 + 1.0, 12.0 + 1.0):
        for x in np.arange(-38, 38.1, 4.0):
            s.append((x, 35.2, z, f'catwalk {int(z-1)} m')); s.append((x, -35.2, z, f'catwalk {int(z-1)} m'))
        for y in np.arange(-34, 34.1, 4.0):
            s.append((39.2, y, z, f'catwalk {int(z-1)} m')); s.append((-39.2, y, z, f'catwalk {int(z-1)} m'))
    xyz = np.array([t[:3] for t in s], float)
    kind = [t[3] for t in s]
    ok = clear_tree.query(xyz)[0] > 1.0
    # floor tripods must not stand under a low part of the aircraft
    up = m.ray.intersects_location(xyz, np.tile([0, 0, 1.0], (len(xyz), 1)), multiple_hits=False)
    hz = np.full(len(xyz), np.inf); hz[up[1]] = up[0][:, 2]
    ok &= hz > 3.2
    return xyz[ok], [k for k, o in zip(kind, ok) if o]

def visible(m, S, T):
    """Boolean matrix [site, target]: within 30 m and line of sight clear."""
    V = np.zeros((len(S), len(T)), bool)
    for i, s in enumerate(S):
        d = T - s
        dist = np.linalg.norm(d, axis=1)
        inr = dist <= RANGE_6DOF
        idx = np.where(inr)[0]
        if len(idx) == 0:
            continue
        dn = d[idx] / dist[idx, None]
        loc, ri, _ = m.ray.intersects_location(np.tile(s, (len(idx), 1)), dn, multiple_hits=False)
        blocked = np.zeros(len(idx), bool)
        if len(ri):
            blocked[ri] = np.linalg.norm(loc - s, axis=1) < dist[idx[ri]] - 0.3
        V[i, idx[~blocked]] = True
    return V

def greedy(V, target_frac=1.0):
    covered = np.zeros(V.shape[1], bool); picks = []; curve = []
    while covered.mean() < target_frac:
        gain = (V & ~covered).sum(1)
        j = int(np.argmax(gain))
        if gain[j] == 0:
            break
        picks.append(j); covered |= V[j]; curve.append(float(covered.mean()))
    return picks, curve, covered

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--state', required=True)
    ap.add_argument('--mesh', default=os.path.join(os.path.dirname(__file__), '..', 'input', 'b787_10.stl'))
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    m = geom.load_mesh(a.mesh)
    d = np.load(a.state)
    Pc, _, _ = geom.sample_surface(m, 200_000, seed=3)
    ct = cKDTree(Pc)
    S, kind = sites(m, ct)
    crane = d['crane_org'] + [0, 0, 0.35]     # T-Mac on a short mast above the crane head
    ground = d['cams'] - 0.15 * d['axes']      # T-Mac just behind the camera on the tool flange
    res = {}
    for name, T in (('crane_head', crane), ('ground_robots', ground)):
        V = visible(m, S, T)
        picks, curve, cov = greedy(V)
        res[name] = dict(targets=int(len(T)), never_visible=float(1 - cov.mean()),
                         sites=[dict(xyz=[round(float(v), 2) for v in S[j]], kind=kind[j], cum_cover=round(c, 4))
                                for j, c in zip(picks, curve)])
        print(name, len(T), 'targets; sites needed:', len(picks), 'cum:', [round(c, 3) for c in curve][:12])
    # can one tracker site serve both crane and ground at once?
    out = a.out or os.path.join(os.path.dirname(a.state), 'trackers_' + os.path.basename(a.state).replace('state_', '').replace('.npz', '.json'))
    json.dump(res, open(out, 'w'), indent=1)
    print('wrote', out)

if __name__ == '__main__':
    main()
