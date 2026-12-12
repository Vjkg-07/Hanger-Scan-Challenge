"""Charts for the laser-scanner design: coverage by region, station map, coverage views.
Run: python3 -I sim/report_tls.py --tag tls_full_g8 --n_amr 2
"""
import argparse, json, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from report import plt, GOOD, WARN, CRIT, S1, S2, TXT, TXT2, GRID, LABELS
import geom

def style(a):
    a.grid(color=GRID); a.set_axisbelow(True); a.spines[['top', 'right']].set_visible(False)

def regions(R, out):
    names = list(R['regions'].keys())
    v100 = np.array([R['regions'][n]['cov100'] for n in names]) * 100
    v3 = np.array([R['regions'][n]['cov3'] for n in names]) * 100
    area = np.array([R['regions'][n]['area_m2'] for n in names])
    o = np.argsort(v100); y = np.arange(len(names))
    fig, a = plt.subplots(figsize=(7, 4.6))
    a.barh(y + 0.18, v100[o], color=S1, height=0.34, label='Within 100 mm')
    a.barh(y - 0.18, v3[o], color=S2, height=0.34, label='Within 3 mm')
    for yy, val, ar in zip(y, v100[o], area[o]):
        a.text(min(val, 100) + 0.8, yy + 0.18, f"{val:.1f}%  ({ar:.0f} m²)", va='center', color=TXT, fontsize=7.5)
    a.set_yticks(y); a.set_yticklabels([LABELS[names[i]] for i in o]); a.set_xlim(0, 122)
    a.set_xlabel('Surface with a scan point within the distance (%)'); a.legend(loc='lower right', frameon=False, fontsize=8)
    a.grid(axis='x', color=GRID); a.set_axisbelow(True); a.spines[['top', 'right']].set_visible(False)
    a.set_title(f"Coverage by region (overall {R['coverage_100mm']*100:.1f}% at 100 mm, {R['coverage_3mm']*100:.1f}% at 3 mm)")
    fig.tight_layout(); fig.savefig(os.path.join(out, 'tls_region_coverage.png'), dpi=160); plt.close(fig)

def stations(R, d, out):
    P = d['P']; k = np.random.default_rng(0).choice(len(P), 60000, replace=False)
    fig, a = plt.subplots(figsize=(7, 5.6))
    a.scatter(P[k, 0], P[k, 1], s=0.3, color='#cfcfcf', zorder=1)
    cr = np.array([s['xyz'] for s in R['stations'] if s['kind'] == 'crane'])
    gr = np.array([s['xyz'] for s in R['stations'] if s['kind'] == 'ground'])
    bar = R.get('bar_m', 0)
    if len(cr):
        a.scatter(cr[:, 0], cr[:, 1], s=60, marker='s', color=S1, edgecolor='white', zorder=3, label=f'Crane scanner stops ({len(cr)})')
        for i, p in enumerate(cr):
            a.annotate(f"{p[2]:.0f} m", p[:2], xytext=(5, 4), textcoords='offset points', fontsize=7, color=S1)
    if len(gr):
        a.scatter(gr[:, 0], gr[:, 1], s=40, marker='o', color=S2, edgecolor='white', zorder=3, label=f'Ground robot stops ({len(gr)})')
    a.set_aspect('equal'); a.set_xlim(-40, 40); a.set_ylim(-36, 36)
    a.set_xlabel('x (m, nose forward)'); a.set_ylabel('y (m, left)')
    a.legend(loc='lower left', frameon=False, fontsize=8); style(a)
    a.set_title('Scan stops (crane labels give scanner height)')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'tls_stations.png'), dpi=160); plt.close(fig)

def views(d, out):
    P, seen, err = d['P'], d['seen'], d['err']
    k = np.random.default_rng(1).choice(len(P), 250000, replace=False)
    col = np.where(err[k] <= 0.003, GOOD, np.where(seen[k], WARN, CRIT))
    fig, ax = plt.subplots(1, 2, figsize=(10, 4.2))
    for a, (i, j, ttl, flip) in zip(ax, [(0, 1, 'Top view', False), (0, 1, 'Bottom view', True)]):
        z = P[k, 2]
        o = np.argsort(z if not flip else -z)
        a.scatter(P[k][o, i], P[k][o, j], s=0.4, c=col[o])
        a.set_aspect('equal'); a.set_title(ttl); a.axis('off')
    fig.text(0.5, 0.02, "Green: within 3 mm.  Amber: within 100 mm.  Red: no point within 100 mm.", ha='center', fontsize=8, color=TXT2)
    fig.tight_layout(rect=(0, 0.05, 1, 1)); fig.savefig(os.path.join(out, 'tls_coverage_views.png'), dpi=160); plt.close(fig)

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--tag', default='tls_full_g8'); ap.add_argument('--n_amr', type=int, default=2)
    a = ap.parse_args()
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'out')
    R = json.load(open(os.path.join(out, f'results_{a.tag}.json')))
    C = json.load(open(os.path.join(out, 'configs_tls.json')))
    opt = [v for v in C['options'].values() if v['n_amr'] == a.n_amr][0]
    d = np.load(os.path.join(out, f'state_{a.tag}.npz'))
    regions(R, out); stations(R, d, out); views(d, out)
    print('charts written')

if __name__ == '__main__':
    main()
