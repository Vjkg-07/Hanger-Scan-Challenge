"""Charts from a simulation run: coverage views, region bars, sensor split, tracker sites, cost vs time.
Run: python3 -I report.py --tag full_tracker
"""
import argparse, json, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import geom

GOOD, WARN, CRIT = '#0aac23', '#fbb315', '#dc3c3d'
S1, S2 = '#257de0', '#f47230'
TXT, TXT2, GRID = '#191919', '#666666', '#e6e6e6'
plt.rcParams.update({'font.size': 9, 'axes.edgecolor': '#bbbbbb', 'axes.labelcolor': TXT2,
                     'xtick.color': TXT2, 'ytick.color': TXT2, 'axes.titlecolor': TXT, 'axes.titlesize': 10})

LABELS = {'fuselage_upper': 'Fuselage upper', 'fuselage_lower': 'Fuselage lower', 'wing_left_upper': 'Left wing upper',
          'wing_left_lower': 'Left wing lower', 'wing_right_upper': 'Right wing upper', 'wing_right_lower': 'Right wing lower',
          'htail_upper': 'Horizontal tail upper', 'htail_lower': 'Horizontal tail lower', 'fin': 'Fin',
          'nacelle_left': 'Left nacelle', 'nacelle_right': 'Right nacelle', 'pylons': 'Pylons',
          'nose_gear': 'Nose gear', 'main_gear': 'Main gear'}

def views(d, out):
    P = d['P']; N = d['N'].astype(float); c3 = d['cov3']; c100 = d['cov100']
    rng = np.random.default_rng(0)
    idx = rng.permutation(len(P))[:400000]
    st = np.where(c3, 0, np.where(c100, 1, 2))
    cols = np.array([GOOD, WARN, CRIT])
    fig, ax = plt.subplots(1, 3, figsize=(13, 4.6))
    specs = [('From above (upward-facing surfaces)', N[:, 2] >= 0, 0, 1, 2, 1),
             ('From below (downward-facing surfaces)', N[:, 2] < 0, 0, 1, 2, -1),
             ('Left side (y > 0 facing)', N[:, 1] > 0.3, 0, 2, 1, 1)]
    for a, (title, mask, i, j, k, sgn) in zip(ax, specs):
        s = idx[mask[idx]]
        # paint farthest first so the visible surface is on top
        o = np.argsort(sgn * P[s, k])
        s = s[o]
        # misses drawn last so they are never hidden
        s = np.r_[s[st[s] != 2], s[st[s] == 2]]
        a.scatter(P[s, i], P[s, j], c=cols[st[s]], s=0.3, linewidths=0, rasterized=True)
        a.set_title(title); a.set_aspect('equal'); a.set_xlabel('x (m)'); a.set_ylabel('y (m)' if j == 1 else 'z (m)')
        if sgn < 0 and k == 2:
            a.invert_yaxis()
    from matplotlib.lines import Line2D
    h = [Line2D([], [], marker='o', ls='', color=GOOD, label='Within 3 mm'),
         Line2D([], [], marker='o', ls='', color=WARN, label='Within 100 mm only'),
         Line2D([], [], marker='o', ls='', color=CRIT, label='Missed')]
    fig.legend(handles=h, loc='upper center', ncol=3, frameon=False, bbox_to_anchor=(0.5, 1.02))
    fig.tight_layout(rect=(0, 0, 1, 0.94)); fig.savefig(os.path.join(out, 'coverage_views.png'), dpi=160); plt.close(fig)

def regions(R, out):
    names = list(R['regions'].keys())
    v3 = np.array([R['regions'][n]['cov3'] for n in names]) * 100
    area = np.array([R['regions'][n]['area_m2'] for n in names])
    o = np.argsort(v3)
    fig, a = plt.subplots(figsize=(7, 4.6))
    y = np.arange(len(names))
    a.barh(y, v3[o], color=S1, height=0.6)
    for yy, val, ar in zip(y, v3[o], area[o]):
        a.text(min(val, 100) + 0.8, yy, f"{val:.1f}%  ({ar:.0f} m²)", va='center', color=TXT, fontsize=8)
    a.set_yticks(y); a.set_yticklabels([LABELS[names[i]] for i in o])
    a.set_xlim(0, 118); a.set_xlabel('Surface within 3 mm of a scan point (%)')
    a.grid(axis='x', color=GRID); a.set_axisbelow(True)
    a.spines[['top', 'right']].set_visible(False)
    a.set_title(f"Coverage by region at 3 mm (overall {R['coverage_3mm']*100:.1f}%)")
    fig.tight_layout(); fig.savefig(os.path.join(out, 'region_coverage.png'), dpi=160); plt.close(fig)

def trackers(d, T, out):
    P = d['P']; N = d['N'].astype(float)
    fig, a = plt.subplots(figsize=(8, 7))
    s = np.random.default_rng(1).permutation(len(P))[:150000]
    a.scatter(P[s, 0], P[s, 1], s=0.2, c='#cfcfcf', linewidths=0, rasterized=True)
    a.add_patch(plt.Rectangle((-40, -36), 80, 72, fill=False, ec=TXT2, lw=1))
    for name, col, mk in (('crane_head', S1, 's'), ('ground_robots', S2, 'o')):
        for i, site in enumerate(T[name]['sites']):
            if i > 0 and T[name]['sites'][i - 1]['cum_cover'] >= 0.995:
                break
            x, y, z = site['xyz']
            a.scatter([x], [y], marker=mk, s=70, color=col, edgecolor='white', linewidth=1.5, zorder=3,
                      label=('Crane-head tracker stations' if name == 'crane_head' else 'Ground-robot tracker stations') if i == 0 else None)
            a.annotate(f"{i+1}", (x, y), xytext=(5, 5), textcoords='offset points', fontsize=8, color=TXT)
    a.set_aspect('equal'); a.set_xlim(-42, 42); a.set_ylim(-38, 38)
    a.set_xlabel('x (m)'); a.set_ylabel('y (m)')
    a.set_title('Laser-tracker stations needed (30 m 6DoF range, clear line of sight)')
    a.legend(loc='upper right', frameon=False, fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(out, 'tracker_sites.png'), dpi=160); plt.close(fig)

def configs(C, out):
    short = {'Lean as priced last night': 'Lean, manual tracker moves',
             'Lean, robots only (tracker rover, charging docks, Wi-Fi 6E)': 'Robots only, T-Macs on ground robots',
             'Lean, robots only + reflector triads instead of ground T-Macs': 'Robots only, reflector triads (this BOM)',
             'Lean, robots only + reflector triads, no tall robot': 'No tall robot'}
    fig, a = plt.subplots(figsize=(7.5, 4.2))
    offs = [(6, -12), (6, 6), (6, 6), (6, -12)]
    for (k, v), off in zip(C['lean'].items(), offs):
        cov = v.get('coverage_3mm', C['coverage_3mm'])
        col = S1 if cov > 0.95 else S2
        a.scatter(v['time_h'], v['cost_usd'] / 1e6, s=70 if 'this' in short.get(k, '') or 'triads instead' in k else 50,
                  color=col, edgecolor='white', linewidth=1.5, zorder=3)
        a.annotate(f"{short.get(k, k)}: {cov*100:.1f}%", (v['time_h'], v['cost_usd'] / 1e6), xytext=off, textcoords='offset points',
                   fontsize=8, color=TXT, ha='right' if off[0] < 0 else 'left')
    from matplotlib.lines import Line2D
    a.legend(handles=[Line2D([], [], marker='o', ls='', color=S1, label='About 98.6% of surface within 3 mm'),
                      Line2D([], [], marker='o', ls='', color=S2, label='Under 90% within 3 mm')],
             loc='lower right', frameon=False, fontsize=8)
    a.scatter([5.2], [0.3356], s=50, color='#999999', zorder=3)
    a.annotate('GMR sample run: 0.13%', (5.2, 0.3356), xytext=(6, 4), textcoords='offset points', fontsize=8, color=TXT2)
    a.set_xlim(3.5, 7.5); a.set_ylim(0.2, 1.1); a.set_xlabel('Time to full scan (hours, simulated)'); a.set_ylabel('Hardware cost (USD millions)')
    a.grid(color=GRID); a.set_axisbelow(True); a.spines[['top', 'right']].set_visible(False)
    a.set_title('Lean options: cost against scan time')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'cost_vs_time.png'), dpi=160); plt.close(fig)

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--tag', required=True)
    ap.add_argument('--out', default=os.path.join(os.path.dirname(__file__), '..', 'out'))
    a = ap.parse_args()
    d = np.load(os.path.join(a.out, f'state_{a.tag}.npz'))
    R = json.load(open(os.path.join(a.out, f'results_{a.tag}.json')))
    views(d, a.out); regions(R, a.out)
    tp = os.path.join(a.out, f'trackers_{a.tag}.json')
    if os.path.exists(tp):
        trackers(d, json.load(open(tp)), a.out)
    cp = os.path.join(a.out, 'configs.json')
    if os.path.exists(cp):
        configs(json.load(open(cp)), a.out)
    print('charts written to', a.out)

if __name__ == '__main__':
    main()
