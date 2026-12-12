"""BOM and options for the robot-carried laser scanner design (tls.py results)."""
import argparse, csv, json, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from tls import tour_seconds, dome_seconds

ITEMS = {
 'rtc':       ("Leica RTC300 terrestrial laser scanner (1 M pts/s, 1.5 mm 3D @ 10 m)", 46000, 'list',
               "shop.leica-geosystems.com, Leica RTC Series USD 46,000 (stored copy Dec 11 2026; box lists RTC300). Specs: Leica RTC series data (atgusa.com)"),
 'crane_kit': ("Crane automation retrofit: remote PLC interface, encoders on bridge/trolley/hoist, slow-speed VFD", 35000, 'estimate', "Uses the hangar's existing crane; estimate"),
 'crane_head':("Inverted scanner head hung below the crane hook: own cable winch (to 3 m), sway damper with tag lines, power and data", 10000, 'estimate', "Estimate"),
 'amr':       ("MiR250 autonomous mobile robot (250 kg payload)", 45000, 'estimate', "No public price; MiR/Teradyne quote"),
 'mast':      ("AMR scanner mast and quick-release scanner mount (1.0 to 1.8 m)", 4000, 'estimate', "Estimate"),
 'robot_pc':  ("On-robot industrial PC (scan control, Wi-Fi client)", 3000, 'estimate', "Estimate"),
 'dock':      ("Autonomous charging dock per AMR", 6000, 'estimate', "Estimate"),
 'targets':   ("Leica GZT21 scanning targets, 24 fixed on floor, walls and catwalks", 470, 'list', "shop.leica-geosystems.com, USD 470 each (stored copy Dec 11 2026)"),
 'target_mounts': ("Fixed target mounts and survey of the target network at commissioning", 4000, 'estimate', "Estimate"),
 'register':  ("Leica Cyclone REGISTER 360 PLUS, 1-year subscription (target registration, automation)", 5100, 'list', "shop.leica-geosystems.com, USD 5,100 (stored copy Dec 11 2026)"),
 'workstation': ("Processing workstation (GPU, 128 GB RAM)", 9000, 'estimate', "Estimate"),
 'wifi':      ("Industrial Wi-Fi 6E: 4 access points plus clients", 6000, 'estimate', "Estimate"),
 'safety':    ("Hangar access interlocks, beacons and e-stops", 8000, 'estimate', "Estimate"),
}

def lines(n_amr):
    return {'rtc': 1 + n_amr, 'crane_kit': 1, 'crane_head': 1, 'amr': n_amr, 'mast': n_amr, 'robot_pc': 1 + n_amr,
            'dock': n_amr, 'targets': 24, 'target_mounts': 1, 'register': 1, 'workstation': 1, 'wifi': 1, 'safety': 1}

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--tag', default='tls_full_g8'); ap.add_argument('--n_amr', type=int, default=2)
    a = ap.parse_args()
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'out')
    R = json.load(open(os.path.join(out, f'results_{a.tag}.json')))
    Og = np.array([s['xyz'] for s in R['stations'] if s['kind'] == 'ground'])
    t_scan = R['scan_s_per_station']
    opts = {}
    for n in (1, 2, 3):
        order = np.argsort(Og[:, 0]); parts = np.array_split(Og[order], n)
        g = max(tour_seconds(pp, 5 + t_scan, 1.0)[0] for pp in parts) / 60
        t = max(R['crane_min'], g)
        q = lines(n); cost = sum(ITEMS[k][1] * v for k, v in q.items())
        opts[f'Crane scanner + {n} AMR scanner{"s" if n > 1 else ""}'] = dict(n_amr=n, cost_usd=cost, time_min=round(t, 1), ground_min=round(g, 1))
        print(f"{n} AMR: ${cost:,.0f}  {t:.1f} min (crane {R['crane_min']:.1f}, ground {g:.1f})")
    q = lines(a.n_amr)
    with open(os.path.join(out, 'bom_tls.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['Item', 'Make / model', 'Qty', 'Unit price (USD)', 'Extended (USD)', 'Price basis', 'Source or basis of estimate'])
        for k, v in q.items():
            mk, p, basis, src = ITEMS[k]; w.writerow([k, mk, v, p, p * v, basis, src])
        w.writerow(['', 'Total', '', '', sum(ITEMS[k][1] * v for k, v in q.items()), '', ''])
    json.dump(dict(options=opts, chosen=a.n_amr, tag=a.tag), open(os.path.join(out, 'configs_tls.json'), 'w'), indent=1)

if __name__ == '__main__':
    main()
