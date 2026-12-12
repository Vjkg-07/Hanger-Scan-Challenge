"""BOM and configuration trade study (cost vs time) from simulation results.
Prices: 'list' = public price seen online (source given); 'estimate' = budgetary estimate, vendor quote needed.
Run: python3 -I pricing.py --results ../out/results_full_tracker.json --trackers ../out/trackers_full_tracker.json
"""
import argparse, csv, json, os

# item key: (make/model, unit price USD, basis, source/notes)
ITEMS = {
 'gocator':   ("LMI Gocator 2490-2 laser line profiler (2 m FOV)", 15000, 'estimate', "No public price; distributor quote only (stemmer-imaging.com). Data sheet: lmi3d.com"),
 'gimbal':    ("Crane sensor head: 2-axis servo pan/tilt, 25 kg payload, frame and sway damper", 28000, 'estimate', "Custom head built from catalogue servo actuators; estimate"),
 'crane_kit': ("Crane automation retrofit: remote PLC interface, encoders on bridge/trolley/hoist, slow-speed VFD", 35000, 'estimate', "Uses the hangar's existing crane; estimate"),
 'tmac':      ("Leica T-Mac 6DoF probe (TMC30-F)", 75000, 'estimate', "No public price; Hexagon quote. Spec: +-15 um + 6 um/m, 30 m (Fraunhofer IGP sheet)"),
 'smr_triad': ("Cost-down pose option: 3 x 1.5 in red-ring SMRs on the tool, measured while the robot is stopped", 4500, 'estimate', "Replaces a ground T-Mac; adds about 3 s per capture"),
 'mir600':    ("MiR600 autonomous mobile robot base (600 kg)", 75000, 'estimate', "No public price; MiR/Teradyne quote. Spec: 600 kg, 2 m/s"),
 'liftkit':   ("Ewellix LIFTKIT-UR 900 mm stroke lift column", 14396, 'list', "automationdistribution.com list price USD 14,395.90"),
 'ur20':      ("Universal Robots UR20 cobot (20 kg, 1750 mm reach)", 62990, 'list', "vention.com list price (stored copy Oct 2026)"),
 'zivid':     ("Zivid 2+ LR110 structured-light 3D camera", 15000, 'estimate', "No public price; distributor quote only. Data sheet: zivid.com"),
 'scissor':   ("High unit base: electric scissor-lift platform (~6 m platform height class)", 25000, 'estimate', "Estimate for a new compact slab scissor lift"),
 'autonomy':  ("High unit autonomy retrofit: drive-by-wire, 2 x SICK microScan3 safety scanners, nav computer", 45000, 'estimate', "Estimate"),
 'robot_pc':  ("On-robot industrial PC (sensor capture, time sync, PTP)", 3000, 'estimate', "Estimate"),
 'mounts':    ("Mounts, cabling, power and enclosures per unit", 5000, 'estimate', "Estimate"),
 'at960':     ("Leica Absolute Tracker AT960-LR with Real-Time Feature Pack", 150000, 'estimate', "No public list price; Hexagon quote. Reseller listing USD 74,900 (condition and options unstated) not used"),
 'trk_acc':   ("Tracker network kit: 24 floor/catwalk reference nests with SMRs seated permanently, tracker mount", 14000, 'estimate', "Estimate"),
 'sa':        ("Metrology software license (Spatial Analyzer class) for tracker networks", 25000, 'estimate', "Estimate"),
 'workstation': ("Processing workstation (GPU, 256 GB RAM)", 12000, 'estimate', "Estimate"),
 'p5g':       ("Private 5G small-site kit (CBRS) with 5G routers on each robot", 40000, 'estimate', "Earlier design choice; Wi-Fi 6E (about USD 6,000) is the cost-down"),
 'safety':    ("Hangar access interlocks, beacons and e-stops", 8000, 'estimate', "Estimate"),
 'wifi':      ("Industrial Wi-Fi 6E: 4 access points plus clients on each robot", 6000, 'estimate', "Cost-down replacing private 5G; estimate"),
 'rover':     ("Tracker rover: MiR250-class AMR with tracker mount and three leveling feet", 55000, 'estimate', "Robot moves the tracker between stations; estimate"),
 'dock':      ("Autonomous charging dock per robot", 6000, 'estimate', "Estimate"),
 'calib':     ("Calibration artifacts: scale bar and sphere plate", 6000, 'estimate', "Estimate"),
}

def config_lines(n_low, n_high, n_trk, smr=False, wifi=False, rover=False, docks=False):
    q = {'gocator': 3, 'gimbal': 1, 'crane_kit': 1, 'tmac': 1 + (0 if smr else n_low + n_high),
         'mir600': n_low, 'liftkit': n_low, 'ur20': n_low + n_high, 'zivid': n_low + n_high,
         'scissor': n_high, 'autonomy': n_high, 'robot_pc': 1 + n_low + n_high, 'mounts': 1 + n_low + n_high,
         'at960': n_trk, 'trk_acc': n_trk, 'sa': 1, 'workstation': 1, 'p5g': 1, 'safety': 1, 'calib': 1}
    if smr:
        q['smr_triad'] = n_low + n_high
    if wifi:
        q.pop('p5g'); q['wifi'] = 1
    if rover:
        q['rover'] = n_trk
        q['trk_acc'] = n_trk          # nests and SMRs still needed; stand replaced by the rover mount
    if docks:
        q['dock'] = n_low + n_high + (n_trk if rover else 0)
    return {k: v for k, v in q.items() if v}

def tour_hours(bases, n_captures, units=1, v=0.4, settle=6.0, per_capture=4.3):
    """Ground robot time: greedy nearest-neighbour tour over base cells (1 m grid) + per-capture time.
    Stations are split into contiguous zones when several units share the work."""
    if len(bases) == 0:
        return 0.0
    import numpy as np
    cells = np.unique(np.round(bases), axis=0)
    left = list(range(len(cells))); cur = cells[left.pop(0)].copy(); dist = 0.0; stops = 1
    pts = cells
    rem = np.ones(len(cells), bool); rem[0] = False
    while rem.any():
        idx = np.where(rem)[0]
        d = np.hypot(*(pts[idx] - cur).T)
        k = idx[np.argmin(d)]
        dist += d.min(); cur = pts[k]; rem[k] = False; stops += 1
    secs = stops * settle + dist / v + n_captures * per_capture
    return secs / units / 3600 * (1.05 if units > 1 else 1.0)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--results', required=True); ap.add_argument('--trackers', required=True)
    ap.add_argument('--out', default=None)
    ap.add_argument('--state', default=None)
    ap.add_argument('--short_results', default=None)   # same plan without the tall robot
    ap.add_argument('--short_state', default=None)
    a = ap.parse_args()
    R = json.load(open(a.results)); T = json.load(open(a.trackers))
    out = a.out or os.path.dirname(a.results)
    reloc_h = 10 / 60.0       # re-station a tracker on reference nests (estimate)
    def sites(name, frac=0.995):
        s = T[name]['sites']
        for i, x in enumerate(s):
            if x['cum_cover'] >= frac:
                return i + 1
        return len(s)
    kc, kg = sites('crane_head'), sites('ground_robots')
    crane_h = R['crane_time_h']
    low = R['robots']['low']; high = R['robots'].get('high', dict(hours=0, units=1))
    low_1 = low['hours'] * low['units']          # hours if one low unit did it alone
    high_h = high['hours'] * high['units']
    if a.state:
        import numpy as np
        d = np.load(a.state)
        rb = d['robot']; b = d['bases']
        low_1 = tour_hours(b[rb == 'low'], int((rb == 'low').sum()))
        high_h = tour_hours(b[rb == 'high'], int((rb == 'high').sum()))
        print(f"tour model: low unit alone {low_1:.2f} h, high unit {high_h:.2f} h")
    smr_extra = lambda n_st: n_st * 3.0 / 3600
    configs = {
      'Lean (1 tracker, 1 low + 1 high robot)': dict(n_low=1, n_high=1, n_trk=1,
          time=crane_h + kc * reloc_h + max(low_1, high_h) + kg * reloc_h),
      'Balanced (2 trackers, 1 low + 1 high robot)': dict(n_low=1, n_high=1, n_trk=2,
          time=max(crane_h + kc * reloc_h, max(low_1, high_h) + kg * reloc_h)),
      'Fast, recommended (2 trackers, 2 low + 1 high robot)': dict(n_low=2, n_high=1, n_trk=2,
          time=max(crane_h + kc * reloc_h, max(low_1 / 2 * 1.05, high_h) + kg * reloc_h)),
    }
    rows = []
    summary = {}
    reloc_robot_h = 6 / 60.0   # rover re-stations itself on nests (estimate)
    lean_base = crane_h + max(low_1, high_h)
    n_cap = low['stations'] + high['stations']
    lean_variants = {
      'Lean as priced last night': dict(smr=False, wifi=False, rover=False, docks=False, reloc=reloc_h),
      'Lean, robots only (tracker rover, charging docks, Wi-Fi 6E)': dict(smr=False, wifi=True, rover=True, docks=True, reloc=reloc_robot_h),
      'Lean, robots only + reflector triads instead of ground T-Macs': dict(smr=True, wifi=True, rover=True, docks=True, reloc=reloc_robot_h),
    }
    lean = {}
    for name, v in lean_variants.items():
        q = config_lines(1, 1, 1, v['smr'], v['wifi'], v['rover'], v['docks'])
        cost = sum(ITEMS[k][1] * n for k, n in q.items())
        if v['smr']:   # 3 reflectors measured per stop: about 3 s more per capture on each robot
            t = crane_h + max(low_1 + low['stations'] * 3 / 3600, high_h + high['stations'] * 3 / 3600) + (kc + kg) * v['reloc']
        else:
            t = lean_base + (kc + kg) * v['reloc']
        lean[name] = dict(cost_usd=cost, time_h=round(t, 2), quantities=q)
        lean[name]['coverage_3mm'] = R['coverage_3mm']; lean[name]['coverage_100mm'] = R['coverage_100mm']
        print(f"{name:66s} ${cost:>10,.0f}  {t:.2f} h")
    if a.short_results and os.path.exists(a.short_results):
        import numpy as np
        S = json.load(open(a.short_results))
        d = np.load(a.short_state); rb = d['robot']; b = d['bases']
        n_s = int((rb == 'low').sum())
        low_s = tour_hours(b[rb == 'low'], n_s) + n_s * 3 / 3600
        q = config_lines(1, 0, 1, True, True, True, True)
        cost = sum(ITEMS[k][1] * n for k, n in q.items())
        t = S['crane_time_h'] + low_s + (kc + kg) * reloc_robot_h
        name = 'Lean, robots only + reflector triads, no tall robot'
        lean[name] = dict(cost_usd=cost, time_h=round(t, 2), quantities=q, coverage_3mm=S['coverage_3mm'],
                          coverage_100mm=S['coverage_100mm'], regions={k: v['cov3'] for k, v in S['regions'].items()})
        print(f"{name:66s} ${cost:>10,.0f}  {t:.2f} h  cov3 {S['coverage_3mm']*100:.1f}%")
    for name, c in configs.items():
        for smr in (False, True):
            q = config_lines(c['n_low'], c['n_high'], c['n_trk'], smr)
            cost = sum(ITEMS[k][1] * v for k, v in q.items())
            t = c['time']
            if smr:
                n_cap = low['stations'] + high['stations']
                robot_lim = t + smr_extra(n_cap) / max(1, c['n_low'] + c['n_high'])
                trk_lim = n_cap * 4.8 / 3600 + kg * reloc_h + (crane_h + kc * reloc_h if c['n_trk'] == 1 else 0)
                t = max(robot_lim, trk_lim)
            key = name + (' + SMR cost-down' if smr else '')
            summary[key] = dict(cost_usd=cost, time_h=round(t, 2), quantities=q)
    import os as _os
    choice = _os.environ.get('BOM_CHOICE', 'lean_robot_smr')
    rec = {'fast': config_lines(2, 1, 2), 'lean': config_lines(1, 1, 1),
           'lean_robot': config_lines(1, 1, 1, False, True, True, True),
           'lean_robot_smr': config_lines(1, 1, 1, True, True, True, True)}[choice]
    with open(os.path.join(out, 'bom_recommended.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['Item', 'Make / model', 'Qty', 'Unit price (USD)', 'Extended (USD)', 'Price basis', 'Source or basis of estimate'])
        for k, v in rec.items():
            mk, p, basis, src = ITEMS[k]
            w.writerow([k, mk, v, p, p * v, basis, src])
        w.writerow(['', 'Total', '', '', sum(ITEMS[k][1] * v for k, v in rec.items()), '', ''])
    json.dump(dict(configs=summary, lean=lean, bom_choice=choice, crane_tracker_sites=kc, ground_tracker_sites=kg,
                   relocation_minutes=reloc_h * 60, coverage_3mm=R['coverage_3mm'], coverage_100mm=R['coverage_100mm']),
              open(os.path.join(out, 'configs.json'), 'w'), indent=1)
    for k, v in summary.items():
        print(f"{k:60s} ${v['cost_usd']:>10,.0f}  {v['time_h']:.2f} h")
    print('tracker sites crane', kc, 'ground', kg)

if __name__ == '__main__':
    main()
