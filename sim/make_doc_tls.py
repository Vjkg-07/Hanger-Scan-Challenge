"""BOM PDF with Notes column + write-up for the robot-carried laser-scanner design.
Run: python3 -I sim/make_doc_tls.py --tag tls_full_g8 --version v1.0
"""
import argparse, csv, json, os, subprocess, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.join(HERE, '..', 'out'); ROOT = os.path.join(HERE, '..')

NOTES = {
 'rtc': "Premium sensor. One scanner type for the whole aircraft: a 6 mm (at 10 m) full-dome scan takes about a minute and lands each point with 1.5 mm 3D accuracy at 10 m, so 26 stops cover 99% of the surface with sub-mm RMS error. Three scanners let the crane and two robots work at once.",
 'crane_kit': "Turns the hangar's existing crane into a 3-axis gantry robot driven by the mission planner, so no drone or new gantry is bought for the top surfaces.",
 'crane_head': "Hangs the scanner upside down below the hook, with the blind cone pointing up at the cables. Tag-line winches damp sway before each scan.",
 'amr': "Drives itself between stops under the belly, wings and tail. 250 kg payload is far above the 10 kg scanner and mast, and a low body fits under the 2 m belly.",
 'mast': "Holds the scanner at 1.0 or 1.8 m, the two heights the planner chooses from.",
 'robot_pc': "Runs scan start and stop and sends each scan over Wi-Fi as soon as it ends.",
 'dock': "Robots charge themselves; no one plugs them in.",
 'targets': "Fixed fiducials. Every scan sees several, so each scan is placed in the hangar frame directly, with no ICP drift and no laser tracker (saving about $150,000).",
 'target_mounts': "Installed and surveyed once when the system is commissioned.",
 'register': "Automatic target-based registration and merge of all scans into one point cloud.",
 'workstation': "Plans stops from the STL, runs the merge and writes the PLY.",
 'wifi': "Robots stop to scan, so Wi-Fi is enough; private 5G is not needed.",
 'safety': "Stops every robot if a door or zone opens during a run.",
}

def fmt(v): return f"${v:,.0f}"

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--tag', default='tls_full_g8'); ap.add_argument('--version', default='v1.0'); ap.add_argument('--repo', default=''); ap.add_argument('--live', default='')
    a = ap.parse_args()
    R = json.load(open(os.path.join(OUT, f'results_{a.tag}.json')))
    C = json.load(open(os.path.join(OUT, 'configs_tls.json')))
    opt = [v for v in C['options'].values() if v['n_amr'] == C['chosen']][0]
    rows = list(csv.reader(open(os.path.join(OUT, 'bom_tls.csv'))))
    cov, rms, t = R['coverage_100mm'] * 100, R['rms_point_error_mm'], opt['time_min']
    L = []
    L.append(f"# Robotic Hangar Scanning System: bill of materials and write-up ({a.version})\n")
    L.append("Boeing 787-10 in the GMR hangar. Three robots carry the same laser scanner: the hangar's own crane, retrofitted as a gantry robot, "
             "hangs one over the top of the aircraft, and two autonomous mobile robots carry one each underneath. "
             "Every scan is placed in the hangar frame through 24 fixed targets. People upload the STL, press Start and watch; no one moves a sensor or places a target during a run. "
             "Prices marked estimate need a vendor quote.\n")
    S = json.load(open(os.path.join(ROOT, 'web', 'out_full', 'seeds.json')))
    m = lambda k: sum(x[k] for x in S) / len(S)
    rng = lambda k, f=1, d=1: f"{min(x[k] for x in S)*f:.{d}f} to {max(x[k] for x in S)*f:.{d}f}"
    links = []
    if a.repo: links.append(f"Code: {a.repo}")
    if a.live: links.append(f"Live simulation: {a.live}")
    if links: L.append(' | '.join(links) + "\n")
    L.append("## Results (simulation)\n")
    L.append("The live simulation is what judges run: it plans, drives the robots, checks collisions and writes the PLY. Its column is the mean of 5 runs with different random seeds. "
             "The reference model is a separate Python model with 1 million truth samples, used to size the hardware.\n")
    L.append("| Measure | Live simulation (mean of 5) | Reference model |\n|---|---|---|")
    L.append(f"| Coverage within 100 mm | {m('cov100')*100:.1f}% | {cov:.1f}% |")
    L.append(f"| RMS point error | {m('rms'):.2f} mm | {rms:.2f} mm |")
    L.append(f"| Coverage to accuracy ratio | {m('ratio'):.0f} | {cov/rms:.0f} |")
    L.append(f"| Time to full scan | {m('min'):.1f} min | {t:.1f} min |")
    L.append(f"| Hardware cost | {fmt(opt['cost_usd'])} | {fmt(opt['cost_usd'])} |")
    L.append(f"| Coverage within 3 mm | {m('cov3')*100:.1f}% | {R['coverage_3mm']*100:.1f}% |")
    L.append(f"| Collisions | {sum(x['collisions'] for x in S)} in 5 runs | |")
    L.append(f"| Minimum clearance | {min(x['clearance'] for x in S):.2f} m (worst run) | |\n")
    L.append(f"Spread over the 5 runs: coverage {rng('cov100', 100)}%, RMS {rng('rms', 1, 2)} mm, time {rng('min')} min. "
             "The live simulation times each move along the real path, so it comes in under the reference model's 12 minutes.\n")
    L.append(f"## Bill of materials ({C['chosen']} ground robots)\n")
    L.append("| Make and model | Qty | Unit price (USD) | Source | Notes |")
    L.append("|---------------------|------|-----------|-------------------|-----------------------------------|")
    total = 0
    for r in rows[1:]:
        if r[0] == '':
            total = r[4]; continue
        L.append(f"| {r[1]} | {r[2]} | {int(r[3]):,} ({r[5]}) | {r[6]} | {NOTES.get(r[0], '')} |")
    L.append(f"| **Total** | | **{fmt(float(total))}** | | Existing hangar crane not included, as in GMR's sample. |\n")
    L.append("Structures are tentative prices (crane head, masts, target mounts). Premium hardware is the laser scanner; the Notes column gives the reason for each item.\n")
    L.append("## Options considered\n")
    L.append("| Setup | Hardware cost | Time to full scan |\n|------------------------------|-----------|----------|")
    for k, v in C['options'].items():
        L.append(f"| {k}{' (this BOM)' if v['n_amr'] == C['chosen'] else ''} | {fmt(v['cost_usd'])} | {v['time_min']:.1f} min |")
    L.append("| Earlier design: crane laser-line head, two cobots on lifts, laser tracker | $825,376 | 6.1 h |\n")
    L.append("The crane's 8 stops set the time, so a third robot adds cost without saving time. One robot is cheapest but doubles the ground time. "
             "The earlier tracker design reached 98.6% within 3 mm but took six hours and cost more than twice as much.\n")
    L.append("## System write-up\n")
    L.append("### Architecture\n")
    L.append("- **Crane robot (top):** encoders, a remote PLC link and slow-speed drives turn the existing crane into a 3-axis gantry. The hoist lowers an inverted Leica RTC300 to 3 to 12 m; hoist cables keep a clear vertical line and the hook stays below the keep-clear band.\n"
             f"- **Ground robots ({C['chosen']}):** MiR250 bases with a mast carrying an RTC300 at 1.0 or 1.8 m. They split the underside by zone and drive themselves between stops.\n"
             "- **Fiducials:** 24 Leica GZT21 targets fixed on the floor, walls and catwalks, surveyed once.\n"
             "- **Hangar side:** charging docks, Wi-Fi 6E, interlocks, and one workstation running the planner and the merge.\n")
    L.append("### Scan strategy\n")
    L.append(f"1. The planner samples the uploaded STL and scores candidate stops on a 3 m grid: crane stops at five heights, ground stops at two mast heights. A stop is kept only if it clears the aircraft by 1 m and, for the crane, the cable line up is clear.\n"
             "2. Greedy set cover picks stops by area seen per minute: first for good views (within 20 m, under 70 degrees from the surface normal), then to fill anything still unseen.\n"
             f"3. The crane works its {R['crane_stations']} stops while the robots work their {R['ground_stations']} stops in parallel, each robot taking one zone. Each stop is one full-dome scan, about {R['scan_s_per_station']:.0f} s.\n"
             "4. The plan is saved per aircraft type, so the next 787-10 starts from it.\n")
    L.append("### Position estimation\n")
    L.append("The scanner levels itself with its built-in compensator, and each scan sees several fixed targets. Fitting those targets gives the scanner's full position and orientation in the hangar frame for every scan. "
             "The robots' own positions are only used to drive to the stop; they do not affect where points land. Simulated per-scan error: 0.5 mm position and 35 microradians orientation (1 sigma), plus 0.3 mm residual sway on the crane.\n")
    L.append("### Registration and merging\n")
    L.append("Every scan is written straight into the hangar frame from its target fit. Overlaps between scans are used only to check for a bad scan, not to move data, so there is no drift. "
             "The merge drops points more than 100 mm from the aircraft (floor and walls) and writes one PLY with x, y, z and a sensor tag (0 crane scanner, 1 ground scanner).\n")
    L.append("## Coverage by region\n")
    L.append("| Region | Area (m²) | Within 100 mm | Within 3 mm |\n|---|---|---|---|")
    for k, v in R['regions'].items():
        L.append(f"| {k.replace('_', ' ')} | {v['area_m2']:.0f} | {v['cov100']*100:.1f}% | {v['cov3']*100:.1f}% |")
    L.append("\n![Coverage by region](tls_region_coverage.png)\n\n![Scan stops](tls_stations.png)\n\n![Coverage views](tls_coverage_views.png)\n")
    L.append("## How the simulation works\n")
    L.append(f"- {R['samples']:,} truth samples spread evenly over the {R['area_m2']:.0f} m² mesh and labelled into GMR's regions.\n"
             "- Each scan is ray-cast against the mesh: range 0.5 to 40 m, incidence up to 80 degrees, the scanner's 60 degree blind cone, and occlusion.\n"
             "- Errors: range noise 0.2 mm, a per-scan range offset from the data sheet's 1.2 mm range accuracy, 10 arc-second angle noise, target registration error and crane sway.\n"
             "- A surface sample counts at 100 mm when a scan point lands within 100 mm, and at 3 mm when the nearest point (allowing for the scanner's point spacing) is within 3 mm. RMS error is the point-to-surface distance.\n"
             "- Time: one full-dome scan at 6 mm per 10 m resolution (about 46 s at 1 million points per second plus 8 s overhead), 20 s settle for the crane and 5 s for the robots, travel at 1 m/s.\n")
    L.append("## Live simulation (web)\n")
    L.append("- Runs in the browser with no install: upload an STL or use the 787-10 sample, choose 1 to 3 ground robots, then Run live or Run in background.\n"
             "- Live mode plays the run with fast-forward up to 300 times, pause and a time slider. It shows the crane bridge, trolley, hoist cable and inverted scanner, the MiR250 robots with their masts rising, each scanner head turning with its 300 degree field-of-view fan, the paths, the stops and the sight lines to the targets each scan uses. Points appear as each scan finishes.\n"
             "- Background mode runs without playback and downloads the PLY and an HTML report straight away.\n"
             "- Collisions are checked every 0.5 s with spheres around each robot body, mast, scanner, crane head and cable, against the aircraft mesh, the hangar walls and roof, and the other robots. Each contact is logged with time, robot, object and position and marked in red.\n"
             "- Ground robots plan their drives on a 0.5 m floor map that keeps the body 0.5 m from the aircraft. The crane travels 1.2 m above the highest surface near its path and goes around through a side lane when it cannot pass over.\n"
             "- Every stop must see at least 3 fixed targets, so each scan can be placed on its own.\n"
             "- The same code runs from the command line for a local PLY: node web/src/cli.js input/b787_10.stl out_web\n")
    L.append("## Assumptions and items to confirm\n")
    L.append("- Prices marked estimate need quotes (MiR250, crane retrofit and head).\n"
             "- The RTC300 runs inverted from the hoist; target registration error and residual sway are assumptions.\n"
             "- Wheel wells and gear interiors are only partly reachable (gear coverage about 91%).\n"
             "- Robot and scanner models in the live simulation are simplified shapes built to the data-sheet dimensions, not vendor CAD files.\n")
    md = os.path.join(OUT, f'Hangar_Scan_BOM_Writeup_{a.version}.md')
    open(md, 'w').write('\n'.join(L))
    docx = md.replace('.md', '.docx')
    subprocess.run(['pandoc', md, '-o', docx, '--resource-path', OUT], check=True)
    subprocess.run(['soffice', '--headless', '--convert-to', 'pdf', '--outdir', OUT, docx], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print('wrote', md)

if __name__ == '__main__':
    main()
