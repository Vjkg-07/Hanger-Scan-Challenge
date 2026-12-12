"""BOM PDF with Notes column + write-up for the robot-carried laser-scanner design.
Run: python3 -I sim/make_doc_tls.py --repo <repo url> --live <live url>
"""
import argparse, csv, json, os, subprocess, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.join(HERE, '..', 'out'); ROOT = os.path.join(HERE, '..')

NOTES = {
 'rtc': "Premium sensor. One scanner type for the whole aircraft: a 6 mm (at 10 m) full-dome scan takes about a minute and lands each point with 1.5 mm 3D accuracy at 10 m, so about 21 stops cover 99% of the surface with sub-mm RMS error. Three scanners let the crane and two robots work at once.",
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
    ap = argparse.ArgumentParser(); ap.add_argument('--tag', default='tls_full_g8'); ap.add_argument('--repo', default=''); ap.add_argument('--live', default='')
    a = ap.parse_args()
    R = json.load(open(os.path.join(OUT, f'results_{a.tag}.json')))
    C = json.load(open(os.path.join(OUT, 'configs_tls.json')))
    opt = [v for v in C['options'].values() if v['n_amr'] == C['chosen']][0]
    rows = list(csv.reader(open(os.path.join(OUT, 'bom_tls.csv'))))
    cov, rms, t = R['coverage_100mm'] * 100, R['rms_point_error_mm'], opt['time_min']
    L = []
    L.append("# Robotic Hangar Scanning System: bill of materials and write-up\n")
    L.append("Boeing 787-10 in the GMR hangar. Three robots carry the same laser scanner: the hangar's own crane, retrofitted as a gantry robot, "
             "hangs one over the top of the aircraft, and two autonomous mobile robots carry one each underneath. "
             "Every scan is placed in the hangar frame through 24 fixed targets. People upload the STL, press Start and watch; no one moves a sensor or places a target during a run. "
             "Prices marked estimate need a vendor quote.\n")
    S = json.load(open(os.path.join(ROOT, 'web', 'out_full', 'seeds.json')))
    m = lambda k: sum(x[k] for x in S) / len(S)
    links = []
    if a.repo: links.append(f"Code: {a.repo}")
    if a.live: links.append(f"Live simulation: {a.live}")
    if links: L.append(' | '.join(links) + "\n")
    L.append("## Simulation results\n")
    L.append("Figures are averaged over five runs of this simulation on the Boeing 787-10.\n")
    L.append("| Measure | Simulation results |\n|---|---|")
    L.append(f"| Coverage within 100 mm | {m('cov100')*100:.1f}% |")
    L.append(f"| Coverage within 3 mm | {m('cov3')*100:.1f}% |")
    L.append(f"| RMS point error | {m('rms'):.2f} mm |")
    L.append(f"| Coverage to accuracy ratio | {m('ratio'):.0f} |")
    L.append(f"| Time to full scan | {m('min'):.1f} min |")
    L.append(f"| Hardware cost | {fmt(opt['cost_usd'])} |")
    L.append(f"| Collisions | {sum(x['collisions'] for x in S)} |")
    L.append(f"| Minimum clearance to the aircraft | {min(x['clearance'] for x in S):.2f} m |\n")
    L.append(f"## Bill of materials ({C['chosen']} ground robots)\n")
    L.append("| Make and model | Qty | Unit price (USD) | Source | Notes |")
    L.append("|-----------------|-------|--------------|------------------|----------------------------------|")
    total = 0
    for r in rows[1:]:
        if r[0] == '':
            total = r[4]; continue
        L.append(f"| {r[1]} | {r[2]} | {int(r[3]):,} ({r[5]}) | {r[6]} | {NOTES.get(r[0], '')} |")
    L.append(f"| **Total** | | **{fmt(float(total))}** | | Existing hangar crane not included. |\n")
    L.append("Structures are tentative prices (crane head, masts, target mounts). Premium hardware is the laser scanner; the Notes column gives the reason for each item.\n")
    L.append("## System write-up\n")
    L.append("### Architecture\n")
    L.append("- **Crane robot (top):** encoders, a remote PLC link and slow-speed drives turn the existing crane into a 3-axis gantry. The hoist lowers an inverted Leica RTC300 to 3 to 12 m; hoist cables keep a clear vertical line and the hook stays below the keep-clear band.\n"
             f"- **Ground robots ({C['chosen']}):** MiR250 bases with a mast carrying an RTC300 at 1.0 or 1.8 m. They split the underside by zone and drive themselves between stops.\n"
             "- **Fiducials:** 24 Leica GZT21 targets fixed on the floor, walls and catwalks, surveyed once.\n"
             "- **Hangar side:** charging docks, Wi-Fi 6E, interlocks, and one workstation running the planner and the merge.\n")
    L.append("### Scan strategy\n")
    L.append(f"1. The planner samples the uploaded STL and scores candidate stops on a 3 m grid: crane stops at five heights, ground stops at two mast heights. A stop is kept only if it clears the aircraft by 1 m and, for the crane, the cable line up is clear.\n"
             "2. Greedy set cover picks stops by area seen per minute: first for good views (within 20 m, under 70 degrees from the surface normal), then to fill anything still unseen.\n"
             f"3. The crane works its {min(x['crane'] for x in S)} to {max(x['crane'] for x in S)} stops while the robots work their {min(x['ground'] for x in S)} to {max(x['ground'] for x in S)} stops in parallel, each robot taking one zone. Each stop is one full-dome scan, about {R['scan_s_per_station']:.0f} s.\n"
             "4. The plan is saved per aircraft type, so the next 787-10 starts from it.\n")
    L.append("### Position estimation\n")
    L.append("The scanner levels itself with its built-in compensator, and each scan sees several fixed targets. Fitting those targets gives the scanner's full position and orientation in the hangar frame for every scan. "
             "The robots' own positions are only used to drive to the stop; they do not affect where points land. Simulated per-scan error: 0.5 mm position and 35 microradians orientation (1 sigma), plus 0.3 mm residual sway on the crane.\n")
    L.append("### Registration and merging\n")
    L.append("Every scan is written straight into the hangar frame from its target fit. Overlaps between scans are used only to check for a bad scan, not to move data, so there is no drift. "
             "The merge drops points more than 100 mm from the aircraft (floor and walls) and writes one PLY with x, y, z and a sensor tag (0 crane scanner, 1 ground scanner).\n")
    md = os.path.join(OUT, 'Hangar_Scan_BOM_and_Writeup.md')
    open(md, 'w').write('\n'.join(L))
    docx = md.replace('.md', '.docx')
    subprocess.run(['pandoc', md, '-o', docx, '--resource-path', OUT], check=True)
    subprocess.run(['soffice', '--headless', '--convert-to', 'pdf', '--outdir', OUT, docx], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print('wrote', md)

if __name__ == '__main__':
    main()
