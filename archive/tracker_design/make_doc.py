"""Build the BOM + write-up (Markdown -> DOCX -> PDF) from simulation outputs.
Run: python3 -I make_doc.py --tag full_tracker --version v0.2
"""
import argparse, csv, json, os, subprocess
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', 'out')
SUB = os.path.join(HERE, '..', '..', 'hangar-scan-submission')

NOTES = {
 'gocator': "Premium: 2 m wide laser line lets one crane pass paint a 1+ m strip of the top surfaces at sub-mm spacing. Three on one head cut crane passes by two thirds.",
 'gimbal': "Servo pan-tilt, so the crane robot also scans the fin and upper fuselage sides without anyone re-aiming the bar.",
 'crane_kit': "Turns the hangar's own crane into a 70 m, 3-axis gantry robot driven by the mission planner, instead of buying a gantry.",
 'tmac': "Premium, crane head only: full position and angle 1,000 times a second, so crane sway drops out of the data while the head is moving.",
 'smr_triad': "Cost-down for the ground robots: they stop to shoot, so three reflectors on the tool give the same pose as a T-Mac for about $70,000 less each.",
 'mir600': "Carries lift, cobot and camera under the belly, wing roots and nacelles.",
 'liftkit': "Raises the cobot 0.9 m so one robot covers from the gear up to the lower fuselage sides.",
 'ur20': "20 kg payload carries the camera and reflectors at 1.75 m reach.",
 'zivid': "0.26 mm point precision; one 1 m-wide snapshot per stop.",
 'scissor': "Base of the tall robot for wing and tail undersides 5 to 7 m up. Least robotic line; see the options table for the cut.",
 'autonomy': "Makes the scissor platform a robot: it drives itself between stops behind certified safety scanners.",
 'at960': "Premium: one tracker places every sensor in the hangar frame. Without tracker poses the same plan scores 0.3% at 3 mm.",
 'rover': "Robot that carries the tracker to its next nest and levels it, so no one moves a tripod during the scan.",
 'trk_acc': "Installed once; the tracker re-measures these after every move to rejoin the same hangar frame.",
 'dock': "Robots charge themselves between runs; the calibration artifacts sit at the docks.",
 'calib': "Each robot scans these at the dock before and after a run as an automatic self-check.",
 'sa': "Scripted: ties every tracker station into one frame and reports pose uncertainty with no operator.",
 'wifi': "Replaces the private 5G kit (about $34,000 less); robots stop to shoot, so Wi-Fi latency is enough.",
}

LEAN_KEY = {'lean': 'Lean as priced last night',
            'lean_robot': 'Lean, robots only (tracker rover, charging docks, Wi-Fi 6E)',
            'lean_robot_smr': 'Lean, robots only + reflector triads instead of ground T-Macs'}

ROBOT_CHECK = [
 ("Crane head: 3 Gocators, pan-tilt, crane retrofit, T-Mac", "Crane runs as a 3-axis gantry robot from the mission plan; head is servo-driven.",
  "No one in the scan loop. GMR's hangar rules may still want an attendant with an e-stop while the crane moves over the aircraft (to confirm)."),
 ("Low robot: MiR600, lift column, UR20, Zivid, reflector triad", "Fully robotic: drives, lifts, aims and shoots.", "None."),
 ("Tall robot: scissor platform, autonomy retrofit, UR20, Zivid, reflector triad", "Robotic after the retrofit.", "None, but it is a converted access lift rather than a robot product."),
 ("Laser tracker on its rover", "Robot drives the tracker to the next nest, levels it and re-measures the nests by script.", "None. Last night's design had a person move a tripod."),
 ("Reference nests and reflectors", "Fixed infrastructure, seated once; robots measure them, nobody places targets per scan.", "One-time install and survey at commissioning."),
 ("Reflector triads on each ground robot", "Bolted to the tool; no loose targets.", "None."),
 ("Charging docks and calibration artifacts", "Robots charge and self-check on their own.", "None."),
 ("Wi-Fi 6E, robot PCs, metrology software, workstation", "Infrastructure; the planner turns the uploaded STL into the robot plan.", "A person uploads the STL and presses Start."),
 ("Interlocks, beacons, e-stops", "Stop all robots automatically if a door or zone opens.", "Responds to a fault."),
]

def fmt(v):
    return f"${v:,.0f}"

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--tag', default='full_tracker'); ap.add_argument('--version', default='v0.3')
    ap.add_argument('--ablation', default='ablation_samplepose')
    a = ap.parse_args()
    R = json.load(open(os.path.join(OUT, f'results_{a.tag}.json')))
    C = json.load(open(os.path.join(OUT, 'configs.json')))
    A = None
    ap_ = os.path.join(OUT, f'results_{a.ablation}.json')
    if os.path.exists(ap_):
        A = json.load(open(ap_))
    rows = list(csv.reader(open(os.path.join(OUT, 'bom_recommended.csv'))))
    rec_key = LEAN_KEY.get(C.get('bom_choice', 'lean_robot_smr'))
    rec = C['lean'][rec_key]
    L = []
    L.append(f"# Autonomous Hangar Scanning System: BOM and write-up ({a.version})\n")
    L.append("A robotic deployment for a Boeing 787-10 in the GMR hangar, built lean. Three robots do every scanning step: the hangar's own crane, "
             "retrofitted as a gantry robot, scans the top with a laser-line head; a low mobile cobot and a tall mobile cobot scan everything underneath. "
             "A fourth robot carries the one laser tracker that places every point in the hangar frame. "
             "People set the mission and watch; no one aims a sensor, moves a tracker or places a target during the scan. "
             "All prices marked estimate need a vendor quote.\n")
    L.append("## Headline results (simulation)\n")
    L.append("| Measure | This design | GMR sample run |\n|---|---|---|")
    L.append(f"| Surface within 3 mm of a point | {R['coverage_3mm']*100:.1f}% | 0.13% |")
    L.append(f"| Surface within 100 mm of a point | {R['coverage_100mm']*100:.1f}% | 10.9% |")
    L.append(f"| Time to full scan | {rec['time_h']:.1f} h | 5.2 h |")
    L.append(f"| Point position error (RMS) | {R['rms_point_error_mm']:.2f} mm | 20.1 mm before ICP |")
    L.append(f"| Hardware cost | {fmt(rec['cost_usd'])} (estimate) | $335,595 |\n")
    if A:
        L.append(f"The same scan plan with the sample run's pose noise instead of tracker poses gives {A['coverage_3mm']*100:.1f}% at 3 mm "
                 f"(still {A['coverage_100mm']*100:.1f}% at 100 mm). Pose accuracy, not sensor count, decides the 3 mm score, "
                 "which is why the tracker is the one premium item kept in a lean build.\n")
    L.append("## Bill of materials (Lean, robots only)\n")
    L.append("| Make and model | Qty | Unit price (USD) | Price basis | Source or basis of the price |")
    L.append("|--------------------------|-----|-----------|----------|------------------------|")
    total = 0; notes = []
    for r in rows[1:]:
        if r[0] == '':
            total = r[4]; continue
        L.append(f"| {r[1]} | {r[2]} | {int(r[3]):,} | {r[5]} | {r[6]} |")
        if r[0] in NOTES:
            notes.append(f"- **{r[1].split(' (')[0].split(':')[0]}:** {NOTES[r[0]]}")
    L.append(f"| **Total** | | **{fmt(float(total))}** | | |\n")
    L.append("### Notes on each item\n")
    L.extend(notes); L.append("")
    L.append("## Robotics-only check\n")
    L.append("Every line was checked against one rule: is it carried or run by a robot? Where a person is still involved, it is named.\n")
    L.append("| Item | How a robot carries or runs it | Person still needed |\n|----------------------|------------------------------|----------------------|")
    for a_, b_, c_ in ROBOT_CHECK:
        L.append(f"| {a_} | {b_} | {c_} |")
    L.append("\nWhat still needs a person: one-time commissioning (crane retrofit, nest install and survey), uploading the STL and pressing Start, "
             "any safety watch GMR's hangar rules require, and answering a fault.\n")
    L.append("## Lean options: cost, time and coverage\n")
    L.append("| Option | Hardware cost | Time to full scan | Within 3 mm |\n|--------------------------------------|------------|------------|------------|")
    for k, v in C['lean'].items():
        mark = ' (this BOM)' if k == rec_key else ''
        L.append(f"| {k}{mark} | {fmt(v['cost_usd'])} | {v['time_h']:.1f} h | {v.get('coverage_3mm', R['coverage_3mm'])*100:.1f}% |")
    nh = C['lean'].get('Lean, robots only + reflector triads, no tall robot')
    if nh:
        rg = nh['regions']
        L.append(f"\nCutting the tall robot saves {fmt(rec['cost_usd'] - nh['cost_usd'])} but drops 3 mm coverage to {nh['coverage_3mm']*100:.1f}%: "
                 f"wing undersides fall to about {min(rg['wing_left_lower'], rg['wing_right_lower'])*100:.0f}% and tail undersides to "
                 f"{rg['htail_lower']*100:.0f}%, because they sit 5 to 7 m up. Coverage carries 30% of the score, so the tall robot stays.")
    L.append(f"\nOne tracker means the crane sweep and the ground work run one after the other. The tracker rover re-stations on fixed nests: "
             f"{C['crane_tracker_sites']} stations for the crane head and {C['ground_tracker_sites']} for the ground robots, about 6 minutes per move (estimate). "
             "During the ground phase the two cobots work in the zone the tracker can see, and the tracker measures each robot's reflectors in turn at every stop.\n")
    L.append("![Cost against time](cost_vs_time.png)\n")
    L.append("## System write-up\n")
    L.append("### Architecture\n")
    L.append("- **Crane robot (top):** the hangar crane, retrofitted with encoders, a remote PLC link and slow-speed drives, runs as a 3-axis gantry. "
             "Its hoist lowers a servo pan-tilt head with three Gocator 2490 laser-line sensors and a T-Mac. "
             "Hoist cables stay clear of the aircraft and the hook stays above the keep-clear zone.\n"
             "- **Low robot:** MiR600 base, Ewellix 900 mm lift column, UR20 cobot, Zivid 2+ LR110 camera and a three-reflector triad. "
             "It drives under the belly, wing roots and nacelles and shoots about 1.45 m from the surface.\n"
             "- **Tall robot:** the same cobot, camera and triad on a scissor platform made self-driving with drive-by-wire and safety scanners, for wing and tail undersides 5 to 7 m up.\n"
             "- **Tracker robot:** one Leica AT960 carried by a MiR250-class rover that parks on fixed floor nests and re-measures the reference network after every move.\n"
             "- **Hangar side:** charging docks with calibration artifacts, Wi-Fi 6E, interlocks, and one workstation running the mission planner and merge.\n"
             "- **Rails later:** a floor rail for the low robot is the upgrade path once a hangar commits to one aircraft type.\n")
    L.append("### Scan strategy\n")
    L.append(f"1. Robots leave their docks and scan the calibration artifacts as a self-check. The planner has already turned the uploaded STL into crane passes and robot stops.\n"
             f"2. The tracker rover parks at the first crane station; the crane robot runs {R['crane_passes']} passes ({R['crane_time_h']:.1f} h): straight-down passes for the crown, wings and tail, then tilted passes for the fuselage sides and fin.\n"
             f"3. The rover moves to the ground stations; the low and tall robots work the underside zone by zone ({R['ground_stations']:,} snapshots planned).\n"
             "4. Gap fill: the planner reruns on whatever is still missing, with closer and tilted views.\n"
             "5. Robots return to dock and self-check again. The plan is saved as a recipe per aircraft type, so the next 787-10 starts from a known plan.\n")
    L.append("### Position estimation\n")
    L.append("The crane head moves while scanning, so it carries a T-Mac: the tracker reports its position and orientation at up to 1 kHz, time-stamped against the sensor trigger. "
             "The ground robots stop to shoot, so the tracker measures the three reflectors on the tool at each stop and a hand-eye calibration gives the camera pose. "
             "Pose error in the simulation: 0.15 mm position and 0.012 degree orientation (1 sigma), plus 0.3 mm time-sync error on the moving crane head. "
             "No dead reckoning or ICP is needed to place points.\n")
    L.append("### Registration and merging\n")
    L.append("Every tracker station is tied into one hangar frame through 24 fixed nests on the floor and catwalks, re-measured by script after each move. "
             "Every point is written straight into that frame. Overlaps are only checked (cloud-to-cloud distance) to flag a bad capture, not used to move data. "
             "Output is a single point cloud in the same PLY layout as the sample (x, y, z float; sensor uchar: 0 crane head, 1 ground camera).\n")
    L.append("## Coverage by region\n")
    L.append("| Region | Area (m²) | Within 3 mm | Within 100 mm |\n|---|---|---|---|")
    for k, v in R['regions'].items():
        L.append(f"| {k.replace('_', ' ')} | {v['area_m2']:.0f} | {v['cov3']*100:.1f}% | {v['cov100']*100:.1f}% |")
    L.append("\n![Coverage by region](region_coverage.png)\n\n![Coverage views](coverage_views.png)\n\n![Tracker stations](tracker_sites.png)\n")
    L.append("## How the simulation works\n")
    L.append(f"- {R['samples']:,} truth samples spread evenly over the {R['area_m2']:.0f} m² mesh, labelled into GMR's regions.\n"
             "- Every sensor view is ray-cast against the mesh (range, field of view, incidence up to 70 degrees, occlusion). "
             "Hoist-cable clearance and robot reach (base under the aircraft, lift height, arm reach) are checked for every pose.\n"
             "- Errors come from the data sheets (Gocator linearity, Zivid precision and trueness) and the tracker pose model.\n"
             "- A truth sample counts at 3 mm when its measured point lands within 3 mm, allowing for the sensors' native point spacing (1.1 mm or finer).\n"
             "- Time: crane passes at 0.5 m/s; ground robots follow a nearest-neighbour tour at 0.4 m/s with 6 s settle per stop and 4.3 s per capture, plus 3 s per stop for the reflectors.\n"
             "- Limits: no wheel-well interiors in the mesh; crane timing assumes three sensors share each pass; times are estimates.\n")
    L.append("## Assumptions and items to confirm\n")
    L.append("- Prices marked estimate need quotes (tracker, T-Mac, sensors, AMRs, scissor platform and retrofit).\n"
             "- Rover re-station time (6 minutes) and reflector-triad pose accuracy equal to a T-Mac while stopped are assumptions.\n"
             "- The crane can be driven by remote PLC at about 0.5 m/s with the hoist holding height.\n"
             "- GMR's hangar rules on whether a person must watch the crane over the aircraft.\n")
    md = os.path.join(OUT, f'Hangar_Scan_BOM_Writeup_{a.version}.md')
    open(md, 'w').write('\n'.join(L))
    docx = md.replace('.md', '.docx')
    subprocess.run(['pandoc', md, '-o', docx, '--resource-path', OUT], check=True)
    subprocess.run(['soffice', '--headless', '--convert-to', 'pdf', '--outdir', OUT, docx], check=True,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print('wrote', md, docx, docx.replace('.docx', '.pdf'))

if __name__ == '__main__':
    main()
