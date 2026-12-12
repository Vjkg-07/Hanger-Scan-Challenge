# Hangar Scan Challenge: robotic laser-scanner system

A robot-only system that scans a whole aircraft in a hangar in about 10 minutes, with sub-millimetre point error.

- **Crane robot (top):** the hangar's existing crane, retrofitted as a 3-axis gantry robot, lowers an inverted Leica RTC300 laser scanner on its own winch.
- **Ground robots (underside):** two MiR250 autonomous mobile robots, each with a mast carrying a Leica RTC300 at 1.0 or 1.8 m.
- **Fiducials:** 24 fixed Leica GZT21 targets. Every scan is placed in the hangar frame from the targets it sees, so there is no drift between scans.

| Measure (Boeing 787-10) | Live simulation, mean of 5 runs | Reference model |
|---|---|---|
| Coverage within 100 mm | 98.8% | 99.2% |
| Coverage within 3 mm | 72.4% | 77.4% |
| RMS point error | 0.87 mm | 0.88 mm |
| Coverage to accuracy ratio | 114 | 112 |
| Time to full scan | 10.3 min | 12.0 min |
| Hardware cost | $345,380 | $345,380 |
| Collisions | 0 | |

The bill of materials and write-up are in `out/Hangar_Scan_BOM_Writeup_v1.0.pdf`. The sensor configuration is `sensors.json`.

## 1. Live simulation (browser, no install)

Open `index.html` from any static web server, for example:

    python3 -m http.server 8000
    # then open http://localhost:8000/

1. Upload an STL (binary or ASCII, metres, x nose-forward, y left, z up), or press **Use the Boeing 787-10 sample** if `input/b787_10.stl` is present (the challenge's aircraft file is not included in this repo).
2. Choose 1 to 3 ground robots.
3. **Run live** plays the run: crane bridge, trolley, cable and scanner head; MiR250 robots driving and raising their masts; each scanner turning with its 300 degree field of view; paths, stops and sight lines to targets. Fast-forward up to 300 times, pause or scrub.
4. **Run in background** skips playback and downloads `scan.ply` and `report.html` as soon as the run ends.
5. Download the stitched point cloud (PLY: x, y, z, sensor tag 0 crane, 1 ground), the HTML report or the JSON report at any time.

Collisions are checked every 0.5 s against the aircraft, the hangar walls and roof, and the other robots. Each contact is logged with its time, robot, object and position, and marked in red in the 3D view.

The page draws with three.js 0.160 (MIT licence), included in web/vendor/three. The simulation itself (`web/src/sim-core.js`) has no dependencies.

## 2. Local run to a PLY (Node 18 or newer, no install)

    node web/src/cli.js input/b787_10.stl out_web                 # 2 ground robots, 200k scoring samples
    node web/src/cli.js my_aircraft.stl out_web --robots 3 --samples 600000
    node web/src/seeds.js input/b787_10.stl 5                     # 5 runs with different seeds

Writes `scan.ply`, `report.json` and `report.html`. A run takes about 30 to 60 seconds.

## 3. Reference model and documents (Python)

    pip install -r requirements.txt
    cd sim
    python3 tls.py --samples 1000000 --plan_samples 150000 --min_gain 0.008 --tag tls_full_g8   # plan, scan, score, PLY
    python3 pricing_tls.py                       # BOM and cost against time for 1 to 3 robots
    python3 report_tls.py                        # charts
    python3 make_doc_tls.py --version v1.0       # BOM and write-up (MD, DOCX, PDF; needs pandoc and LibreOffice)

## How the simulation works

1. **Planner:** samples the surface, scores candidate stops on a 3 m grid (crane at 3 to 12 m, ground masts at 1.0 and 1.8 m), and picks stops by greedy set cover on area seen per minute. A stop is kept only if it clears the aircraft by 1 m, has a clear cable line (crane) or room for the robot (ground), and sees at least 3 targets.
2. **Scans:** ray-cast from each stop against the mesh with the RTC300's range (0.5 to 40 m used), incidence limit, blind cone and occlusion.
3. **Errors:** range noise, a per-scan range offset, angle noise, target registration error (0.5 mm, 35 microradians) and crane sway (0.3 mm). The in-plane point spacing counts toward the 3 mm figure.
4. **Motion:** the crane moves at 1 m/s and hoists at 0.5 m/s, 1.2 m above the highest surface near its path, and goes around through a side lane when needed. Ground robots drive at 1 m/s on A* paths over a 0.5 m floor map that keeps 0.5 m from the aircraft. Each stop is settle plus one full-dome scan (about 54 s).
5. **Scoring:** coverage within 100 mm and 3 mm, RMS point-to-surface error, ratio, time to full scan, collisions, minimum clearance.

## Files

- `index.html`, `web/src/`: live simulation (`sim-core.js` core, `worker.js`, `app.js` viewer, `cli.js` and `seeds.js` command line)
- `sensors.json`: scanner and target configuration with data-sheet link
- `sim/`: Python reference model, pricing, charts, document builder
- `input/`: put the aircraft STL here (not included in this repo)
- `out/`: BOM and write-up, charts, BOM CSV, results
- `archive/tracker_design/`: an earlier design (laser-line head, cobots, laser tracker) kept for comparison

## Assumptions

Prices marked estimate need vendor quotes. The inverted RTC300, target registration error and crane sway are modelled assumptions. Robot and scanner models in the viewer are simplified shapes built to data-sheet dimensions, not vendor CAD.
