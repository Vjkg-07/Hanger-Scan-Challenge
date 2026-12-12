# Robotic Hangar Scanning System: bill of materials and write-up (v1.0)

Boeing 787-10 in the GMR hangar. Three robots carry the same laser scanner: the hangar's own crane, retrofitted as a gantry robot, hangs one over the top of the aircraft, and two autonomous mobile robots carry one each underneath. Every scan is placed in the hangar frame through 24 fixed targets. People upload the STL, press Start and watch; no one moves a sensor or places a target during a run. Prices marked estimate need a vendor quote.

Code: https://github.com/Vjkg-07/Hanger-Scan-Challenge | Live simulation: https://vjkg-07.github.io/Hanger-Scan-Challenge/

## Results (simulation)

The live simulation is what judges run: it plans, drives the robots, checks collisions and writes the PLY. Its column is the mean of 5 runs with different random seeds. The reference model is a separate Python model with 1 million truth samples, used to size the hardware.

| Measure | Live simulation (mean of 5) | Reference model |
|---|---|---|
| Coverage within 100 mm | 98.8% | 99.2% |
| RMS point error | 0.87 mm | 0.88 mm |
| Coverage to accuracy ratio | 114 | 112 |
| Time to full scan | 10.3 min | 12.0 min |
| Hardware cost | $345,380 | $345,380 |
| Coverage within 3 mm | 72.4% | 77.4% |
| Collisions | 0 in 5 runs | |
| Minimum clearance | 0.43 m (worst run) | |

Spread over the 5 runs: coverage 98.6 to 99.0%, RMS 0.78 to 0.95 mm, time 9.7 to 10.9 min. The live simulation times each move along the real path, so it comes in under the reference model's 12 minutes.

## Bill of materials (2 ground robots)

| Make and model | Qty | Unit price (USD) | Source | Notes |
|---------------------|------|-----------|-------------------|-----------------------------------|
| Leica RTC300 terrestrial laser scanner (1 M pts/s, 1.5 mm 3D @ 10 m) | 3 | 46,000 (list) | shop.leica-geosystems.com, Leica RTC Series USD 46,000 (stored copy Dec 11 2026; box lists RTC300). Specs: Leica RTC series data (atgusa.com) | Premium sensor. One scanner type for the whole aircraft: a 6 mm (at 10 m) full-dome scan takes about a minute and lands each point with 1.5 mm 3D accuracy at 10 m, so 26 stops cover 99% of the surface with sub-mm RMS error. Three scanners let the crane and two robots work at once. |
| Crane automation retrofit: remote PLC interface, encoders on bridge/trolley/hoist, slow-speed VFD | 1 | 35,000 (estimate) | Uses the hangar's existing crane; estimate | Turns the hangar's existing crane into a 3-axis gantry robot driven by the mission planner, so no drone or new gantry is bought for the top surfaces. |
| Inverted scanner head hung below the crane hook: own cable winch (to 3 m), sway damper with tag lines, power and data | 1 | 10,000 (estimate) | Estimate | Hangs the scanner upside down below the hook, with the blind cone pointing up at the cables. Tag-line winches damp sway before each scan. |
| MiR250 autonomous mobile robot (250 kg payload) | 2 | 45,000 (estimate) | No public price; MiR/Teradyne quote | Drives itself between stops under the belly, wings and tail. 250 kg payload is far above the 10 kg scanner and mast, and a low body fits under the 2 m belly. |
| AMR scanner mast and quick-release scanner mount (1.0 to 1.8 m) | 2 | 4,000 (estimate) | Estimate | Holds the scanner at 1.0 or 1.8 m, the two heights the planner chooses from. |
| On-robot industrial PC (scan control, Wi-Fi client) | 3 | 3,000 (estimate) | Estimate | Runs scan start and stop and sends each scan over Wi-Fi as soon as it ends. |
| Autonomous charging dock per AMR | 2 | 6,000 (estimate) | Estimate | Robots charge themselves; no one plugs them in. |
| Leica GZT21 scanning targets, 24 fixed on floor, walls and catwalks | 24 | 470 (list) | shop.leica-geosystems.com, USD 470 each (stored copy Dec 11 2026) | Fixed fiducials. Every scan sees several, so each scan is placed in the hangar frame directly, with no ICP drift and no laser tracker (saving about $150,000). |
| Fixed target mounts and survey of the target network at commissioning | 1 | 4,000 (estimate) | Estimate | Installed and surveyed once when the system is commissioned. |
| Leica Cyclone REGISTER 360 PLUS, 1-year subscription (target registration, automation) | 1 | 5,100 (list) | shop.leica-geosystems.com, USD 5,100 (stored copy Dec 11 2026) | Automatic target-based registration and merge of all scans into one point cloud. |
| Processing workstation (GPU, 128 GB RAM) | 1 | 9,000 (estimate) | Estimate | Plans stops from the STL, runs the merge and writes the PLY. |
| Industrial Wi-Fi 6E: 4 access points plus clients | 1 | 6,000 (estimate) | Estimate | Robots stop to scan, so Wi-Fi is enough; private 5G is not needed. |
| Hangar access interlocks, beacons and e-stops | 1 | 8,000 (estimate) | Estimate | Stops every robot if a door or zone opens during a run. |
| **Total** | | **$345,380** | | Existing hangar crane not included, as in GMR's sample. |

Structures are tentative prices (crane head, masts, target mounts). Premium hardware is the laser scanner; the Notes column gives the reason for each item.

## Options considered

| Setup | Hardware cost | Time to full scan |
|------------------------------|-----------|----------|
| Crane scanner + 1 AMR scanner | $241,380 | 21.6 min |
| Crane scanner + 2 AMR scanners (this BOM) | $345,380 | 12.0 min |
| Crane scanner + 3 AMR scanners | $449,380 | 12.0 min |
| Earlier design: crane laser-line head, two cobots on lifts, laser tracker | $825,376 | 6.1 h |

The crane's 8 stops set the time, so a third robot adds cost without saving time. One robot is cheapest but doubles the ground time. The earlier tracker design reached 98.6% within 3 mm but took six hours and cost more than twice as much.

## System write-up

### Architecture

- **Crane robot (top):** encoders, a remote PLC link and slow-speed drives turn the existing crane into a 3-axis gantry. The hoist lowers an inverted Leica RTC300 to 3 to 12 m; hoist cables keep a clear vertical line and the hook stays below the keep-clear band.
- **Ground robots (2):** MiR250 bases with a mast carrying an RTC300 at 1.0 or 1.8 m. They split the underside by zone and drive themselves between stops.
- **Fiducials:** 24 Leica GZT21 targets fixed on the floor, walls and catwalks, surveyed once.
- **Hangar side:** charging docks, Wi-Fi 6E, interlocks, and one workstation running the planner and the merge.

### Scan strategy

1. The planner samples the uploaded STL and scores candidate stops on a 3 m grid: crane stops at five heights, ground stops at two mast heights. A stop is kept only if it clears the aircraft by 1 m and, for the crane, the cable line up is clear.
2. Greedy set cover picks stops by area seen per minute: first for good views (within 20 m, under 70 degrees from the surface normal), then to fill anything still unseen.
3. The crane works its 8 stops while the robots work their 18 stops in parallel, each robot taking one zone. Each stop is one full-dome scan, about 54 s.
4. The plan is saved per aircraft type, so the next 787-10 starts from it.

### Position estimation

The scanner levels itself with its built-in compensator, and each scan sees several fixed targets. Fitting those targets gives the scanner's full position and orientation in the hangar frame for every scan. The robots' own positions are only used to drive to the stop; they do not affect where points land. Simulated per-scan error: 0.5 mm position and 35 microradians orientation (1 sigma), plus 0.3 mm residual sway on the crane.

### Registration and merging

Every scan is written straight into the hangar frame from its target fit. Overlaps between scans are used only to check for a bad scan, not to move data, so there is no drift. The merge drops points more than 100 mm from the aircraft (floor and walls) and writes one PLY with x, y, z and a sensor tag (0 crane scanner, 1 ground scanner).

## Coverage by region

| Region | Area (m²) | Within 100 mm | Within 3 mm |
|---|---|---|---|
| fuselage upper | 574 | 99.9% | 75.7% |
| fuselage lower | 559 | 99.5% | 79.5% |
| wing left upper | 139 | 99.8% | 80.8% |
| wing left lower | 132 | 100.0% | 89.8% |
| wing right upper | 138 | 99.9% | 70.7% |
| wing right lower | 131 | 100.0% | 83.0% |
| htail upper | 59 | 100.0% | 75.9% |
| htail lower | 60 | 100.0% | 69.8% |
| fin | 92 | 100.0% | 78.1% |
| nacelle left | 95 | 96.3% | 72.2% |
| nacelle right | 94 | 95.8% | 71.3% |
| pylons | 2 | 100.0% | 97.3% |
| nose gear | 7 | 90.6% | 59.8% |
| main gear | 47 | 90.8% | 68.3% |

![Coverage by region](tls_region_coverage.png)

![Scan stops](tls_stations.png)

![Coverage views](tls_coverage_views.png)

## How the simulation works

- 1,000,000 truth samples spread evenly over the 2128 m² mesh and labelled into GMR's regions.
- Each scan is ray-cast against the mesh: range 0.5 to 40 m, incidence up to 80 degrees, the scanner's 60 degree blind cone, and occlusion.
- Errors: range noise 0.2 mm, a per-scan range offset from the data sheet's 1.2 mm range accuracy, 10 arc-second angle noise, target registration error and crane sway.
- A surface sample counts at 100 mm when a scan point lands within 100 mm, and at 3 mm when the nearest point (allowing for the scanner's point spacing) is within 3 mm. RMS error is the point-to-surface distance.
- Time: one full-dome scan at 6 mm per 10 m resolution (about 46 s at 1 million points per second plus 8 s overhead), 20 s settle for the crane and 5 s for the robots, travel at 1 m/s.

## Live simulation (web)

- Runs in the browser with no install: upload an STL or use the 787-10 sample, choose 1 to 3 ground robots, then Run live or Run in background.
- Live mode plays the run with fast-forward up to 300 times, pause and a time slider. It shows the crane bridge, trolley, hoist cable and inverted scanner, the MiR250 robots with their masts rising, each scanner head turning with its 300 degree field-of-view fan, the paths, the stops and the sight lines to the targets each scan uses. Points appear as each scan finishes.
- Background mode runs without playback and downloads the PLY and an HTML report straight away.
- Collisions are checked every 0.5 s with spheres around each robot body, mast, scanner, crane head and cable, against the aircraft mesh, the hangar walls and roof, and the other robots. Each contact is logged with time, robot, object and position and marked in red.
- Ground robots plan their drives on a 0.5 m floor map that keeps the body 0.5 m from the aircraft. The crane travels 1.2 m above the highest surface near its path and goes around through a side lane when it cannot pass over.
- Every stop must see at least 3 fixed targets, so each scan can be placed on its own.
- The same code runs from the command line for a local PLY: node web/src/cli.js input/b787_10.stl out_web

## Assumptions and items to confirm

- Prices marked estimate need quotes (MiR250, crane retrofit and head).
- The RTC300 runs inverted from the hoist; target registration error and residual sway are assumptions.
- Wheel wells and gear interiors are only partly reachable (gear coverage about 91%).
- Robot and scanner models in the live simulation are simplified shapes built to the data-sheet dimensions, not vendor CAD files.
