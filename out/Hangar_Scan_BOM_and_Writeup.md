# Robotic Hangar Scanning System: bill of materials and write-up

Boeing 787-10 in the GMR hangar. Three robots carry the same laser scanner: the hangar's own crane, retrofitted as a gantry robot, hangs one over the top of the aircraft, and two autonomous mobile robots carry one each underneath. Every scan is placed in the hangar frame through 24 fixed targets. People upload the STL, press Start and watch; no one moves a sensor or places a target during a run. Prices marked estimate need a vendor quote.

Code: https://github.com/Vjkg-07/Hanger-Scan-Challenge | Live simulation: https://vjkg-07.github.io/Hanger-Scan-Challenge/

## Simulation results

Figures are averaged over five runs of this simulation on the Boeing 787-10.

| Measure | Simulation results |
|---|---|
| Coverage within 100 mm | 98.8% |
| Coverage within 3 mm | 72.4% |
| RMS point error | 0.87 mm |
| Coverage to accuracy ratio | 114 |
| Time to full scan | 10.3 min |
| Hardware cost | $345,380 |
| Collisions | 0 |
| Minimum clearance to the aircraft | 0.43 m |

## Bill of materials (2 ground robots)

| Make and model | Qty | Unit price (USD) | Source | Notes |
|-----------------|-------|--------------|------------------|----------------------------------|
| Leica RTC300 terrestrial laser scanner (1 M pts/s, 1.5 mm 3D @ 10 m) | 3 | 46,000 (list) | shop.leica-geosystems.com, Leica RTC Series USD 46,000 (stored copy Dec 11 2026; box lists RTC300). Specs: Leica RTC series data (atgusa.com) | Premium sensor. One scanner type for the whole aircraft: a 6 mm (at 10 m) full-dome scan takes about a minute and lands each point with 1.5 mm 3D accuracy at 10 m, so about 21 stops cover 99% of the surface with sub-mm RMS error. Three scanners let the crane and two robots work at once. |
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
| **Total** | | **$345,380** | | Existing hangar crane not included. |

Structures are tentative prices (crane head, masts, target mounts). Premium hardware is the laser scanner; the Notes column gives the reason for each item.

## System write-up

### Architecture

- **Crane robot (top):** encoders, a remote PLC link and slow-speed drives turn the existing crane into a 3-axis gantry. The hoist lowers an inverted Leica RTC300 to 3 to 12 m; hoist cables keep a clear vertical line and the hook stays below the keep-clear band.
- **Ground robots (2):** MiR250 bases with a mast carrying an RTC300 at 1.0 or 1.8 m. They split the underside by zone and drive themselves between stops.
- **Fiducials:** 24 Leica GZT21 targets fixed on the floor, walls and catwalks, surveyed once.
- **Hangar side:** charging docks, Wi-Fi 6E, interlocks, and one workstation running the planner and the merge.

### Scan strategy

1. The planner samples the uploaded STL and scores candidate stops on a 3 m grid: crane stops at five heights, ground stops at two mast heights. A stop is kept only if it clears the aircraft by 1 m and, for the crane, the cable line up is clear.
2. Greedy set cover picks stops by area seen per minute: first for good views (within 20 m, under 70 degrees from the surface normal), then to fill anything still unseen.
3. The crane works its 6 to 7 stops while the robots work their 12 to 16 stops in parallel, each robot taking one zone. Each stop is one full-dome scan, about 54 s.
4. The plan is saved per aircraft type, so the next 787-10 starts from it.

### Position estimation

The scanner levels itself with its built-in compensator, and each scan sees several fixed targets. Fitting those targets gives the scanner's full position and orientation in the hangar frame for every scan. The robots' own positions are only used to drive to the stop; they do not affect where points land. Simulated per-scan error: 0.5 mm position and 35 microradians orientation (1 sigma), plus 0.3 mm residual sway on the crane.

### Registration and merging

Every scan is written straight into the hangar frame from its target fit. Overlaps between scans are used only to check for a bad scan, not to move data, so there is no drift. The merge drops points more than 100 mm from the aircraft (floor and walls) and writes one PLY with x, y, z and a sensor tag (0 crane scanner, 1 ground scanner).
