# Hangar Scan Challenge: simulation

Simulates the proposed system on the Boeing 787-10 mesh: crane-hung head with three LMI Gocator 2490 line profilers,
ground robots (cobot on a lift) with Zivid 2+ LR110 cameras, and Leica AT960 trackers with T-Mac probes for sensor poses.

## Run
    pip install -r requirements.txt
    python3 -I sim/run_sim.py --samples 1000000 --tag full_tracker          # plan + scan + coverage + PLY
    python3 -I sim/run_sim.py --samples 200000 --pose sample --tag ablation_samplepose --ply_points 0
    python3 -I sim/trackers.py --state out/state_full_tracker.npz            # tracker stations needed
    python3 -I sim/pricing.py --results out/results_full_tracker.json --trackers out/trackers_full_tracker.json --state out/state_full_tracker.npz
    python3 -I sim/report.py --tag full_tracker                              # charts
    python3 -I sim/make_doc.py --tag full_tracker --version v0.2             # BOM + write-up (MD, DOCX, PDF)
    streamlit run app.py                                                     # upload an STL, download the point cloud

## Files
- sim/geom.py: mesh loading, surface samples, region labels (areas match GMR's table within about 5%)
- sim/sensors.py: sensor geometry and error figures from data sheets
- sim/run_sim.py: crane pass planner, ground snapshot planner, error model, coverage, PLY writer
- sim/trackers.py: tracker station study (30 m 6DoF range, line of sight)
- sim/pricing.py: BOM and cost against time for each setup
- out/: results JSON, PLY, charts, BOM CSV, write-up
