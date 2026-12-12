"""Judge-facing page: upload an aircraft STL, run the scan simulation, download the point cloud.
Run locally: streamlit run app.py   (host on any small VM or a Streamlit/Hugging Face space)
"""
import json, os, subprocess, sys, tempfile
import streamlit as st

HERE = os.path.dirname(os.path.abspath(__file__))
st.set_page_config(page_title="Hangar Scan simulation", layout="wide")
st.title("Autonomous hangar scan: simulation")
st.write("Upload an aircraft mesh (STL, metres, origin centred, x along the fuselage, z up). "
         "The planner places crane passes and ground-robot snapshots, simulates sensor and laser-tracker error, "
         "and returns the point cloud and coverage at 3 mm and 100 mm.")
up = st.file_uploader("Aircraft STL", type=["stl"])
samples = st.select_slider("Truth samples (more is slower)", options=[100_000, 200_000, 500_000, 1_000_000], value=200_000)
pose = st.radio("Sensor poses", ["tracker", "sample"], format_func=lambda p: "Laser tracker (this design)" if p == "tracker" else "Sample-run noise (comparison)")
if up and st.button("Run simulation"):
    work = tempfile.mkdtemp()
    stl = os.path.join(work, "input.stl")
    open(stl, "wb").write(up.getbuffer())
    with st.spinner("Planning and scanning... a 200k-sample run takes about 5 minutes"):
        r = subprocess.run([sys.executable, "-I", os.path.join(HERE, "sim", "run_sim.py"), "--mesh", stl, "--out", work,
                            "--samples", str(samples), "--pose", pose, "--tag", "web", "--ply_points", "2000000"],
                           capture_output=True, text=True)
    if r.returncode != 0:
        st.error("The simulation failed."); st.code(r.stderr[-3000:]); st.stop()
    subprocess.run([sys.executable, "-I", os.path.join(HERE, "sim", "report.py"), "--tag", "web", "--out", work], check=False)
    res = json.load(open(os.path.join(work, "results_web.json")))
    c1, c2, c3 = st.columns(3)
    c1.metric("Within 3 mm", f"{res['coverage_3mm']*100:.1f}%")
    c2.metric("Within 100 mm", f"{res['coverage_100mm']*100:.1f}%")
    c3.metric("Scan time (crane and robots in parallel)", f"{res['total_time_h']:.1f} h")
    st.image(os.path.join(work, "coverage_views.png"))
    st.image(os.path.join(work, "region_coverage.png"))
    st.dataframe([{"region": k, "area m2": round(v["area_m2"], 1), "3 mm %": round(v["cov3"]*100, 1), "100 mm %": round(v["cov100"]*100, 1)}
                  for k, v in res["regions"].items()])
    st.download_button("Download point cloud (PLY)", open(os.path.join(work, "scan_web.ply"), "rb"), file_name="scan.ply")
    st.download_button("Download results (JSON)", json.dumps(res, indent=1), file_name="results.json")
