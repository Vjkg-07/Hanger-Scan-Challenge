"""Geometry helpers: load the aircraft mesh, sample evaluation points, label regions."""
import numpy as np, trimesh

REGIONS = ["fuselage_upper","fuselage_lower","wing_left_upper","wing_left_lower",
           "wing_right_upper","wing_right_lower","htail_upper","htail_lower","fin",
           "nacelle_left","nacelle_right","pylons","nose_gear","main_gear"]

def load_mesh(path):
    m = trimesh.load(path, force='mesh')
    return m

def sample_surface(m, n, seed=0):
    rng = np.random.default_rng(seed)
    pts, fid = trimesh.sample.sample_surface(m, n, seed=seed)
    nrm = m.face_normals[fid]
    return pts.astype(np.float64), nrm, fid

def label_regions(p, n):
    """Heuristic region labels from position and normal (x nose-forward, y left, z up)."""
    x, y, z = p[:,0], p[:,1], p[:,2]
    ay = np.abs(y)
    lab = np.full(len(p), -1)
    R = {r:i for i,r in enumerate(REGIONS)}
    # main gear: low, near centreline, mid-fuselage
    gear = (z < 1.85) & (ay < 6.0) & (x > -6) & (x < 6)
    nose_gear = (z < 1.85) & (ay < 1.5) & (x > 15)
    # nacelles: around axis y=+-10, z~2.7
    r_nac = np.sqrt((ay - 10.0)**2 + (z - 2.7)**2)
    nac_box = (x > 0.5) & (x < 13.5) & (ay > 6.5) & (ay < 13.5)
    nacelle = nac_box & (r_nac < 2.05) & ~gear
    pylon = nac_box & ~nacelle & (r_nac < 3.3) & (z > 3.6) & (np.abs(n[:,2]) < 0.55)
    fin = (x < -20) & (ay < 1.0) & (z > 7.4) & (np.abs(n[:,1]) > 0.6)
    htail = (x < -24) & (ay > 1.8) & (z > 4.0) & ~fin
    fus = (ay <= 3.35) & ~gear & ~nose_gear & ~fin & ~htail
    wing = ~(gear|nose_gear|nacelle|pylon|fin|htail|fus)
    up = n[:,2] >= 0
    lab[fus & up] = R["fuselage_upper"]; lab[fus & ~up] = R["fuselage_lower"]
    lab[wing & (y>0) & up] = R["wing_left_upper"]; lab[wing & (y>0) & ~up] = R["wing_left_lower"]
    lab[wing & (y<0) & up] = R["wing_right_upper"]; lab[wing & (y<0) & ~up] = R["wing_right_lower"]
    lab[htail & up] = R["htail_upper"]; lab[htail & ~up] = R["htail_lower"]
    lab[fin] = R["fin"]
    lab[nacelle & (y>0)] = R["nacelle_left"]; lab[nacelle & (y<0)] = R["nacelle_right"]
    lab[pylon] = R["pylons"]; lab[nose_gear] = R["nose_gear"]; lab[gear] = R["main_gear"]
    return lab
