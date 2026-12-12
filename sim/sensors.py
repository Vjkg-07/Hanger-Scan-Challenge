"""Sensor geometry models from data sheets (LMI Gocator 2490, Zivid 2+ LR110)."""
import numpy as np

class Gocator2490:
    name = "LMI Gocator 2490 (line profiler)"
    clearance = 0.350          # m
    mrange = 1.525             # m
    fov_near, fov_far = 0.390, 2.000
    rate_hz = 370.0            # full field of view
    max_incidence_deg = 70.0
    # error budget (1 sigma, m)
    sig_point = 0.00030        # linearity +-0.04% of 1.525 m ~ +-0.6 mm treated as 2 sigma
    @classmethod
    def width_at(cls, r):
        return cls.fov_near + (r - cls.clearance) * (cls.fov_far - cls.fov_near) / cls.mrange

class ZividLR110:
    name = "Zivid 2+ LR110 (structured light)"
    r_min, r_max = 0.70, 1.70  # m full working range
    focus = 1.10
    half_angle_deg = 21.0      # conservative cone (FOV 1090 x 850 mm at 1100 mm)
    max_incidence_deg = 70.0
    sig_point = 0.00026        # point precision 260 um 1 sigma
    trueness_rel = 0.0035      # dimension trueness < 0.35% (treated as 2 sigma scale error)
    capture_s = 0.8
