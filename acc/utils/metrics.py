import numpy as np

def settling_time(t, e, tol=1.0):
    within = np.abs(e) <= tol
    for i in range(len(t)):
        if within[i] and np.all(within[i:]):
            return float(t[i])
    return float(t[-1])

def percent_overshoot(e):
    peak = np.max(np.maximum(e, 0.0))
    denom = 1.0
    if denom == 0:
        return 0.0
    return float(100.0 * peak / denom)

def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))

def summarize_metrics(sim):
    t = sim["t"]
    e = sim["e"]
    v_err = sim["v_lead"] - sim["v_ego"]
    u = sim["u"]
    return {
        "settling_time_e<=1m": settling_time(t, e, tol=1.0),
        "rms_spacing_error_m": rms(e),
        "rms_velocity_error_mps": rms(v_err),
        "mean_abs_accel_mps2": float(np.mean(np.abs(u))),
        "max_accel_mps2": float(np.max(u)),
        "min_accel_mps2": float(np.min(u)),
        "percent_overshoot_space": percent_overshoot(e),
    }
