import numpy as np

def lead_profile_cut_in_brake(T=40.0, dt=0.1, v0=30.0, v_min=10.0, decel=-3.0, hold_t=10.0):
    """Lead car brakes from v0 to v_min, then holds, then recovers."""
    t = np.arange(0.0, T + 1e-9, dt)
    v = np.full_like(t, v0, dtype=float)
    for i, ti in enumerate(t):
        if ti <= 5.0:
            v[i] = max(v0 + decel * ti, v_min)
        else:
            v[i] = v_min
    for i, ti in enumerate(t):
        if ti > 5.0 + hold_t:
            v[i] = min(v_min + 1.0 * (ti - (5.0 + hold_t)), v0)
    p = np.cumsum(v * dt)
    return t, p, v

def lead_profile_stop_and_go(T=60.0, dt=0.1, v_low=0.0, v_high=20.0, period=20.0):
    """Lead car oscillates speed sinusoidally between v_low and v_high."""
    t = np.arange(0.0, T + 1e-9, dt)
    v = (v_high - v_low) * 0.5 * (1.0 + np.sin(2.0 * np.pi * t / period - np.pi/2.0)) + v_low
    p = np.cumsum(v * dt)
    return t, p, v
