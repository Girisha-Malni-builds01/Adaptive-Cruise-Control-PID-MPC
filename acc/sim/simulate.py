import numpy as np
from acc.models.vehicle import EgoVehicle

def spacing_policy(v_ego, s0=5.0, T=1.5):
    return s0 + T * v_ego

def run_sim(controller, t, p_lead, v_lead, cfg):
    dt = cfg["dt"]
    s0 = cfg["s0"]
    Tgap = cfg["Tgap"]
    v_free = cfg["v_free"]
    a_min = cfg["a_min"]
    a_max = cfg["a_max"]

    ego = EgoVehicle(dt=dt, v_min=cfg["v_min"], v_max=cfg["v_max"], a_min=a_min, a_max=a_max)
    ego.reset(p0=0.0, v0=cfg["v0"])

    n = len(t)
    p_ego = np.zeros(n)
    v_ego = np.zeros(n)
    u_cmd = np.zeros(n)
    e_space = np.zeros(n)
    s_gap = np.zeros(n)
    s_des = np.zeros(n)

    for k in range(n):
        p_ego[k] = ego.position
        v_ego[k] = ego.velocity
        s_gap[k] = (p_lead[k] - p_ego[k])
        s_des[k] = spacing_policy(v_ego[k], s0=s0, T=Tgap)
        e_space[k] = s_gap[k] - s_des[k]

        if hasattr(controller, "solve"):
            H = getattr(controller, "N", 20)
            idx_end = min(k + H, n - 1)
            p_h = np.concatenate([p_lead[k:idx_end+1], np.full(H - (idx_end - k), p_lead[idx_end])])
            v_h = np.concatenate([v_lead[k:idx_end+1], np.full(H - (idx_end - k), v_lead[idx_end])])
            v_ref = np.full(H, v_free)
            x0 = np.array([p_ego[k], v_ego[k]])
            u = controller.solve(x0, p_h, v_h, v_ref)
        else:
            u = controller(e_space[k], e_space[k])
        x, u_applied = ego.step(u)
        u_cmd[k] = u_applied

    return {
        "t": t,
        "p_lead": p_lead, "v_lead": v_lead,
        "p_ego": p_ego, "v_ego": v_ego,
        "u": u_cmd, "e": e_space,
        "s_gap": s_gap, "s_des": s_des,
    }
