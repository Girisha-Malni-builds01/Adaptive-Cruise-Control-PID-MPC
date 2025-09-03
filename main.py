import os, json
import numpy as np

from acc.controllers.pid import PID
from acc.controllers.mpc import ACC_MPC
from acc.models.vehicle import EgoVehicle
from acc.sim.scenarios import lead_profile_cut_in_brake, lead_profile_stop_and_go
from acc.sim.simulate import run_sim
from acc.utils.metrics import summarize_metrics
from acc.utils.plotting import save_timeplot

def ensure_dir(p):
    if not os.path.exists(p):
        os.makedirs(p)

def run_case(scenario_name="cut_in_brake"):
    cfg = dict(
        dt=0.1,
        v0=20.0,
        v_min=0.0,
        v_max=55.0,
        a_min=-6.0,
        a_max=3.0,
        s0=5.0,
        Tgap=1.5,
        v_free=30.0
    )

    if scenario_name == "cut_in_brake":
        t, p_lead, v_lead = lead_profile_cut_in_brake(T=40.0, dt=cfg["dt"], v0=30.0, v_min=10.0)
    elif scenario_name == "stop_and_go":
        t, p_lead, v_lead = lead_profile_stop_and_go(T=60.0, dt=cfg["dt"], v_low=0.0, v_high=20.0, period=20.0)
    else:
        raise ValueError("Unknown scenario")

    pid = PID(Kp=0.35, Ki=0.12, Kd=0.18, dt=cfg["dt"], u_min=cfg["a_min"], u_max=cfg["a_max"])

    model = EgoVehicle(dt=cfg["dt"])
    mpc = ACC_MPC(A=model.A, B=model.B, dt=cfg["dt"], N=25, s0=cfg["s0"], T=cfg["Tgap"],
                  q_e=6.0, q_v=0.2, r_du=0.15,
                  u_min=cfg["a_min"], u_max=cfg["a_max"],
                  v_min=cfg["v_min"], v_max=cfg["v_max"],
                  slack_weight=300.0)

    sim_pid = run_sim(pid, t, p_lead, v_lead, cfg)
    sim_mpc = run_sim(mpc, t, p_lead, v_lead, cfg)

    metrics = {
        "scenario": scenario_name,
        "pid": summarize_metrics(sim_pid),
        "mpc": summarize_metrics(sim_mpc),
    }

    ensure_dir("outputs")

    save_timeplot(t, [v_lead, sim_pid["v_ego"], sim_mpc["v_ego"]],
                  ["Lead", "Ego (PID)", "Ego (MPC)"],
                  "Velocity [m/s]",
                  f"Velocities — {scenario_name}",
                  os.path.join("outputs", f"velocities_{scenario_name}.png"))

    save_timeplot(t, [sim_pid["s_gap"], sim_pid["s_des"]],
                  ["Actual gap (PID)", "Desired gap"],
                  "Gap [m]",
                  f"Spacing — PID — {scenario_name}",
                  os.path.join("outputs", f"spacing_pid_{scenario_name}.png"))

    save_timeplot(t, [sim_mpc["s_gap"], sim_mpc["s_des"]],
                  ["Actual gap (MPC)", "Desired gap"],
                  "Gap [m]",
                  f"Spacing — MPC — {scenario_name}",
                  os.path.join("outputs", f"spacing_mpc_{scenario_name}.png"))

    save_timeplot(t, [sim_pid["u"], sim_mpc["u"]],
                  ["Accel (PID)", "Accel (MPC)"],
                  "Acceleration [m/s^2]",
                  f"Control — {scenario_name}",
                  os.path.join("outputs", f"control_{scenario_name}.png"))

    with open(os.path.join("outputs", f"metrics_{scenario_name}.json"), "w") as f:
        json.dump(metrics, f, indent=2)

    return metrics

if __name__ == "__main__":
    all_metrics = {}
    for scenario in ["cut_in_brake", "stop_and_go"]:
        m = run_case(scenario)
        all_metrics[scenario] = m
    with open(os.path.join("outputs", f"metrics_all.json"), "w") as f:
        json.dump(all_metrics, f, indent=2)
    print(json.dumps(all_metrics, indent=2))
