# Adaptive Cruise Control (ACC): PID vs MPC — Stability & Response

This repo provides a clean, reproducible simulation that compares **PID** and **MPC** controllers for Adaptive Cruise Control (ACC).  
It includes a longitudinal vehicle model, realistic lead-vehicle scenarios, metrics (settling time, overshoot, RMS error, control effort), and publication-quality plots.

## Quickstart

```bash
python -m venv .venv
source .venv/bin/activate  # Windows: .venv\Scripts\activate
pip install -r requirements.txt
python main.py
```

Outputs are saved under `outputs/`:
- `velocities_*` — lead vs ego velocity
- `spacing_*` — actual gap vs desired gap
- `control_*` — acceleration command
- `metrics_*.json` — numeric metrics for PID and MPC

## Structure

```
acc-pid-mpc-comparison/
├─ acc/
│  ├─ controllers/
│  │  ├─ pid.py
│  │  └─ mpc.py
│  ├─ models/
│  │  └─ vehicle.py
│  ├─ sim/
│  │  ├─ scenarios.py
│  │  └─ simulate.py
│  └─ utils/
│     ├─ metrics.py
│     └─ plotting.py
├─ tests/
│  └─ test_shapes.py
├─ main.py
├─ requirements.txt
├─ LICENSE
└─ README.md
```

## Notes

- **Model**: discrete-time point-mass, `x=[p, v]`, control `u` (acceleration).
- **Spacing policy**: desired gap `s_des = s0 + T * v_ego`.
- **PID**: anti-windup + derivative on measurement.
- **MPC**: quadratic cost on spacing error, velocity tracking, and input change; soft safety constraint.

License: MIT
