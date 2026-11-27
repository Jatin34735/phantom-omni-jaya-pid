# phantom-omni-jaya-pid
# Phantom Omni: JAYA-Optimized PID Control

MATLAB code and saved results for the paper:

> J. Kardam, S. Lakshmi, J. J. Rath, and S. Purwar, "Constrained Multi-Objective Control of a 3-DOF Manipulator: Joint and Task Space Tracking via JAYA Optimization," *2026 IEEE 6th International Conference on Sustainable Energy and Future Electric Transportation (SEFET)*, Nagpur, India, 2026.
> DOI: [10.1109/SEFET69291.2026.11687721](https://doi.org/10.1109/SEFET69291.2026.11687721)

## Overview

- Nonlinear Euler–Lagrange model of the 3-DOF Phantom Omni (inertia, Coriolis/centrifugal and gravity terms)
- Decentralized PID control with no feedback linearization or model compensation in the controller
- PID gains tuned with the JAYA algorithm by minimizing a composite cost made of joint-space IAE, Cartesian error and control effort
- Robustness tested under sensor noise (σ = 0.002 rad, 0.01 rad/s) and a sinusoidal disturbance torque [0.1 0.1 0.05]·sin(2πt) Nm
- 4 s pick-and-place trajectory through 8 Cartesian waypoints (cubic spline in joint space)

## Files

| File | Purpose |
|---|---|
| `phantom_omni_eom_generation.m` | Derives M(q), C(q, q̇), G(q) and saves `phantom_omni_dynamics.mat` |
| `robot_dynamics.m` | Evaluates the saved dynamics |
| `fk_phantom_omni.m`, `ik_phantom_omni.m` | Forward and inverse kinematics |
| `phantom_omni_step3_trajectory.m` | Generates `spline_trajectory.mat` |
| `simulate_noise_only_ode45.m`, `closed_loop_noise.m` | Measurement-noise simulation (ODE45) |
| `simulate_disturbance_only_ode45.m`, `closed_loop_disturbance.m` | Disturbance-torque simulation (ODE45) |
| `pid_results_phantom_omni.mat` | Nominal PID result and PID gains |
| `jaya_results_omni.mat` | Nominal JAYA-PID result |
| `jaya_results_ode45.mat` | JAYA-PID gains used in the noise and disturbance runs |
| `disturbance_only_*_ode45.mat` | Saved disturbance results |

## How to run

Run everything in MATLAB from the repository folder. `phantom_omni_dynamics.mat` and `spline_trajectory.mat` are already included, so steps 1 and 2 are optional.

```matlab
phantom_omni_eom_generation        % 1. dynamics model (optional)
phantom_omni_step3_trajectory      % 2. reference trajectory (optional)

simulate_disturbance_only_ode45('PID')
simulate_disturbance_only_ode45('JAYA')
simulate_noise_only_ode45('PID')     % output files are large (~80–270 MB)
simulate_noise_only_ode45('JAYA')
```

The noise is random and has no fixed seed, so noise results vary slightly between runs.

## Controller gains

| Controller | Kp | Ki | Kd | Used in |
|---|---|---|---|---|
| PID | 15 | 2 | 0 | All tables |
| JAYA-PID | 40 | 5 | 0.3507 | Table II (nominal) |
| JAYA-PID | 40 | 5 | 10 | Tables III and IV (noise, disturbance) |

## Results (from the saved files)

**Nominal tracking (Table II)**

| Controller | Joint | RMSE (rad) | MAE (rad) | ISE | ITAE |
|---|---|---|---|---|---|
| PID | 1 | 1.56e-3 | 1.37e-3 | 9.7e-6 | 1.16e-2 |
| PID | 2 | 4.93e-3 | 4.01e-3 | 9.7e-5 | 3.13e-2 |
| PID | 3 | 2.58e-3 | 2.09e-3 | 2.7e-5 | 1.82e-2 |
| JAYA-PID | 1 | 3.98e-4 | 3.62e-4 | 6.3e-7 | 2.56e-3 |
| JAYA-PID | 2 | 1.19e-3 | 1.14e-3 | 5.7e-6 | 8.01e-3 |
| JAYA-PID | 3 | 8.95e-4 | 7.03e-4 | 3.2e-6 | 7.82e-3 |

**Measurement noise (Table III)**

| Controller | Joint | RMSE (rad) | MAE (rad) | ISE | IAE |
|---|---|---|---|---|---|
| PID | 1 | 1.28e-3 | 1.09e-3 | 6.6e-6 | 4.37e-3 |
| PID | 2 | 4.95e-3 | 4.00e-3 | 9.8e-5 | 1.60e-2 |
| PID | 3 | 3.23e-3 | 2.65e-3 | 4.2e-5 | 1.06e-2 |
| JAYA-PID | 1 | 6.88e-6 | 5.53e-6 | 1.9e-10 | 2.21e-5 |
| JAYA-PID | 2 | 1.29e-3 | 1.24e-3 | 6.6e-6 | 4.94e-3 |
| JAYA-PID | 3 | 6.24e-4 | 5.98e-4 | 1.6e-6 | 2.39e-3 |

**External disturbance torque (Table IV)**

| Controller | Joint | RMSE (rad) | MAE (rad) | ISE | IAE |
|---|---|---|---|---|---|
| PID | 1 | 5.02e-3 | 4.39e-3 | 1.0e-4 | 1.76e-2 |
| PID | 2 | 6.87e-3 | 5.62e-3 | 1.9e-4 | 2.25e-2 |
| PID | 3 | 3.35e-3 | 2.74e-3 | 4.5e-5 | 1.10e-2 |
| JAYA-PID | 1 | 9.79e-4 | 8.74e-4 | 3.8e-6 | 3.50e-3 |
| JAYA-PID | 2 | 1.59e-3 | 1.25e-3 | 1.0e-5 | 5.02e-3 |
| JAYA-PID | 3 | 7.95e-4 | 6.45e-4 | 2.5e-6 | 2.58e-3 |

Metrics are computed on the 2 ms reference grid over T = 4 s (ODE45 results are interpolated onto it). ISE = ∫e²dt, IAE = ∫|e|dt, ITAE = ∫t·|e|dt.

### Notes on the published tables

- In Table II of the paper, the last column is labelled IAE but contains ITAE. The values match the ITAE column above.
- Some ISE entries in the paper differ from the saved results. The correct values are: Table II JAYA-PID joints 1 and 3: 6.3e-7 and 3.2e-6 (paper: 1e-8). Table III JAYA-PID joint 1: 1.9e-10 (paper: 1e-8). Table IV JAYA-PID joint 3: 2.5e-6 (paper: 3.0e-3).

## Citation

```bibtex
@inproceedings{kardam2026jaya,
  author    = {Kardam, Jatin and Lakshmi, Shubh and Rath, Jagat Jyoti and Purwar, Shubhi},
  title     = {Constrained Multi-Objective Control of a 3-DOF Manipulator: Joint and Task Space Tracking via JAYA Optimization},
  booktitle = {2026 IEEE 6th International Conference on Sustainable Energy and Future Electric Transportation (SEFET)},
  address   = {Nagpur, India},
  year      = {2026},
  doi       = {10.1109/SEFET69291.2026.11687721}
}
```

## License

MIT. See [LICENSE](LICENSE).
