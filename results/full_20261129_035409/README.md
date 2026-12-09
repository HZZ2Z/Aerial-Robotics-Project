# Quadrotor simulation results

Batch `full_20261129_035409` used MATLAB R2025b, fixed-step RK4 at 1 ms and development seed 1729. The 62 s mission includes take-off, two figure-eight laps and landing.

[Full metrics and configuration](metrics.json) · [3D mission animation](mission_anim.mp4) · [IEEE report](https://github.com/HZZ2Z/Aerial-Robotics-Project/blob/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/main.pdf)

## Core cases

All 10 cases met the thrust, torque and 0.61 rad tilt limits. The highest applied thrust was 20.20 N and the highest tilt was 23.5°. Each CSV contains 5 Hz samples for plotting. The metrics below use the full simulation resolution.

| Feedback | Condition | RMS error (m) | Peak error (m) | Peak tilt (°) | Normalized RMS effort | Time series |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| Ideal | Still air | 0.018 | 0.042 | 4.3 | 0.090 | [CSV](core_traces/ideal_nominal.csv) |
| Ideal | Mean wind and gusts | 0.102 | 0.260 | 8.4 | 0.106 | [CSV](core_traces/ideal_wind.csv) |
| Ideal | Wind and RTK degradation (30–35 s) | 0.102 | 0.260 | 8.4 | 0.106 | [CSV](core_traces/ideal_rtk_lost.csv) |
| Ideal | Wind, +20% mass, +20% inertia, 20 ms delay | 0.108 | 0.398 | 7.5 | 0.407 | [CSV](core_traces/ideal_uncert_Jplus.csv) |
| Ideal | Wind, +20% mass, −20% inertia, 20 ms delay | 0.107 | 0.398 | 7.4 | 0.398 | [CSV](core_traces/ideal_uncert_Jminus.csv) |
| Estimated | Still air | 0.026 | 0.067 | 6.3 | 0.153 | [CSV](core_traces/est_nominal.csv) |
| Estimated | Mean wind and gusts | 0.119 | 0.301 | 10.9 | 0.166 | [CSV](core_traces/est_wind.csv) |
| Estimated | Wind and RTK degradation (30–35 s) | 0.165 | 0.700 | 23.5 | 0.242 | [CSV](core_traces/est_rtk_lost.csv) |
| Estimated | Wind, +20% mass, +20% inertia, 20 ms delay | 0.140 | 0.561 | 11.1 | 0.445 | [CSV](core_traces/est_uncert_Jplus.csv) |
| Estimated | Wind, +20% mass, −20% inertia, 20 ms delay | 0.139 | 0.561 | 10.5 | 0.446 | [CSV](core_traces/est_uncert_Jminus.csv) |

CSV position columns use north, east and down coordinates. GNSS statuses are `1` for an RTK fix and `0` for degraded GNSS. The torque columns are applied body-axis torques.

![Reference, true and estimated trajectory with mean wind and gusts](https://raw.githubusercontent.com/HZZ2Z/Aerial-Robotics-Project/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/figs/traj3d.png)

![Tracking and estimation errors around the RTK degradation interval](https://raw.githubusercontent.com/HZZ2Z/Aerial-Robotics-Project/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/figs/rtk_outage.png)

## Controller and estimator comparisons

| Experiment | Result | Figure |
| --- | --- | --- |
| LQR weight, ideal feedback in wind | ρ=0.1 gives 0.078 m, ρ=1 gives 0.083 m, ρ=10 gives 0.102 m RMS tracking error | [Flight metrics](https://github.com/HZZ2Z/Aerial-Robotics-Project/blob/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/figs/rho.png) · [Step responses](https://github.com/HZZ2Z/Aerial-Robotics-Project/blob/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/figs/lqr.png) |
| Integral action | Constant-wind hover offset 0.0000 m with integration and 0.1128 m without | [Hover comparison](https://github.com/HZZ2Z/Aerial-Robotics-Project/blob/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/figs/hover_int.png) |
| Exact Euler mapping and small-angle approximation | 0.066 and 0.065 m RMS on the dedicated maneuver | [Euler mapping](https://github.com/HZZ2Z/Aerial-Robotics-Project/blob/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/figs/qcompare.png) |
| Disturbance feedforward | 0.114 m RMS with feedforward and 0.119 m without | [Feedforward comparison](https://github.com/HZZ2Z/Aerial-Robotics-Project/blob/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/figs/ff.png) |
| Complete GNSS loss | Position-estimation drift at the end of loss was 0.15 m for 1 s and 1.81 m for 5 s. The 5 s bonus trial reached 43.4° peak tilt. | [GNSS loss](https://github.com/HZZ2Z/Aerial-Robotics-Project/blob/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/figs/nofix.png) |
| Time step | Wind RMS was 0.119 m at 1 ms and 0.119 m at 0.5 ms | [Step-size comparison](https://github.com/HZZ2Z/Aerial-Robotics-Project/blob/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/figs/dt.png) |
| Five held-out seeds | RMS ranges were 0.107–0.127 m in wind and 0.137–0.194 m with RTK degradation | [Holdout results](https://github.com/HZZ2Z/Aerial-Robotics-Project/blob/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/figs/holdout.png) |

Additional signals are plotted in the [mission overview](https://github.com/HZZ2Z/Aerial-Robotics-Project/blob/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/figs/mission_wind.png), [tracking error](https://github.com/HZZ2Z/Aerial-Robotics-Project/blob/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/figs/pos_err.png), [attitude](https://github.com/HZZ2Z/Aerial-Robotics-Project/blob/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/figs/attitude.png), [applied inputs](https://github.com/HZZ2Z/Aerial-Robotics-Project/blob/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/figs/commands.png), [wind](https://github.com/HZZ2Z/Aerial-Robotics-Project/blob/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/figs/wind.png), [disturbance estimate](https://github.com/HZZ2Z/Aerial-Robotics-Project/blob/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/figs/dhat.png) and [estimation error](https://github.com/HZZ2Z/Aerial-Robotics-Project/blob/acaac8eb56ade4bc95d915341abf2ec205bee6db/report/figs/est_err.png).

### Coupled hover stability

Largest real part of the 31-state closed-loop poles over headings 0°, 90° and 180°, with zero input delay.

| True mass scale | True drag scale | RTK (1/s) | Degraded GNSS (1/s) |
| ---: | ---: | ---: | ---: |
| 1.00 | 1.00 | -0.582 | -0.526 |
| 1.00 | 0.80 | -0.585 | -0.535 |
| 1.00 | 1.20 | -0.579 | -0.493 |
| 1.20 | 1.00 | -0.592 | -0.454 |
| 1.20 | 0.80 | -0.595 | -0.456 |
| 1.20 | 1.20 | -0.588 | -0.446 |

### Kalman process-noise sensitivity

The paired runs reuse wind and sensor seeds. The flight configuration uses `qa = 0.5` and `qd = 0.3`.

| qa | qd | Wind tracking RMS (m) | Wind disturbance-estimate RMS (m/s²) | Degraded tracking RMS (m) | Degraded tracking peak (m) | Degraded peak tilt (°) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.5 | 0.3 | 0.119 | 0.304 | 0.165 | 0.700 | 23.5 |
| 0.25 | 0.3 | 0.121 | 0.265 | 0.162 | 0.650 | 20.7 |
| 1 | 0.3 | 0.116 | 0.355 | 0.190 | 0.807 | 30.4 |
| 0.5 | 0.15 | 0.122 | 0.354 | 0.163 | 0.689 | 21.9 |
| 0.5 | 0.6 | 0.115 | 0.292 | 0.172 | 0.786 | 26.5 |

## Reproduce the data

With the MATLAB toolboxes and instructor template listed in the [project README](https://github.com/HZZ2Z/Aerial-Robotics-Project/blob/acaac8eb56ade4bc95d915341abf2ec205bee6db/README.md), run `main('full')` from the repository root. Each invocation creates a new batch folder. It writes solver-resolution data in `batch.mat`, `scenarios.mat` and the per-run `run.mat` files, plus the JSON, 5 Hz CSV traces, animation, and report inputs.
