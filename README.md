# Trajectory tracking for a quadrotor in wind

Wang Zihe (mc63588) and Sun Shihao (mc65245) · EMEN7103, 2026

A MATLAB/Simulink implementation of a 62-second inspection flight with take-off, two figure-eight laps and landing. A 16-state integral LQR uses four limited actuator-input integrators and exact Euler-angle torque mapping. A nine-state Kalman filter uses RTK GNSS and measured attitude, with separate gains for normal and degraded GNSS.

![Animated 3D simulation of the quadrotor flying its figure-eight mission in wind](results/full_20261209_192600/mission_anim.gif)

[Simulation results and all figures](results/full_20261209_192600/README.md) | [IEEE report](report/main.pdf) | [3D animation (MP4)](results/full_20261209_192600/mission_anim.mp4) | [Experiment metrics](results/full_20261209_192600/metrics.json)

## Results

| Estimated feedback | 3D tracking RMS | Peak error |
| --- | ---: | ---: |
| Nominal | 0.054 m | 0.099 m |
| Wind and gusts | 0.114 m | 0.224 m |
| Five seconds of RTK degradation | 0.138 m | 0.418 m |

All 10 required cases met the thrust, torque and 0.61 rad tilt limits. The largest tilt was 21.6°. In the bonus test with five seconds of complete GNSS loss, the peak was 38.3°.

## Run locally

Use MATLAB R2025b, Simulink, Stateflow and Control System Toolbox. Place quad_arch.slx, mission_reference.m and euler_R.m from the updated 27 November student kit in simulink/student_kit/. Open the repository folder in MATLAB and run:

    main('quick')   % Design checks and two representative cases
    main('full')    % Validated tuning, report figures, and the animation
    main('full',[]) % Revised course-reference baseline
    addpath('matlab/experiments');
    compare_rtk_altitude   % Paired optimization and independent validation

The current code uses the revised course controller and the kit's 2.5 ms fixed step. The report, animation and results above come from the same run (`full_20261209_192600`). The comparison command saves its decision, per-seed metrics and plots in a new folder under `results/`. A selected configuration can be replayed with `main('full',[qa qd rho altitudeScale])` using the `selected` row in its `summary.json`.

The simulation builds the completed model at simulink/quad_arch.slx. Each invocation writes to a new folder under `results/`. A full run saves the machine-readable metrics, 5 Hz CSV previews for all core cases, solver-resolution MAT files and the animation. Compile report/main.tex after a full run to rebuild the paper.

## Simulink wiring

The [top-level model](docs/simulink/top.png) shows the controller command passing through the actuator delay to the plant. The Kalman filter takes commanded thrust before that delay. The [controller diagram](docs/simulink/controller.png) shows the four limited integrators between the D law and the thrust and torque laws.

## Read the code

| File | Responsibility |
| --- | --- |
| [main.m](main.m) | Design, model and core cases, supplementary experiments, report outputs |
| [matlab/params.m](matlab/params.m) | Vehicle, sensor, controller and filter parameters |
| [matlab/course_d_law.m](matlab/course_d_law.m) | Velocity-form controller and input-integrator rates |
| [matlab/course_filter.m](matlab/course_filter.m) | Nine-state observer and GNSS mode switching |
| [matlab/experiments/run_scenarios.m](matlab/experiments/run_scenarios.m) | Shared matrix of core cases |
| [matlab/experiments/run_experiments.m](matlab/experiments/run_experiments.m) | Controller comparisons, bonus trials and repeatability checks |

The earlier 15-state showcase is available at [commit 89825ee](https://github.com/HZZ2Z/Aerial-Robotics-Project/tree/89825ee9e7347e0724117587b56935179aafd386).
