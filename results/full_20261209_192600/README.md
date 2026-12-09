# Final simulation results

Batch `full_20261209_192600` used MATLAB R2025b, fixed-step RK4 at 2.5 ms and seed 1729. The metrics use the full simulation resolution. Each linked CSV contains a 5 Hz preview.

[Report](../../report/main.pdf) · [Figures](../../report/figs/) · [Metrics and configuration](metrics.json) · [Mission animation](mission_anim.mp4)

| Feedback | Flight condition | Position RMS (m) | Peak error (m) | Peak tilt (°) | Trace |
| --- | --- | ---: | ---: | ---: | --- |
| Ideal | Still air | 0.040 | 0.089 | 4.8 | [CSV](core_traces/ideal_nominal.csv) |
| Ideal | Mean wind and gusts | 0.058 | 0.132 | 7.9 | [CSV](core_traces/ideal_wind.csv) |
| Ideal | Wind and degraded GNSS, 30–35 s | 0.058 | 0.132 | 7.9 | [CSV](core_traces/ideal_rtk_lost.csv) |
| Ideal | Wind, +20% mass and inertia, 20 ms delay | 0.053 | 0.118 | 7.0 | [CSV](core_traces/ideal_uncert_Jplus.csv) |
| Ideal | Wind, +20% mass, −20% inertia, 20 ms delay | 0.055 | 0.120 | 8.2 | [CSV](core_traces/ideal_uncert_Jminus.csv) |
| Estimated | Still air | 0.054 | 0.099 | 6.6 | [CSV](core_traces/est_nominal.csv) |
| Estimated | Mean wind and gusts | 0.114 | 0.224 | 9.9 | [CSV](core_traces/est_wind.csv) |
| Estimated | Wind and degraded GNSS, 30–35 s | 0.138 | 0.418 | 21.6 | [CSV](core_traces/est_rtk_lost.csv) |
| Estimated | Wind, +20% mass and inertia, 20 ms delay | 0.165 | 0.652 | 9.2 | [CSV](core_traces/est_uncert_Jplus.csv) |
| Estimated | Wind, +20% mass, −20% inertia, 20 ms delay | 0.176 | 0.651 | 10.1 | [CSV](core_traces/est_uncert_Jminus.csv) |

All ten core cases stayed within the 0.61 rad tilt limit. The separate complete-GNSS-outage bonus trials reached a maximum tilt of 38.3°. See the [outage and recovery figure](../../report/figs/nofix.png) for the one- and five-second cases.
