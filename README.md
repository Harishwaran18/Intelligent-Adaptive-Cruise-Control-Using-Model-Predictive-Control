# Intelligent Adaptive Cruise Control using Model Predictive Control

A complete, validated ACC system built around a constrained MPC, written in
MATLAB/Octave, wrapped in a generated Simulink model, and ported to C++ for
real-time evaluation.

[![MATLAB & Octave](https://img.shields.io/badge/MATLAB-Octave-blue)](#quick-start)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-green)](#c-reference-port)
[![License: Apache 2.0](https://img.shields.io/badge/License-Apache%202.0-lightgrey)](LICENSE)

```
        lead vehicle                    radar (noisy, delayed, quantised)
             |                                     |
             v                                     v
     +---------------+                  +----------------------+
     |  scenario /   |  true gap, vrel  |  sensor model        |
     |  traffic      |----------------->|  + Kalman estimator  |
     +---------------+                  +----------+-----------+
                                                   | gap, vrel, a_lead
                                                   v
     +-----------------------------------------------------------+
     |  supervisor (CRUISE / FOLLOW / EMERGENCY / STANDSTILL)     |
     |  safety envelope (TTC, required deceleration)              |
     |  MPC: 60-variable QP, warm-started ADMM, 100 ms period     |
     +------------------------------+----------------------------+
                                    | acceleration request
                                    v
     +-----------------------------------------------------------+
     |  ego vehicle: nonlinear longitudinal model                 |
     |  drag, rolling resistance, rate-limited drive/brake paths  |
     +-----------------------------------------------------------+
```

## What this repository contains

| Area | What is implemented |
|------|---------------------|
| MPC | Condensed 20-step QP over `[acceleration, gap slack, speed slack]`, acceleration / jerk / time-headway / non-negative-speed constraints, terminal weight from a discrete algebraic Riccati equation |
| QP solver | Warm-started ADMM with a fixed Cholesky factorisation of `H + rho A'A`, OSQP-style bound projection and over-relaxation |
| Estimation | 3-state Kalman filter (`gap`, `vrel`, `a_lead`) with transport-delay-compensated measurement model and cut-in re-acquisition |
| Safety | TTC warning / emergency thresholds, closed-form required-deceleration envelope, output jerk limiter |
| Supervision | Four-mode state machine with dwell timers and emergency latch |
| Plant | Nonlinear longitudinal dynamics, separate drive and brake actuator paths |
| Scenarios | 7 traffic scenarios including emergency lead braking, cut-in, stop-and-go and a sensor-noise stress case |
| Simulink | `build/build_acc_model.m` generates a block model whose S-functions call the same library code |
| C++ | Header-only real-time port with a golden-trajectory parity test |
| Tests | 6 MATLAB/Octave test groups (QP, MPC, KF, safety, plant, closed loop) and a C++ parity test |

## Validation results

Produced by `scripts/run_validation.m` on Octave 9.4, sensor noise enabled.

| scenario | min gap [m] | min TTC [s] | speed RMSE [m/s] | gap error [m] | tail speed std [m/s] | peak jerk [m/s³] | mean QP iters | result |
|---|---|---|---|---|---|---|---|---|
| steady_cruise | – | – | 0.39 | 0.00 | 0.02 | 3.00 | 68 | PASS |
| follow_constant | 41.15 | 16.82 | 0.03 | 1.71 | 0.03 | 3.00 | 58 | PASS |
| lead_slowdown | 28.15 | 16.95 | 0.03 | 1.29 | 0.03 | 3.83 | 58 | PASS |
| lead_emergency_brake | 19.62 | 3.67 | 0.07 | 1.21 | 0.05 | 7.86 | 62 | PASS |
| emergency_stop | 3.25 | 0.83 | 0.00 | 2.02 | 0.00 | 7.32 | 1308 | PASS |
| cut_in | 10.45 | 2.00 | 0.05 | 1.73 | 0.04 | 7.85 | 63 | PASS |
| stop_and_go | 7.69 | 5.97 | 0.05 | 1.39 | 0.05 | 5.67 | 384 | PASS |
| noise_stress | 18.11 | 8.82 | 0.10 | 2.15 | 0.10 | 4.71 | 68 | PASS |

No scenario collides. `emergency_stop` is the worst case: the lead brakes at
−9 m/s² from 30 m/s, the ego uses its full −8 m/s² authority and stops 3.3 m
short, with a minimum time-to-collision of 0.83 s. The tail speed standard
deviation is the settling check — a scenario can have a good RMSE and still be
hunting, and this column is what caught the limit cycle that the earlier tuning
produced.

## Quick start

### Octave (no toolboxes required)

```bash
sudo apt-get install octave          # Debian/Ubuntu
octave --no-gui scripts/run_validation.m
octave --no-gui tests/run_all_tests.m
```

Results are written to `results/*.csv` and `results/figures/*.png`.

### MATLAB

```matlab
addpath src
p = acc_params();
res = acc_simulate(acc_scenarios('lead_emergency_brake'), p);
acc_plot_results(res, 'emergency.png');
```

### Simulink model

```matlab
addpath src sim build
build_acc_model('lead_emergency_brake');   % writes build/acc_mpc_model.slx
run('build/run_simulink_validation.m');    % builds and runs every scenario
```

The model is generated from code so the architecture is reviewable in a diff.
The controller and plant S-functions call the very same functions the Octave
validation suite exercises, so the two backends cannot drift apart.

### C++ reference port

```bash
cd cpp
make                # or: cmake -B build && cmake --build build
make test           # golden-trajectory parity against the MATLAB output
./acc_sim lead_emergency_brake out.csv
python3 ../scripts/compare_ports.py   # all eight scenarios, both ports
```

Measured on one x86-64 core: **0.8 ms** mean while following and **16.8 ms**
in the worst case (a full-authority emergency stop, where the acceleration,
jerk and gap rows are all active at once) — under 17 % of the 100 ms control
period in the hardest scenario.

## Repository layout

```
src/          MATLAB/Octave library (controller, plant, estimator, scenarios)
sim/          Level-2 S-function wrappers used by the Simulink model
build/        Simulink model generator and Simulink validation entry point
cpp/          Header-only real-time port, CLI, golden parity test
tests/        MATLAB/Octave test suite
scripts/      Entry points: run_validation.m, make_golden.m, compare_ports.py
docs/         Architecture, control design, validation and porting notes
results/      Generated CSV logs and figures
```

## Design notes

The controller is deliberately built from small, single-purpose functions with
one signal interface each (`acc_controller_step`, `acc_mpc_solve`,
`acc_kf_step`, `acc_safety`, `acc_supervisor`, `acc_plant_step`). That keeps
every subsystem independently testable and lets the C++ port mirror the
structure one-for-one.

Three decisions are worth calling out:

* **Gap control is a two-sided soft constraint.** A one-sided constraint lets
  the ego settle wherever it happens to match the lead's speed; the two-sided
  asymmetric cost (heavy when too close, light when too far) restores exact
  time-headway tracking without making the controller accelerate into a
  distant lead.
* **The lead-acceleration preview is low-pass filtered.** Feeding a raw
  estimate into the MPC closes a fast loop through the estimator and the pair
  limit-cycles. The 0.4 s filter keeps the preview of a genuine manoeuvre and
  removes the oscillation.
* **The estimator compensates the radar transport delay in its measurement
  model.** A delayed range sample is `gap - vrel * delay * Ts`; ignoring that
  makes the filter read the delay as lead-vehicle acceleration.

See [docs/MPC_DESIGN.md](docs/MPC_DESIGN.md) for the derivations and
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for the signal interfaces.

## Documentation

* [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) – subsystems, signals, execution order
* [docs/MPC_DESIGN.md](docs/MPC_DESIGN.md) – prediction model, cost, constraints, QP solver
* [docs/VALIDATION.md](docs/VALIDATION.md) – scenarios, metrics, acceptance criteria
* [docs/CPP_PORT.md](docs/CPP_PORT.md) – porting notes and real-time measurements
* [CONTRIBUTING.md](CONTRIBUTING.md) – how to build, test and extend

## Roadmap

* Split the brake and drive actuator models inside the MPC prediction model
  instead of using a single averaged lag.
* Replace the hand-written ADMM with OSQP for a certified worst-case bound.
* Add a curvature/road-grade preview input for predictive eco-driving.
* Generate production C from the Simulink model and cross-check it against the
  C++ port with the same golden data.

## License

Apache License 2.0. See [LICENSE](LICENSE).
