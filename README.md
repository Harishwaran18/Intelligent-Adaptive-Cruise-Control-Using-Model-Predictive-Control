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
| MPC | Condensed 20-step QP over `[acceleration, gap slack, speed slack]`, acceleration / jerk / time-headway / non-negative-speed constraints, terminal weight from a discrete algebraic Riccati equation, comfort deceleration authority that widens to the full AEB range below the warning TTC |
| QP solver | Warm-started ADMM with a fixed Cholesky factorisation of `H + rho A'A`, OSQP-style bound projection and over-relaxation |
| Estimation | 3-state Kalman filter (`gap`, `vrel`, `a_lead`) with transport-delay-compensated measurement model and cut-in re-acquisition |
| Safety | TTC warning / emergency thresholds with a closing-speed dead-band, closed-form required-deceleration envelope armed below the warning TTC, asymmetric output jerk limiter |
| Supervision | Four-mode state machine with dwell timers, an emergency latch, CRUISE/FOLLOW hysteresis and a lead-departure resume |
| Plant | Nonlinear longitudinal dynamics, separate drive and brake actuator paths |
| Scenarios | 8 traffic scenarios including a stationary-lead AEB, emergency lead braking, cut-in, stop-and-go and a sensor-noise stress case |
| Simulink | `build/build_acc_model.m` generates a block model whose S-functions call the same library code |
| C++ | Header-only real-time port with a golden-trajectory parity test |
| Tests | 6 MATLAB/Octave test groups (QP, MPC, KF, safety, plant, closed loop), a C++ parity test, and a static check of the generated Simulink wiring |

## Validation results

Produced by `scripts/run_validation.m` on Octave 9.4, sensor noise enabled.

| scenario | min gap [m] | min TTC [s] | speed RMSE [m/s] | gap error [m] | tail speed std [m/s] | peak jerk [m/s³] | mean QP iters | result |
|---|---|---|---|---|---|---|---|---|
| steady_cruise | – | – | 0.39 | 0.00 | 0.02 | 3.00 | 68 | PASS |
| follow_constant | 41.15 | 16.81 | 0.03 | 1.71 | 0.03 | 3.00 | 58 | PASS |
| lead_slowdown | 28.15 | 16.25 | 0.03 | 1.29 | 0.03 | 2.82 | 56 | PASS |
| lead_emergency_brake | 19.58 | 2.70 | 0.05 | 1.02 | 0.04 | 11.17 | 115 | PASS |
| emergency_stop | 8.18 | 1.26 | 0.00 | 3.43 | 0.00 | 13.85 | 76 | PASS |
| cut_in | 12.66 | 2.23 | 0.04 | 1.68 | 0.04 | 6.82 | 86 | PASS |
| stop_and_go | 6.71 | 3.67 | 0.05 | 1.38 | 0.05 | 5.79 | 60 | PASS |
| noise_stress | 18.10 | 11.07 | 0.10 | 2.14 | 0.10 | 4.34 | 67 | PASS |

No scenario collides. `emergency_stop` is a Euro-NCAP-style CCRs case: a
stationary lead 75 m ahead while the ego runs at 30 m/s. Stopping from 30 m/s
at the −8 m/s² authority needs 56 m plus the jerk ramp-in, so the TTC does drop
through the 2 s threshold, the AEB takes over, and the ego stops 8.2 m short
with a 1.26 s minimum TTC.

Two columns are worth explaining. `tail speed std` is the settling check: a
scenario can have a good RMSE and still be hunting, and this column is what
caught the limit cycle an earlier tuning produced. `mean QP iters` counts the
standstill samples as zero, because the solver is idle while parked.

### Emergency stop

![emergency stop](results/figures/emergency_stop.png)

A stationary lead 75 m ahead at 30 m/s. The envelope arms at a 3 s TTC, the AEB
holds −8 m/s², and the ego comes to rest 8 m short with a single clean
deceleration. Once stopped the TTC goes to infinity rather than being computed
from the noise on a 3 m gap, and the solver is idle.

### Following a braking lead

![lead emergency brake](results/figures/lead_emergency_brake.png)

The lead brakes at −6 m/s² from 25 m/s. The ego tracks it down to 10 m/s and
holds a 19.6 m gap with a 2.7 s minimum TTC, using comfort braking until the
TTC crosses 3 s and only then taking the full AEB authority. Note the start: the scenario
begins at the 1.4 s headway reference, so there is no initial transient to
confuse the measurement with the response.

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

Measured on one x86-64 core: **0.8 ms** mean while following and **0.98 ms**
in the worst case — about 1 % of the 100 ms control period. The worst case used
to be the emergency stop at 16.8 ms, until the standstill hold stopped asking
the solver for an acceleration it was about to clamp away.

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
* **TTC is undefined below a 0.5 m/s closing speed.** Otherwise the relative
  speed estimate's noise turns a 3 m gap behind a parked car into a TTC that
  occasionally crosses the emergency threshold — a false AEB while stationary.
* **CRUISE and FOLLOW are separated by a Schmitt trigger.** Acquiring a target
  uses a 15 m band beyond the reference gap, releasing it needs 35 m. With one
  threshold, a vehicle that opened a gap while accelerating back to the set
  speed dropped out of FOLLOW, accelerated, re-acquired, and repeated.
* **The deceleration envelope is armed only below the warning TTC.** Its
  demand scales with `closing² / room`, so at motorway closing speeds it is
  active from 300 m out; ungated, the ego brakes for every distant object.
* **Nominal following is limited to −3.5 m/s².** The full −8 m/s² is offered
  to the solver only once the TTC is inside the warning band. Arriving 7 m/s
  faster than a lead that is itself braking at −6, the unconstrained solver
  held −8 for 1.2 s and undershot the lead's speed by 4.8 m/s; with the split
  the undershoot is 1.75 m/s and the gap error falls from 1.20 m to 1.02 m.
* **Standstill is a brake function, not an MPC decision.** Asking the solver
  for an acceleration it is about to clamp away left it pinned on the 2000
  iteration cap every sample of a stop. Holding the brake directly cut the
  worst-case control step from 16.8 ms to 0.98 ms.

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
