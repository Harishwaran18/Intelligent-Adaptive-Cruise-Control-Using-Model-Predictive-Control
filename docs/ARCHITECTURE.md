# Architecture

## Execution order

One control period is 100 ms. `acc_simulate` advances the loop in this order
so that every block sees the same information an ECU would have:

```
for k = 1:nt
    1. true gap / relative speed from the scenario and the ego state
    2. sensor model      acc_sensor_step   noise, quantisation, transport delay
    3. estimator         acc_kf_step        gap, vrel, a_lead
    4. safety monitor    acc_safety         TTC, required deceleration
    5. supervisor        acc_supervisor     mode, d_ref
    6. reference         (inside 5)         headway law + slew limit -> v_ref
    7. MPC               acc_mpc_solve      acceleration request (skipped in STANDSTILL)
    8. safety override   (inside 6)         envelope and emergency clamps
    9. output limiter    (inside 6)         jerk limit (asymmetric)
   10. plant             acc_plant_step     integrate to the next sample
end
```

Two of those steps have conditions that are easy to miss:

* The **safety envelope only arbitrates below the warning TTC.** Its demand is
  `closing^2 / (2 * room)`, which at a 30 m/s closing speed is above the
  engagement threshold out to 300 m. Ungated, the ego brakes for any distant
  object.
* **The MPC is not called in STANDSTILL.** Parked behind a stopped lead the
  solver asks for a positive acceleration to close the remaining gap to
  `d_ref`, then the mode clamp forces `a_cmd <= 0`. The answer is discarded
  every sample while the solver runs to its iteration cap. Standstill hold is a
  brake function, so it bypasses the MPC entirely and the solver stays idle
  until the lead departs.

The reference is built before the MPC runs, and it is the piece that carries
the headway error in normal following:

```matlab
v_ref = min(v_set, v_lead + k_gap*(gap - d_ref));   % proportional headway law
v_ref = clamp(v_ref, v_ref_prev - v_ref_rate*Ts, ...);  % no step demands
```

Leaving that error to the MPC's gap penalty instead produces a brake /
overshoot / accelerate cycle; see `docs/MPC_DESIGN.md`.

The estimator runs before the controller, so the MPC never sees the current
measurement. That is the standard one-sample-delay convention and it is what
makes the closed loop honest about latency.

## Modules

| File | Responsibility |
|------|----------------|
| `acc_params.m` | every tunable in one struct; `acc_merge` applies overrides |
| `acc_discretize.m` | zero-order-hold discretisation of the 4-state model via a 6x6 matrix exponential |
| `acc_dare.m` | iterative discrete algebraic Riccati solver for the terminal weight |
| `acc_mpc_setup.m` | prediction matrices, cost matrices, constraint matrix and bounds; built once |
| `acc_mpc_solve.m` | assembles `q`, `l`, `u` from the current state, calls the QP, extracts `u0` |
| `acc_qp_setup.m` | forms `H + sigma I + rho A'A` and factors it once |
| `acc_qp_solve.m` | warm-started ADMM iteration |
| `acc_kf_init.m`, `acc_kf_step.m` | 3-state lead-vehicle Kalman filter |
| `acc_safety.m` | TTC, warning/emergency bands, closed-form deceleration envelope |
| `acc_supervisor.m` | CRUISE / FOLLOW / EMERGENCY / STANDSTILL state machine |
| `acc_controller_init.m`, `acc_controller_step.m` | glue: one call per sample |
| `acc_plant_step.m` | nonlinear ego vehicle |
| `acc_sensor_step.m` | noisy, quantised, delayed radar and wheel speed |
| `acc_scenarios.m`, `acc_scenario_trajectory.m` | traffic scenarios |
| `acc_simulate.m` | closed-loop driver |
| `acc_metrics.m` | performance and acceptance evaluation |
| `acc_plot_results.m` | five-panel performance figure |
| `acc_validate.m` | runs the whole suite and writes the report |

## State vectors

| Symbol | Meaning | Units |
|--------|---------|-------|
| `x = [d, vrel, v, a]` | gap, relative speed, ego speed, ego acceleration | m, m/s, m/s, m/s^2 |
| `u` | acceleration request | m/s^2 |
| `a_lead` | lead acceleration, treated as a measured disturbance | m/s^2 |
| `z = [U, s_lo, s_hi]` | QP decision vector: horizon of accelerations plus two slack horizons | m/s^2, m |

`vrel = v_lead - v_ego`, so a negative `vrel` means the ego is closing.

## Interfaces

Every subsystem is a pure function of `(state, inputs, params)`:

```matlab
meas      = acc_sensor_step(sen, gap_true, vrel_true, v_ego, visible)
[kf, est] = acc_kf_step(kf, meas, a_ego_true, p)
sf        = acc_safety(gap_est, vrel_est, v_ego, a_lead_f, p)
sup       = acc_supervisor(sup, p, valid, gap, vrel, v_ego, ttc)
u0        = acc_mpc_solve(mpc, x0, a_lead, v_ref, a_prev, valid)
veh       = acc_plant_step(veh, a_cmd, p)
```

Because no subsystem reaches into another's state, each one is tested in
isolation (`tests/test_kf.m`, `tests/test_plant.m`, ...) and the C++ port can
mirror the same call graph.

## Simulink model

`build/build_acc_model.m` creates the block diagram programmatically. Two
Level-2 MATLAB S-functions wrap the controller and the plant, so the block
model runs exactly the code the Octave suite validates. Everything around them
(the scenario source, the noise injection, the quantiser, the unit delays, the
visibility logic, the logging mux) is built from standard Simulink blocks so
the diagram stays readable.

The model is regenerated rather than committed as a binary `.slx`, which keeps
the architecture reviewable in a diff.

The model logs seven columns to `acc_log`:

| Column | Signal |
|---|---|
| 1 | ego speed |
| 2 | true gap |
| 3 | acceleration command |
| 4 | supervisor mode |
| 5 | TTC |
| 6 | gap estimate |
| 7 | relative-speed estimate |

`build/run_simulink_validation.m` compares columns 1-3 against the same
scenario run through `acc_simulate`.

Because the diagram is written by hand and Simulink cannot run in CI, the
wiring is checked statically by `scripts/check_model_spec.py`, which runs as a
CI step. It verifies that every wire names a declared block, that every
declared Mux, Demux, Sum and logic port is wired, and that no signal dangles.
That check was added after the diagram was found to have drifted: `Visible` had
two inputs and one wire, `InRange` fed nothing, and four Demux outputs had no
consumer, none of which Simulink would accept.
