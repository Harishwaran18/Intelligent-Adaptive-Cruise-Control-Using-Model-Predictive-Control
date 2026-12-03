# Validation

## How to run

```bash
octave --no-gui scripts/run_validation.m   # all scenarios, report, CSV, figures
octave --no-gui tests/run_all_tests.m      # unit and integration tests
```

`run_validation` writes `results/<scenario>.csv` (19 columns, one row per
sample) and `results/figures/<scenario>.png` (speed, gap, acceleration, TTC and
mode). It exits non-zero if any acceptance criterion fails, so it can be used
as a CI gate.

## Scenarios

| Scenario | Purpose | Duration |
|----------|---------|----------|
| `steady_cruise` | clear road, speed tracking and overshoot | 60 s |
| `follow_constant` | constant-speed lead, time-headway convergence | 70 s |
| `lead_slowdown` | lead brakes to 16 m/s, moderate following | 70 s |
| `lead_emergency_brake` | lead brakes at -6 m/s^2 from 25 m/s at t = 12 s | 50 s |
| `cut_in` | a slower vehicle appears 25 m ahead at t = 12 s | 60 s |
| `stop_and_go` | lead decelerates to rest, holds 20 s, pulls away | 80 s |
| `noise_stress` | triple sensor noise plus a longer radar delay | 70 s |

## Metrics

| Metric | Definition |
|--------|-----------|
| `min_gap` | smallest bumper-to-bumper gap; negative means collision |
| `min_ttc` | smallest finite time-to-collision |
| `speed_rmse` | RMSE against the mode-dependent target (`v_set` in CRUISE, `v_lead` in FOLLOW) over the last 25 % |
| `speed_overshoot` | peak CRUISE speed minus `v_set` |
| `max_gap_error` | largest `abs(gap - d_ref)` while a lead is tracked, last 25 % |
| `v_std_tail` | standard deviation of the speed over the last 25 % — the settling check |
| `max_jerk` | largest realised jerk while moving (standstill is excluded because the brake hold is modelled as an acceleration discontinuity) |
| `max_decel` | most negative acceleration request |
| `mean_iters`, `max_iters`, `converged_pct` | QP effort |

The speed RMSE is deliberately mode dependent. Measuring against `v_set` while
following a 25 m/s lead with a 30 m/s set speed would report a 5 m/s "error"
that is in fact correct behaviour.

`v_std_tail` exists because an aggregate RMSE hides a closed loop that is still
hunting: a limit cycle with a 1 m/s amplitude costs far less in RMSE than a
single 5 m/s transient, so a badly damped controller can pass on RMSE alone.
The tuning in `acc_params.m` was validated against this column.

## Acceptance criteria

Each scenario carries its own thresholds in `acc_scenarios.m`, chosen to be
demanding but achievable, so the suite catches regressions:

| Scenario | min gap | max gap error | tail speed std | max jerk | other |
|---|---|---|---|---|---|
| `steady_cruise` | - | - | 0.2 | 5.0 | speed RMSE <= 0.5, overshoot <= 1.5 |
| `follow_constant` | 4.0 | 3.0 | 0.2 | 5.0 | |
| `lead_slowdown` | 4.0 | 4.0 | 0.2 | 5.0 | |
| `lead_emergency_brake` | 5.0 | 6.0 | 0.3 | 22.0 | peak decel <= -5.0 |
| `emergency_stop` | 2.0 | 12.0 | 1.0 | 25.0 | peak decel <= -7.5 |
| `cut_in` | 4.0 | 4.0 | 0.3 | 20.5 | |
| `stop_and_go` | 3.0 | 4.0 | 0.2 | 8.2 | |
| `noise_stress` | 3.0 | 8.0 | 0.4 | 6.0 | |

Two of the jerk limits are set by the actuator design rather than by comfort.
`stop_and_go` releases a −6.5 m/s² command on pull-away, and `cut_in` is a
genuine intervention where the envelope drives; both use the 8 m/s³
brake-release and 20 m/s³ emergency slews respectively. Setting those limits
below the design values only tests the limiter's configuration, not the
controller.

The relaxed jerk limits for `lead_emergency_brake` and `cut_in` are deliberate:
when the safety envelope or the AEB overrides the MPC, comfort is subordinated
to stopping distance, and the controller is allowed the full brake slew rate
(`p.safety.jerk_emergency = 20 m/s^3`). In normal operation the output limiter
holds the request to 4 m/s^3.

## Test suite

| Group | What it pins down |
|-------|-------------------|
| `test_qp` | box projection, unconstrained optimum, active inequality, KKT stationarity on a random problem, iteration budget |
| `test_mpc` | discretisation against a 1000-step Euler reference, prediction matrix consistency, clear-road accelerate/coast, hard gap constraint braking, bounds and jerk |
| `test_kf` | bias-free tracking, lead-braking identification, target loss timeout, cut-in re-acquisition |
| `test_safety` | TTC formula, warning and emergency bands, closed-form deceleration, lead-braking term, actuator clamp |
| `test_plant` | steady-state actuator response, no reverse motion, drive slew limit, drag monotonicity |
| `test_closed_loop` | cruise convergence, headway convergence, emergency braking without collision, cut-in recovery, EMERGENCY mode entry |

## Known limitations

* The Simulink model requires MATLAB and is not exercised in CI. The numerical
  core it calls is the same code the Octave suite covers.
* The C++ port reproduces the MATLAB trajectories to 1e-12 on the golden
  scenario, but the comparison only covers one scenario. The other seven are
  checked by eye and by the summary statistics `acc_sim` prints, not by an
  automated tolerance.
* The solver is idle in STANDSTILL, so the mean iteration count of a stop
  scenario is dominated by the approach. `emergency_stop` averages 76
  iterations per sample over the whole run.
* The required-deceleration envelope assumes the lead will keep braking at its
  current (filtered) acceleration. When the lead is only slowing to a steady
  speed, that bound over-brakes. Limiting nominal following to −3.5 m/s² cut
  the resulting undershoot from 4.8 m/s to 1.75 m/s, but a residual dip is
  still visible in `lead_emergency_brake`. A production system would use a
  shorter-horizon threat assessment instead of a constant-deceleration bound.
* The comfort/emergency authority split is a per-sample decision made from the
  TTC. Around the 3 s warning threshold the command steps between the comfort
  and emergency bounds, which shows up as the 11 m/s³ peak jerk in
  `lead_emergency_brake`. The rate limiter bounds it, but a hysteresis on the
  authority switch would remove it entirely.
* Scenario initial conditions must be feasible — the ego must start at or above
  its time-headway reference gap. Two scenarios used to start 8 m and 17 m
  inside it, so the first seconds of the run were the controller restoring the
  gap rather than the manoeuvre under test. `tests/test_closed_loop.m` guards
  the reference behaviour but not this, so it is checked by inspection of the
  plots.
