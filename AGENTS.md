# Repository guide for automated agents

## What this project is

A validated Adaptive Cruise Control system built on a constrained MPC. MATLAB /
Octave is the reference implementation; a generated Simulink model and a
header-only C++ port wrap the same library code.

## Layout

```
src/       MATLAB/Octave library. This is the single source of truth.
sim/       Level-2 S-function wrappers for the Simulink model.
build/     Simulink model generator + Simulink validation runner.
cpp/       C++ port (mirrors src/ one-for-one) + golden parity test.
tests/     Octave test suite (script entry point: tests/run_all_tests.m).
scripts/   run_validation.m (scenario suite), make_golden.m (parity data).
docs/      Architecture, MPC design, validation, porting notes.
results/   Generated CSV logs and figures (figures are committed).
```

## Commands

```bash
octave --no-gui tests/run_all_tests.m       # unit + integration tests
octave --no-gui scripts/run_validation.m    # 8 scenarios, writes results/
python3 scripts/check_model_spec.py         # static check of the Simulink wiring
octave --no-gui scripts/make_golden.m       # regenerate C++ parity data
cd cpp && make && make test                 # C++ build + parity test
cmake -S cpp -B build && cmake --build build && ctest --test-dir build
```

Octave is available at `/usr/bin/octave` with `octave-control` and
`gnuplot-nox` installed. Simulink is not available here, so `build/` is
untested in this environment — do not claim it has been run. What *is*
checked is the wiring: `scripts/check_model_spec.py` parses the builder and
rejects a diagram with an undefined block, an unwired Mux/Demux/Sum/logic
port, or a dangling signal. It runs in CI. It cannot tell you whether the
model compiles, only that its graph is complete.

## Conventions

* One public function per file, named after the file.
* Subsystems are pure functions: `out = f(state, inputs, params)`. Keep them
  that way; it is what makes the isolated tests possible.
* Signal names are identical across MATLAB and C++ (`gap`, `vrel`, `a_cmd`,
  `a_lead`, `d_ref`).
* Parameters live in `acc_params.m` only. Do not hard-code a tunable in a
  solver or a scenario.
* Comments explain why, not what.

## Things that will bite you

* `acc_controller_step.m` and `cpp/include/acc/acc_loop.hpp::controller_step`
  must stay in the same order of operations. The golden test catches drift.
* The QP's `H + rho A'A` factorisation is built once in `acc_qp_setup`. If you
  change `H` or `A` per sample, the real-time argument collapses.
* Do not feed the raw `a_lead` estimate into the MPC. It is low-pass filtered
  on purpose; removing the filter reintroduces a 3 s limit cycle.
* The gap constraint is two-sided on purpose (see `docs/MPC_DESIGN.md`). A
  one-sided constraint makes the steady-state gap drift above `d_ref`.
* Keep the gap penalty purely quadratic. A linear term puts the optimum on a
  non-differentiable kink; the ADMM then hops across it every sample, which
  shows up as a limit cycle and as 1e-1 divergence between the ports.
* The headway error belongs in the *reference* (`k_gap`), not only in the MPC
  cost. Removing `k_gap` reintroduces the brake/overshoot/accelerate cycle even
  with the gap penalty present.
* The jerk limit is asymmetric (4 apply / 8 release). A symmetric limit keeps
  the brake applied for seconds after the hazard has passed and causes a large
  undershoot in the emergency scenarios.
* `v_std_tail` in the validation report is the settling check. If it grows,
  the loop is hunting even when `speed_rmse` still looks good.
* Nominal following is bounded by `p.mpc.a_comfort_min` (-3.5 m/s^2); the
  full `p.vehicle.a_min` is passed to `acc_mpc_solve` only when the TTC is
  inside the warning band. That bound is a solve-time argument, not a constant
  in the prebuilt matrices, so changing it does not invalidate the Hessian
  factorisation. Removing the split makes the solver sit at -8 m/s^2 for a
  routine deceleration and overshoot the lead's speed by 4.8 m/s.
* Never compute TTC below `p.safety.ttc_closing_min` (0.5 m/s). The relative
  speed estimate is noisy, and a 3 m gap behind a parked car otherwise reports
  a TTC that crosses the emergency threshold — a false AEB at standstill.
* CRUISE and FOLLOW must stay a Schmitt trigger (`follow_enter_margin` 15 m,
  `follow_leave_margin` 35 m). A single threshold makes the mode signal, not
  the controller, oscillate.
* The deceleration envelope must stay gated on `sf.warn`. `a_req` scales with
  `closing^2 / room`, so ungated it is active from 300 m out at motorway
  closing speeds.
* Do not call the MPC in STANDSTILL. It asks to close the gap to `d_ref`, gets
  clamped to `<= 0`, and burns the full 2000-iteration budget every sample.
  Standstill hold is a brake function; skipping the solver is a 17x real-time
  win on the stop scenarios.
* Scenario initial gaps must be at or above `standstill_gap + headway*v0`.
  Starting inside the reference makes the first seconds of the run a gap
  restoration transient, which pollutes every metric.
* `results/*.csv` is git-ignored; `results/figures/*.png` is committed because
  the README links to it.
* Regenerating the golden data changes `cpp/tests/golden/follow_constant.csv`.
  Commit it together with any controller change.
