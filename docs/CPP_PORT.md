# C++ reference port

## Purpose

The port exists to show that the controller does not depend on MATLAB language
features and to put a number on the real-time cost. It is header-only, has no
third-party dependencies, and allocates all memory in setup so the per-sample
path performs no allocation.

## Layout

```
cpp/include/acc/linalg.hpp    Mat, Cholesky, triangular solves, expm
cpp/include/acc/acc.hpp       parameters, discretisation, DARE, QP, MPC
cpp/include/acc/acc_loop.hpp  sensor, Kalman filter, safety, supervisor, plant
cpp/include/acc/scenario.hpp  lead trajectories and the closed-loop driver
cpp/src/main.cpp              acc_sim CLI, writes the same CSV as the MATLAB suite
cpp/tests/test_golden.cpp     golden-trajectory parity test
cpp/tests/golden/             reference trajectory produced by scripts/make_golden.m
```

## Build

```bash
cd cpp && make && make test
# or
cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build && ctest --test-dir build
```

## Measured cost

`acc_sim` reports the mean wall time per control period on one x86-64 core:

| Scenario | Steps | Mean per step | Share of the 100 ms period |
|---|---|---|---|
| `steady_cruise` | 601 | 0.95 ms | 1.0 % |
| `follow_constant` | 701 | 0.80 ms | 0.8 % |
| `lead_slowdown` | 701 | 0.78 ms | 0.8 % |
| `lead_emergency_brake` | 501 | 1.61 ms | 1.6 % |
| `cut_in` | 601 | 1.21 ms | 1.2 % |
| `stop_and_go` | 801 | 0.75 ms | 0.7 % |
| `emergency_stop` | 301 | 0.99 ms | 1.0 % |
| `noise_stress` | 701 | 0.92 ms | 0.9 % |

The worst case is now `lead_emergency_brake` rather than the stop scenarios:
the comfort deceleration bound stays active for most of the manoeuvre, which
is a binding inequality the ADMM has to resolve, so the iteration count roughly
doubles (115 against 63) even though the command is gentler. It is still 1.6 %
of the period.

Every scenario is within 2 % of the 100 ms control period. The stop scenarios
used to dominate at 4.9 ms and 16.8 ms: while parked, the MPC was asked for a
positive acceleration to close the remaining gap to `d_ref` and then clamped to
`<= 0`, so it ran to the 2000-iteration cap every sample without affecting the
output. Standstill hold now bypasses the solver, which removed the worst case
entirely and is why `stop_and_go` got six times faster as well.

`p.qp.max_iter = 2000` still puts a deterministic ceiling on any single
sample, so the WCET bound is unchanged even though the measured worst case
dropped by 17x.

## Porting notes

* `Mat` is row-major with explicit dimensions; the kernels are written for the
  fixed shapes used here (60x60 factorisations, 120x60 products) and are not
  general-purpose BLAS replacements.
* `expm` uses scaling and squaring with an 18-term Taylor series. It matches the
  MATLAB matrix exponential to about 1e-15 for the 6x6 system.
* The DARE solver is a plain value iteration; it converges in a few hundred
  steps for the 2-state `(v, a)` subsystem and runs once at start-up.
* The QP mirrors `acc_qp_solve.m` operation for operation, including the
  over-relaxation factor and the warm-start convention, so the two
  implementations stay comparable.
* The Kalman filter uses a closed-form 2x2 inverse for `S` instead of a general
  solve.

## Golden parity

`scripts/make_golden.m` runs the MATLAB implementation with sensor noise
disabled and a fixed QP iteration count and writes
`cpp/tests/golden/follow_constant.csv`. `test_golden` runs the same scenario in
C++ and compares the trajectories.

The fixed iteration count matters: with the tolerance-based stopping rule the
two sides stop at different iterations and the comparison measures the stopping
criterion rather than the algorithm.

With a fixed count the two ports agree to close to machine precision:

```
max |dv|     = 1.8e-12 m/s
max |da_cmd| = 3.8e-12 m/s^2
max |dgap|   = 2.2e-11 m
mode sequence identical
```

The test asserts `1e-6` on each signal — loose enough to survive a different
`libm`, tight enough to catch any algorithmic drift.

`scripts/compare_ports.py` repeats the comparison for every scenario rather
than just the golden one, and is the check to run after touching the control
law:

```
scenario                  max|dv|  max|da_cmd|   max|dgap| mode diff
steady_cruise            4.92e-09     4.48e-10    0.00e+00         0
follow_constant          4.98e-09     4.96e-10    5.01e-09         0
lead_slowdown            4.99e-09     4.88e-10    5.00e-09         0
lead_emergency_brake     5.05e-09     5.17e-10    5.13e-09         0
emergency_stop           5.02e-09     5.28e-10    4.99e-09         0
cut_in                   5.31e-09     7.91e-10    4.92e-08         0
stop_and_go              4.99e-09     5.04e-10    5.05e-09         0
noise_stress             2.22e+00     4.70e+00    6.76e+00        20
```

`noise_stress` is excluded from the pass condition: it forces sensor noise on
inside both implementations, and the two draw from independent random streams,
so sample-by-sample equality is not meaningful there. It is listed so a change
in the spread is still visible.

This was not always the case. An earlier cost had a large *linear* gap penalty,
which makes the optimum sit on a non-differentiable kink; a finite-budget ADMM
then hops between the two sides and the two ports diverged at the 1e-1 level.
Removing the linear term (see `docs/MPC_DESIGN.md`) made the problem strictly
convex and unique, and the parity went to 1e-12 with no other change.
