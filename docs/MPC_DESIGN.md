# MPC design

## Prediction model

The ego model is a 4-state linear system with the acceleration request as the
input and the lead acceleration as a measured disturbance:

```
d/dt [ d    ]   [ 0  1  0    0 ] [ d    ]   [ 0     ]      [ 0 ]
     [ vrel ] = [ 0  0  0   -1 ] [ vrel ] + [ 0     ] u  +   [ 1 ] a_lead
     [ v    ]   [ 0  0  0    1 ] [ v    ]   [ 0     ]      [ 0 ]
     [ a    ]   [ 0  0  0 -1/tau] [ a   ]   [ 1/tau ]      [ 0 ]
```

`tau = 0.25 s` is the actuator lag used *inside* the controller. The plant uses
separate drive and brake paths (0.25 s each, with slew limits of 3 and
15 m/s^3), so the controller always faces a model mismatch and has to rely on
feedback. The gap row uses `vrel = v_lead - v_ego`, which is why the `vrel`
equation carries `-u`: the ego's own acceleration changes the relative speed.

Discretisation is zero-order hold, computed from the matrix exponential of the
6x6 augmented system

```
M = [Ac Bc Ec; 0 0]
[Ad Bd Ed] = expm(M Ts)
```

so the disturbance input is discretised consistently with the state.

## Prediction

With `N = 20` steps (2 s) the stacked prediction is

```
X = Phi x0 + Gam U + Psi a_lead
```

and the rows we care about are extracted with selection matrices: `Gv`, `Ga`,
`Gd` for the speed, acceleration and gap sequences and `Gt` for the terminal
`(v, a)` pair.

## Cost

```
J = sum_k  q_speed (v_k - v_ref)^2
         + q_accel a_k^2
         + r_accel (a_k - a_{k-1})^2
         + r_jerk  (a_k - a_{k-1})^2 / Ts^2        [implemented as D'D]
         + gap cost
    + terminal (v_N - v_ref, a_N)' Pt (v_N - v_ref, a_N)
```

`Pt` is the stabilising solution of the discrete Riccati equation for the
`(v, a)` subsystem, which is what gives the short horizon its infinite-horizon
behaviour.

### Gap cost: two-sided and asymmetric

A one-sided constraint (`gap >= d_ref`) has no force pulling the gap down. The
ego simply stops closing when it happens to match the lead's speed, and the
steady-state gap drifts above the reference. The fix is a two-sided cost with
very different weights:

```
gap + s_lo - s_hi >= d_ref,     s_lo, s_hi >= 0
cost = 80 s_lo + 20 s_lo^2 + 0.2 s_hi^2
```

`s_lo` (too close) is expensive and almost linear, `s_hi` (too far) is cheap and
purely quadratic. The linear term is deliberately *not* used on `s_hi`: a
linear term makes the cost non-differentiable at the boundary, and the
controller then chatters between "too far" and "too close".

### Lead-acceleration preview

`a_lead` enters as a measured disturbance, but the estimate comes from the same
measurements the controller influences. Used raw, the loop

```
ego accelerates -> drag and gap change -> KF revises a_lead -> MPC reacts
```

has enough gain to limit-cycle at about a 3 s period. A 0.4 s first-order filter
on `a_lead` removes that path while keeping the preview of a genuine lead
manoeuvre. This was the single largest behavioural fix in the project; see
`tests/test_closed_loop.m` for the regression that guards it.

## Constraints

| Row block | Constraint | Count |
|-----------|-----------|-------|
| 1 | `a_min <= u_k <= a_max` | N |
| 2 | `abs(u_k - u_{k-1}) <= jerk_max Ts` | N |
| 3 | `gap_k + s_lo - s_hi >= d_ref`, `d_ref = d0 + t_h v_k` | N |
| 4 | `v_k >= 0` | N |
| 5 | `s_lo >= 0` | N |
| 6 | `s_hi >= 0` | N |

With `N = 20` that is 60 decision variables and 120 rows. `d_ref` depends on
the *predicted* speed, so the constraint is a genuine headway constraint rather
than a fixed-distance one.

## QP solver

The condensed problem is strictly convex (`H` includes `sigma I`):

```
min 1/2 z'Hz + q'z   s.t.  l <= Az <= u
```

ADMM form with the split `Az = zeta`, `zeta` in the box:

```
x  <- (H + sigma I + rho A'A)^-1 (sigma x - q + A'(rho z - y))
zt <- alpha A x + (1 - alpha) z
z  <- clip(zt + y/rho, l, u)
y  <- y + rho (zt - z)
```

Three properties matter for real time:

1. `H + sigma I + rho A'A` is constant, so it is factored once in
   `acc_qp_setup` and each iteration is two triangular solves.
2. `rho = 10` was selected empirically; a sweep over `rho` on the real
   constraint set gives 4.6 iterations mean at `rho = 10` against 20 at
   `rho = 1` and 390 at `rho = 0.03`.
3. Warm starting from the previous solution is what keeps the mean near 5
   iterations in cruise and around 150 during a manoeuvre.

Tolerances are `1e-3` absolute and relative. Tighter tolerances buy nothing
measurable in the trajectory and cost an order of magnitude in iterations.

### Why no equilibration

Ruiz equilibration is implemented (`scale_iters`) but disabled. On this
constraint set it made convergence three orders of magnitude worse: the gap
rows have small coefficients, so equilibration inflates their bounds and the
solver spends its effort undoing the scaling. The problem is already well
balanced once `rho` is chosen for the acceleration bounds.

## Deterministic iteration budget

`p.qp.fixed_iters` replaces the convergence test with a fixed iteration count.
The default is 0 (use the tolerance). The golden-trajectory test sets it to
2000 so the MATLAB and C++ runs perform identical work and can be compared
without the stopping criterion adding noise to the comparison.
