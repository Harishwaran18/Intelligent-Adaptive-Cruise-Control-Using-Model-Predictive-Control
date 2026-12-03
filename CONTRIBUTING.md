# Contributing

## Ground rules

* The numerical core lives in `src/` and must stay runnable under both Octave
  and MATLAB. Avoid toolbox-only functions; the current tree needs none.
* Every subsystem is a pure function. If you need new state, add it to the
  struct that the subsystem owns and update the corresponding C++ mirror.
* `scripts/run_validation.m` and `tests/run_all_tests.m` must pass before a
  change is merged. Both exit non-zero on failure.

## Development loop

```bash
# MATLAB/Octave
octave --no-gui tests/run_all_tests.m
octave --no-gui scripts/run_validation.m

# C++ (after changing anything that affects the controller)
octave --no-gui scripts/make_golden.m
cd cpp && make && make test
```

If a change alters the trajectory, regenerate the golden data in the same
commit and explain the behavioural difference in the commit message.

## Adding a scenario

1. Add a function `s = my_scenario()` in `src/acc_scenarios.m` and register it
   in the `switch` at the top.
2. Give it acceptance criteria that would actually catch a regression.
3. Add the name to `scripts/run_validation.m` and, if it should run in CI, to
   `tests/run_all_tests.m`.
4. Add the matching case to `cpp/src/main.cpp` if the C++ port should run it.

## Changing the controller

The order of operations in `acc_controller_step.m` matters and is mirrored in
`cpp/include/acc/acc_loop.hpp::controller_step`. Keep them in lockstep; the
golden test will fail if they drift.

## Style

* One function per file, named after the file, with a short docstring that says
  what the function does and what its inputs mean.
* Comments explain *why*, not *what*. The code already says what.
* Prefer explicit units in variable names (`gap`, `vrel`, `a_cmd`) and keep the
  signal names identical between MATLAB and C++.
* Keep lines under 80 columns in MATLAB sources.

## Reporting issues

Include the scenario name, the parameter override you used, and the contents of
`results/<scenario>.csv` around the sample where the behaviour went wrong.
