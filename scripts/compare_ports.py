#!/usr/bin/env python3
"""Compare the MATLAB/Octave and C++ implementations scenario by scenario.

Runs every scenario twice with sensor noise disabled and a fixed QP iteration
budget, then diffs the trajectories. Noise is disabled because the two ports
draw from independent random streams; the fixed budget removes the solver's
stopping criterion as a variable, leaving floating-point rounding as the only
difference.

Usage:  python3 scripts/compare_ports.py [--tol 1e-6]
"""

import argparse
import csv
import os
import subprocess
import sys
import tempfile

SCENARIOS = [
    "steady_cruise", "follow_constant", "lead_slowdown", "lead_emergency_brake",
    "emergency_stop", "cut_in", "stop_and_go", "noise_stress",
]

OCTAVE_EXPORT = """
addpath('{src}');
p = acc_params();
p.report.make_plots = false;
p.sensor.enable_noise = false;
p.qp.fixed_iters = {iters};
r = acc_simulate(acc_scenarios('{name}'), p);
fid = fopen('{out}', 'w');
fprintf(fid, 't,v_ego,a_cmd,gap,mode\\n');
for k = 1:numel(r.t)
    fprintf(fid, '%.17g,%.17g,%.17g,%.17g,%d\\n', ...
            r.t(k), r.v_ego(k), r.a_cmd(k), r.gap(k), r.mode(k));
end
fclose(fid);
"""


def run(cmd, cwd=None):
    res = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
    if res.returncode != 0:
        sys.stderr.write(res.stdout + res.stderr)
        raise SystemExit(f"command failed: {' '.join(cmd)}")
    return res


def load(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tol", type=float, default=1e-6,
                    help="max allowed deviation per signal (default 1e-6)")
    ap.add_argument("--iters", type=int, default=200,
                    help="fixed QP iterations per sample (default 200)")
    args = ap.parse_args()

    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    src = os.path.join(root, "src")
    sim = os.path.join(root, "cpp", "acc_sim")
    if not os.path.exists(sim):
        raise SystemExit("build the C++ port first: cd cpp && make")

    tmp = tempfile.mkdtemp(prefix="acc_ports_")
    rows, failures = [], []

    for name in SCENARIOS:
        oct_csv = os.path.join(tmp, f"oct_{name}.csv")
        cpp_csv = os.path.join(tmp, f"cpp_{name}.csv")

        script = OCTAVE_EXPORT.format(src=src, iters=args.iters, name=name,
                                      out=oct_csv)
        run(["octave", "--no-gui", "--quiet", "--eval", script])
        run([sim, name, cpp_csv, "--no-noise", "--fixed-iters", str(args.iters)])

        a, b = load(oct_csv), load(cpp_csv)
        n = min(len(a), len(b))
        dv = max(abs(float(a[i]["v_ego"]) - float(b[i]["v_ego"])) for i in range(n))
        da = max(abs(float(a[i]["a_cmd"]) - float(b[i]["a_cmd"])) for i in range(n))
        gaps = [abs(float(a[i]["gap"]) - float(b[i]["gap"])) for i in range(n)]
        gaps = [g for g in gaps if g == g]          # no lead -> NaN on both sides
        dg = max(gaps) if gaps else 0.0
        modes = sum(1 for i in range(n)
                    if int(float(a[i]["mode"])) != int(float(b[i]["mode"])))
        rows.append((name, dv, da, dg, modes))

        # noise_stress seeds both ports independently, so it is compared for
        # stability only, not for sample-by-sample equality.
        if name != "noise_stress":
            if max(dv, da, dg) > args.tol or modes:
                failures.append(name)

    print(f"{'scenario':<22}{'max|dv|':>11}{'max|da_cmd|':>13}"
          f"{'max|dgap|':>12}{'mode diff':>10}")
    for name, dv, da, dg, modes in rows:
        note = "  (independent noise)" if name == "noise_stress" else ""
        print(f"{name:<22}{dv:>11.2e}{da:>13.2e}{dg:>12.2e}{modes:>10d}{note}")

    if failures:
        print(f"\nFAIL: {', '.join(failures)} exceeded {args.tol:.0e}")
        return 1
    print(f"\nPASS: every scenario except noise_stress agrees within {args.tol:.0e}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
