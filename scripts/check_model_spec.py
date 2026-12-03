#!/usr/bin/env python3
"""Statically validate the generated Simulink model.

`build/build_acc_model.m` builds the model from code, which keeps the
architecture reviewable in a diff, but Simulink itself cannot run in CI.
This checks everything that can be checked without MATLAB: that every wire
names a block that exists, that every declared port is wired, and that no
signal is left dangling.

It exists because the diagram is written by hand and had already drifted:
`Visible` was declared with two inputs and only one was connected, `InRange`
fed nothing, and four Demux outputs had no consumer. Simulink rejects such a
model at compile time, so the builder was unusable and nothing said so.
"""

import re
import sys

SPEC = "build/build_acc_model.m"

SOURCES = ("From Workspace", "Constant", "Random Number", "Clock", "Step")
SINKS = ("To Workspace", "Terminator", "Scope", "Display")


def port_count(value):
    """Port count from a block parameter: '3' or '+-'."""
    value = value.strip()
    if value.isdigit():
        return int(value)
    if value and all(c in "+-" for c in value):
        return len(value)
    return None


def main() -> int:
    try:
        src = open(SPEC).read()
    except OSError as exc:
        print(f"cannot read {SPEC}: {exc}")
        return 1

    # MATLAB line continuations break every pattern below; join them first.
    src = re.sub(r"\.\.\.\s*\n\s*", " ", src)

    blocks, params = {}, {}
    for m in re.finditer(r"add_block\(\s*'([^']+)'\s*,\s*\[mdl\s+'/([^']+)'\]", src):
        blocks[m.group(2)] = m.group(1)
    for name in blocks:
        m = re.search(r"\[mdl '/" + re.escape(name) + r"'\](.*?);\n", src, re.S)
        params[name] = m.group(1) if m else ""

    wires = re.findall(r"add_line\(mdl,\s*'([^']+)'\s*,\s*'([^']+)'\)", src)

    errors = []

    for a, b in wires:
        for endpoint in (a, b):
            name = endpoint.split("/")[0]
            if name not in blocks:
                errors.append(f"wire {a} -> {b}: no such block '{name}'")

    # A port may fan out, so compare distinct ports against declared counts.
    def ports(prefix, end):
        return {e for a, b in wires for e in (a if end == 0 else b,)
                if e.startswith(prefix + "/")}

    for name, kind in blocks.items():
        for key, end, label in (("Inputs", 1, "input"), ("Outputs", 0, "output")):
            m = re.search(r"'" + key + r"'\s*,\s*'([^']+)'", params[name])
            if not m:
                continue
            count = port_count(m.group(1))
            if not count:
                continue
            used = ports(name, end)
            for p in range(1, count + 1):
                if f"{name}/{p}" not in used:
                    errors.append(
                        f"{name}: {label} port {p} of {count} is not wired")

        if not any(s in kind for s in SINKS) and not ports(name, 0):
            errors.append(f"{name}: output is not connected")
        if not any(s in kind for s in SOURCES) and not ports(name, 1):
            errors.append(f"{name}: input is not connected")

    if errors:
        print(f"{SPEC}: {len(errors)} problem(s)")
        for e in errors:
            print("  " + e)
        return 1

    print(f"{SPEC}: OK ({len(blocks)} blocks, {len(wires)} wires)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
