"""Audit --stop-A/C/H A380 leaf CSVs. Run with a Telemetry directory and output CSV path.

Each input row describes a structural spring. Count the integrated wrench
only once per solver leaf even when several contacts act simultaneously.
"""
import argparse
import csv
import math
from itertools import groupby
from pathlib import Path


def vector(row, prefix):
    return tuple(float(row[f"{prefix}_{axis}"]) for axis in "xyz")


def dot(u, v):
    return sum(a * b for a, b in zip(u, v))


def cross(u, v):
    x, y, z = u
    a, b, c = v
    return y*c-z*b, z*a-x*c, x*b-y*a


def inspect(path):
    peak = stop = normal = work = tangent_work = 0.
    projection = moment = speed = 0.
    clipped = loaded = simultaneous = bypass = 0
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for _, rows in groupby(csv.DictReader(stream), lambda r: (r["t"], r["leaf"])):
            active = 0
            for row in rows:
                dt = float(row["dt"])
                force, n, v, arm = (vector(row, name) for name in ("F", "n", "v", "r"))
                if not all(math.isfinite(x) for x in (*force, *n, *v, *arm, dt)) or dt <= 0:
                    raise ValueError(f"Invalid sample in {path} at {row['t']}")
                magnitude = math.hypot(*force)
                vn = dot(v, n)
                projection = max(projection, abs(vn-float(row["rate"])))
                moment = max(moment, math.dist(cross(arm, force), vector(row, "M")))
                if magnitude <= .01:
                    continue
                active += 1
                peak = max(peak, magnitude)
                speed = max(speed, -vn)
                stop += dt * float(row["stop"])
                normal += dt * dot(force, n)
                bypass += int(float(row["stop"]) > 0 and vn >= 0)
                # First-order contact work at the pre-step point velocity.
                # Not a kinetic balance for a finite impulse.
                work += dt * dot(force, v)
                tangent_work += dt * (dot(force, v)-dot(force, n)*vn)
                if active == 1:
                    loaded += 1
                    clipped += int(math.hypot(*vector(row, "rawWorld")) >
                                   math.hypot(*vector(row, "limited")) + 1.)
            simultaneous += int(active > 1)
    return dict(case=path.name.removesuffix("_Leaves.csv"), loaded_leaves=loaded,
                multiple_leaves=simultaneous, clipped_leaves=clipped, peak_N=peak,
                normal_Ns=normal, stop_Ns=stop, max_closure_mps=speed,
                separating_stop_count=bypass, projection_error_mps=projection,
                moment_error_Nm=moment, point_work_first_order_J=work,
                tangential_work_first_order_J=tangent_work)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("telemetry", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    results = [inspect(path) for path in sorted(args.telemetry.glob("*_Leaves.csv"))]
    if not results:
        parser.error("No structural leaf CSVs in input directory")
    with args.output.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(results[0]))
        writer.writeheader()
        writer.writerows(results)


if __name__ == "__main__":
    main()
