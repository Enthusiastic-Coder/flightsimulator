"""Summarise Stage 4E --measure-* phase or contact calibration directories.

Pass one or more output directories containing PhaseSummary.csv and Telemetry.
The CSV on stdout keeps the force interval and the next control read separate.
"""
import csv
import math
import sys
from pathlib import Path


def telemetry(path):
    with path.open(newline="", encoding="utf-8-sig") as source:
        yield from csv.DictReader(source)


def summary(directory, case):
    peak = sample = None
    linear = angular = 0.0
    count = 0
    for row in telemetry(directory / "Telemetry" / (case["test"] + ".csv")):
        if peak and row["input_valid"] == "1" and row["input_step"] == peak["step_id"]:
            sample = row
        if row["step_valid"] != "1":
            continue
        count += 1
        if peak is None or float(row["last_body_N_y"]) > float(peak["last_body_N_y"]):
            peak, sample = row, None
        linear = max(linear, math.hypot(*(float(row["residual_Ns_" + a]) for a in "xyz")))
        if "b0_dt" in row:
            for i in range(int(row["leaves"])):
                if f"b{i}_dt" not in row:
                    raise ValueError(f"Branch audit truncated in {case['test']}")
                error = [float(row[f"b{i}_angular_error_{a}"]) for a in "xyz"]
                angular = max(angular, math.hypot(*error))
        else:
            angular = None

    result = dict(run=directory.name, test=case["test"], status=case["status"],
                  valid_intervals=count, max_linear_error_Ns=linear if count else None,
                  max_angular_error_Nms=angular if count else None)
    for key in ("step_id", "seconds", "leaves", "last_body_N_y"):
        result["peak_" + key] = peak[key] if peak else None
    for key in ("seconds", "legacy_g", "branch_g", "end_g", "start_g", "chosen_g", "filter_g"):
        result["next_" + key] = sample[key] if sample else None
    return result


def main(directories):
    writer = None
    for directory in directories:
        for case in telemetry(directory / "PhaseSummary.csv"):
            row = summary(directory, case)
            if writer is None:
                writer = csv.DictWriter(sys.stdout, fieldnames=list(row), lineterminator="\n")
                writer.writeheader()
            writer.writerow(row)


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit("Provide at least one Stage 4E measurement directory")
    main(map(Path, sys.argv[1:]))
