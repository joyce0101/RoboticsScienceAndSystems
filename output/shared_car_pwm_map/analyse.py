#!/usr/bin/env python3
"""Fit the shared car's forward and reverse steady PWM–encoder rate maps.

Run with: python3 output/shared_car_pwm_map/analyse.py
Reads physical_raw.csv and plan.csv from logs/shared_car_pwm_map/ and
writes forward_fit.json and reverse_fit.json next to this script.
"""

import csv
import json
from math import pi, sqrt
from pathlib import Path
from statistics import fmean, linear_regression

OUT_DIR = Path(__file__).resolve().parent
LOG_DIR = OUT_DIR.parents[1] / "logs" / "shared_car_pwm_map"
MM_PER_COUNT = 2 * pi * 16.0 / 358.3
WHEELS = ("left", "right")


def read_csv(path):
    with path.open(newline="", encoding="utf-8") as file:
        return list(csv.DictReader(file))


def steady_points(run, sign, segment_types):
    samples = [
        (float(row["elapsed_ms"]), float(row["left_count"]), float(row["right_count"]))
        for row in read_csv(run / "physical_raw.csv")
        if row["encoder_fresh"] == "1" and float(row["elapsed_ms"]) >= 0
    ]
    for segment in read_csv(run / "plan.csv"):
        start = float(segment["start_ms"])
        end = float(segment["end_ms"])
        if (
            segment["motion_type"] not in segment_types
            or segment["ramp"] == "1"
            or end - start < 500
        ):
            continue
        midpoint = (start + end) / 2
        window = [sample for sample in samples if midpoint <= sample[0] <= end]
        if len(window) < 3 or window[-1][0] <= window[0][0]:
            continue
        first, last = window[0], window[-1]
        elapsed_s = (last[0] - first[0]) / 1000
        for column, wheel in enumerate(WHEELS, start=1):
            pwm = sign * float(segment[f"{wheel}_pwm"])
            rate = sign * (last[column] - first[column]) / elapsed_s
            if pwm > 0 and round(rate * MM_PER_COUNT, 2) > 5:
                yield wheel, pwm, round(rate, 2)


def fit_wheel(points):
    pwm, rate = zip(*points)
    gain, intercept = linear_regression(pwm, rate)
    average = fmean(rate)
    residual_sum = sum((sample - gain * command - intercept) ** 2 for command, sample in points)
    total_sum = sum((sample - average) ** 2 for sample in rate)
    return {
        "k_per_pwm": round(gain, 4),
        "dead_zone_p0": round(-intercept / gain, 2),
        "r2": round(1 - residual_sum / total_sum, 4) if total_sum else None,
        "rms_residual": round(sqrt(residual_sum / len(points)), 2),
        "n_points": len(points),
        "pwm_range_measured": [min(pwm), max(pwm)],
    }


def fit_direction(direction, sign, segment_types):
    points = {wheel: [] for wheel in WHEELS}
    directory = LOG_DIR / direction
    for run in sorted(path for path in directory.iterdir() if path.is_dir()):
        for wheel, pwm, rate in steady_points(run, sign, segment_types):
            points[wheel].append((pwm, rate))

    payload = {"model": "v = k * (PWM - p0), v in counts/s (encoder)", "unit": "counts/s"}
    if sign < 0:
        payload["direction"] = direction
        payload["note"] = "reverse: PWM and v are magnitudes; actual command is -PWM and rate is -v"
    payload["mm_per_count_nominal"] = MM_PER_COUNT
    payload["fits"] = {}
    for wheel, samples in points.items():
        if len({pwm for pwm, _ in samples}) < 2:
            raise ValueError(f"{directory}: need at least two measured PWM levels for the {wheel} wheel")
        payload["fits"][wheel] = fit_wheel(samples)
    return payload


def main():
    fits = {
        "forward": fit_direction("forward", 1, {"hold", "sweep", "forward"}),
        "reverse": fit_direction("reverse", -1, {"hold"}),
    }
    for direction, payload in fits.items():
        destination = OUT_DIR / f"{direction}_fit.json"
        destination.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        print(destination)


if __name__ == "__main__":
    main()
