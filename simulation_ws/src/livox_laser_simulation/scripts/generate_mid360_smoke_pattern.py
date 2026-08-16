#!/usr/bin/env python3
"""Generate a deterministic, lightweight MID360-compatible scan CSV."""

import argparse
import csv
import math
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("--samples", type=int, default=18000)
    args = parser.parse_args()

    args.output.parent.mkdir(parents=True, exist_ok=True)
    golden_angle = 137.50776405003785
    elevation_min = -7.0
    elevation_max = 52.0

    with args.output.open("w", newline="", encoding="ascii") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(("time", "azimuth_deg", "zenith_deg"))
        for index in range(args.samples):
            time_seconds = index / 180000.0
            azimuth = ((index * golden_angle + 180.0) % 360.0) - 180.0
            phase = (index + 0.5) / args.samples
            shaped_phase = (math.sin(2.0 * math.pi * phase) + 1.0) / 2.0
            elevation = elevation_min + shaped_phase * (elevation_max - elevation_min)
            zenith = elevation + 90.0
            writer.writerow((f"{time_seconds:.9f}", f"{azimuth:.6f}", f"{zenith:.6f}"))


if __name__ == "__main__":
    main()
