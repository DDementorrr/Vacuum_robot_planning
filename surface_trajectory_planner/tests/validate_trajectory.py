#!/usr/bin/env python3

import argparse
import csv
import collections
import math
from pathlib import Path


def parse_args():
    parser = argparse.ArgumentParser(description="验证曲面轨迹 CSV 的数值质量")
    parser.add_argument("output_dir", type=Path)
    parser.add_argument("--max-step", type=float, default=0.03)
    parser.add_argument("--max-theta-step", type=float, default=0.1)
    parser.add_argument("--expected-axial-spacing", type=float)
    parser.add_argument("--spacing-tolerance", type=float, default=1.0e-6)
    parser.add_argument("--norm-tolerance", type=float, default=1.0e-6)
    return parser.parse_args()


def main():
    args = parse_args()
    path = args.output_dir / "trajectory_world.csv"
    with path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) < 2:
        raise SystemExit("轨迹点不足")

    numeric_fields = [
        name for name in rows[0]
        if name not in {"index", "ring_index", "patch_id"}
    ]
    for index, row in enumerate(rows):
        for name in numeric_fields:
            if not math.isfinite(float(row[name])):
                raise SystemExit(f"第 {index} 行字段 {name} 非有限")

    max_step = 0.0
    max_theta_step = 0.0
    for first, second in zip(rows, rows[1:]):
        distance = math.sqrt(sum(
            (float(second[axis]) - float(first[axis])) ** 2
            for axis in ("x", "y", "z")
        ))
        max_step = max(max_step, distance)
        max_theta_step = max(
            max_theta_step,
            abs(float(second["theta"]) - float(first["theta"])),
        )

    rings = sorted({int(row["ring_index"]) for row in rows})
    ring_s = collections.defaultdict(list)
    for row in rows:
        ring_s[int(row["ring_index"])].append(float(row["s"]))
    ring_medians = []
    for ring in rings:
        values = sorted(ring_s[ring])
        ring_medians.append(values[len(values) // 2])
    axial_spacings = [
        second - first
        for first, second in zip(ring_medians, ring_medians[1:])
    ]

    patch_switches = sum(
        first["patch_id"] != second["patch_id"]
        for first, second in zip(rows, rows[1:])
    )
    if max_step > args.max_step:
        raise SystemExit(
            f"最大相邻点距离 {max_step:.6f} m 超过阈值 {args.max_step:.6f} m"
        )
    if max_theta_step > args.max_theta_step:
        raise SystemExit(
            f"最大 theta 步长 {max_theta_step:.6f} rad 超过阈值 "
            f"{args.max_theta_step:.6f} rad"
        )
    if args.expected_axial_spacing is not None:
        for index, spacing in enumerate(axial_spacings):
            if abs(spacing - args.expected_axial_spacing) > args.spacing_tolerance:
                raise SystemExit(
                    f"环 {index} 至 {index + 1} 间距 {spacing:.9f} m 不符合预期"
                )

    quaternion_norm_error = max(abs(math.sqrt(sum(
        float(row[name]) ** 2 for name in ("qx", "qy", "qz", "qw")
    )) - 1.0) for row in rows)
    normal_norm_error = max(abs(math.sqrt(sum(
        float(row[name]) ** 2 for name in ("nx", "ny", "nz")
    )) - 1.0) for row in rows)
    if quaternion_norm_error > args.norm_tolerance:
        raise SystemExit(f"四元数单位化误差过大: {quaternion_norm_error:.3e}")
    if normal_norm_error > args.norm_tolerance:
        raise SystemExit(f"法向单位化误差过大: {normal_norm_error:.3e}")

    print(f"轨迹点数: {len(rows)}")
    print(f"环数量: {len(rings)}")
    print(f"patch 切换次数: {patch_switches}")
    print(f"最大相邻点距离: {max_step:.6f} m")
    print(f"最大 theta 步长: {max_theta_step:.6f} rad")
    if axial_spacings:
        print(
            "轴向环间距: "
            + ", ".join(f"{spacing:.6f}" for spacing in axial_spacings)
            + " m"
        )
    print(f"四元数单位化最大误差: {quaternion_norm_error:.3e}")
    print(f"法向单位化最大误差: {normal_norm_error:.3e}")


if __name__ == "__main__":
    main()
