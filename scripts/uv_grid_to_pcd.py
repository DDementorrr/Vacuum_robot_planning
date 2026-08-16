#!/usr/bin/env python3
"""将 blade_surface_fit 输出的 uv_grid.csv 转为 RViz 可加载的 ASCII PCD。"""

import argparse
import csv
import math


def main():
    parser = argparse.ArgumentParser(description="UV 网格 CSV 转 PCD")
    parser.add_argument("input_csv")
    parser.add_argument("output_pcd")
    args = parser.parse_args()

    points = []
    with open(args.input_csv, newline="") as stream:
        for row in csv.DictReader(stream):
            x = float(row["x"])
            y = float(row["y"])
            z = float(row["z"])
            u = float(row["u"])
            v = float(row["v"])
            if all(math.isfinite(value) for value in (x, y, z, u, v)):
                # intensity=u，便于 RViz 按 UV 的 U 方向着色。
                points.append((x, y, z, u))

    with open(args.output_pcd, "w") as stream:
        stream.write("# .PCD v0.7 - Point Cloud Data file format\n")
        stream.write("VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n")
        stream.write("TYPE F F F F\nCOUNT 1 1 1 1\n")
        stream.write("WIDTH {}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n".format(len(points)))
        stream.write("POINTS {}\nDATA ascii\n".format(len(points)))
        for point in points:
            stream.write("{:.8f} {:.8f} {:.8f} {:.8f}\n".format(*point))

    print("已写入 {} 个 UV 网格采样点: {}".format(len(points), args.output_pcd))


if __name__ == "__main__":
    main()
