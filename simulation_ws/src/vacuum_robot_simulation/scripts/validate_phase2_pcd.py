#!/usr/bin/env python3

import argparse
import sys

import numpy as np


def read_binary_xyzi(path):
    header = {}
    with open(path, "rb") as stream:
        while True:
            line = stream.readline()
            if not line:
                raise RuntimeError("PCD header ended before DATA")
            decoded = line.decode("ascii").strip()
            if not decoded or decoded.startswith("#"):
                continue
            key, *values = decoded.split()
            header[key] = values
            if key == "DATA":
                break
        if header["DATA"] != ["binary"]:
            raise RuntimeError("only binary PCD is supported")
        if header.get("FIELDS") != ["x", "y", "z", "intensity"]:
            raise RuntimeError("expected FIELDS x y z intensity")
        if header.get("TYPE") != ["F", "F", "F", "F"]:
            raise RuntimeError("expected float fields")
        if header.get("SIZE") != ["4", "4", "4", "4"]:
            raise RuntimeError("expected four float32 fields")

        expected_points = int(header["POINTS"][0])
        points = np.frombuffer(stream.read(), dtype=np.float32)
        if points.size != expected_points * 4:
            raise RuntimeError("PCD payload size does not match POINTS")
        return points.reshape((-1, 4))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("path")
    parser.add_argument("--minimum-points", type=int, default=1000)
    parser.add_argument("--maximum-radius", type=float, default=80.0)
    args = parser.parse_args()

    points = read_binary_xyzi(args.path)
    xyz = points[:, :3]
    finite = np.isfinite(points).all(axis=1)
    finite_ratio = float(finite.mean()) if len(points) else 0.0
    if len(points) < args.minimum_points:
        raise RuntimeError(f"point count {len(points)} is below {args.minimum_points}")
    if finite_ratio < 0.999:
        raise RuntimeError(f"finite point ratio is only {finite_ratio:.6f}")

    xyz = xyz[finite]
    minimum = xyz.min(axis=0)
    maximum = xyz.max(axis=0)
    maximum_radius = np.linalg.norm(xyz, axis=1).max()
    if maximum_radius > args.maximum_radius:
        raise RuntimeError(
            f"maximum radius {maximum_radius:.3f} m exceeds {args.maximum_radius:.3f} m"
        )

    print(
        f"PCD OK: points={len(points)} finite={finite_ratio:.6f} "
        f"x=[{minimum[0]:.3f},{maximum[0]:.3f}] "
        f"y=[{minimum[1]:.3f},{maximum[1]:.3f}] "
        f"z=[{minimum[2]:.3f},{maximum[2]:.3f}] "
        f"max_radius={maximum_radius:.3f} m"
    )


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError) as error:
        print(f"PCD validation failed: {error}", file=sys.stderr)
        sys.exit(1)
