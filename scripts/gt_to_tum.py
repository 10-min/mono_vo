#!/usr/bin/env python3
"""EuRoC ground truth(body 자세)를 cam0 자세의 TUM 파일로 바꾼다: T_WC = T_WB * T_BS."""
import argparse
import re
from pathlib import Path

import numpy as np


def read_T_body_cam(path):
    match = re.search(r"T_BS:.*?data:\s*\[(.*?)\]", path.read_text(), re.S)
    if not match:
        raise SystemExit(f"error: T_BS not found in {path}")
    return np.array([float(v) for v in match.group(1).split(",")]).reshape(4, 4)


def rotation(w, x, y, z):
    w, x, y, z = np.array([w, x, y, z]) / np.linalg.norm([w, x, y, z])
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def main():
    from evo.core import transformations

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sequence_dir", type=Path, help="mav0 를 포함한 폴더")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    mav = args.sequence_dir / "mav0"
    T_body_cam = read_T_body_cam(mav / "cam0" / "sensor.yaml")
    truth = mav / "state_groundtruth_estimate0" / "data.csv"

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with truth.open() as source, args.output.open("w") as out:
        for line in source:
            if line.startswith("#") or not line.strip():
                continue
            fields = line.split(",")
            ns = int(fields[0])
            T_world_body = np.eye(4)
            T_world_body[:3, 3] = [float(v) for v in fields[1:4]]
            T_world_body[:3, :3] = rotation(*(float(v) for v in fields[4:8]))  # w, x, y, z
            T_world_cam = T_world_body @ T_body_cam
            w, x, y, z = transformations.quaternion_from_matrix(T_world_cam)
            values = [*T_world_cam[:3, 3], x, y, z, w]
            out.write(f"{ns // 10**9}.{ns % 10**9:09d} " + " ".join(f"{v:.9f}" for v in values) + "\n")


if __name__ == "__main__":
    main()
