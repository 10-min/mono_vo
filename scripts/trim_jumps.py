#!/usr/bin/env python3
"""run_vo 결과에서 지도마다 "첫 도약" 이후를 잘라 새 run 폴더를 만든다 (분석용).

도약: 이웃한 두 포즈 사이 거리가 그 지도의 중앙값 스텝의 20배를 넘는 곳.
PnP 가 대응 20~30개로 조건이 나쁜 자세를 내면 지도 끝에서 포즈가 폭발하는데, 이것 하나가 지도 전체의
Sim3 정렬과 ATE 를 망친다. 폭발 구간을 잘랐을 때 수치가 어떻게 달라지는지 보기 위한 도구이고,
잘라낸 수치를 정확도 결과로 보고하는 용도가 아니다 (README 와 PLAN 에는 잘리지 않은 수치가 기준).

  python scripts/trim_jumps.py results/eval_ba_on/run results/eval_ba_on_trim/run
  python scripts/evaluate_maps.py results/eval_ba_on_trim/run --reference <gt> --out results/eval_ba_on_trim
"""
import argparse
import re
import shutil
from pathlib import Path

import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("out_dir", type=Path)
    parser.add_argument("--factor", type=float, default=20.0)
    args = parser.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    for name in ("vo_frames.csv", "vo_log.txt"):
        shutil.copy(args.run_dir / name, args.out_dir / name)
    for path in sorted(args.run_dir.glob("vo_map*.tum")):
        data = np.loadtxt(path, ndmin=2)
        keep = len(data)
        if len(data) >= 10:
            steps = np.linalg.norm(np.diff(data[:, 1:4], axis=0), axis=1)
            jumps = np.where(steps > args.factor * np.median(steps))[0]
            if len(jumps):
                keep = int(jumps[0]) + 1
        with open(args.out_dir / path.name, "w") as f:
            for row in data[:keep]:
                f.write(" ".join(f"{v:.9f}" if i else f"{v:.9f}" for i, v in enumerate(row)) + "\n")
        if keep != len(data):
            map_id = re.search(r"vo_map(\d+)", path.name).group(1)
            print(f"map {map_id}: {len(data)}포즈 -> {keep}포즈 (첫 도약 이후 {len(data) - keep}포즈 제거)")


if __name__ == "__main__":
    main()
