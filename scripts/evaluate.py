#!/usr/bin/env python3
"""Sim3 정렬 ATE, 1m 구간 RPE, 궤적 그림, 처리 시간을 한 번에 구한다.

단안 VO 는 스케일을 알 수 없으므로 크기까지 맞춘 뒤(-as) 비교한다.
"""
import argparse
import csv
import json
import os
import subprocess
import sys
import zipfile
from pathlib import Path

import numpy as np


def run_evo(tool, reference, estimate, result_zip, extra):
    result_zip.unlink(missing_ok=True)  # 있으면 evo 가 덮어쓸지 물어본다.
    command = [str(Path(sys.executable).parent / tool), "tum", str(reference), str(estimate),
               "-as", "--save_results", str(result_zip), "--silent", "--no_warnings", *extra]
    subprocess.run(command, check=True, env={**os.environ, "MPLBACKEND": "Agg"})
    with zipfile.ZipFile(result_zip) as archive:
        return json.loads(archive.read("stats.json"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path, help="ground truth (TUM)")
    parser.add_argument("estimate", type=Path, help="추정 궤적 (TUM)")
    parser.add_argument("--out", type=Path, required=True, help="결과 폴더")
    parser.add_argument("--times", type=Path, help="time_ms 열이 있는 CSV")
    args = parser.parse_args()

    args.out.mkdir(parents=True, exist_ok=True)
    plot = args.out / "trajectory.png"
    for old in args.out.glob("trajectory*.png"):
        old.unlink()
    ate = run_evo("evo_ape", args.reference, args.estimate, args.out / "ate.zip",
                  ["--save_plot", str(plot), "--plot_mode", "xy"])
    rpe = run_evo("evo_rpe", args.reference, args.estimate, args.out / "rpe.zip",
                  ["-d", "1", "-u", "m", "--pairs_from_reference"])

    summary = {
        "poses": sum(1 for line in args.estimate.read_text().splitlines() if line.strip()),
        "ate_rmse_m": ate["rmse"],
        "rpe_rmse_m_per_1m": rpe["rmse"],
    }
    if args.times:
        with args.times.open() as f:
            times = [float(row["time_ms"]) for row in csv.DictReader(f)]
        summary["time_ms_mean"] = float(np.mean(times))
        summary["time_ms_p95"] = float(np.percentile(times, 95))

    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
