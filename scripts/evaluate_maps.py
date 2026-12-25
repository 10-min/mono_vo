#!/usr/bin/env python3
"""run_vo 가 지도(재초기화)마다 따로 저장한 궤적을 지도별로 평가하고 한 표로 합친다.

재초기화마다 world 와 스케일이 새로 정해지므로 궤적 하나로 이어 붙여 평가할 수 없다.
지도마다 Sim3 정렬로 ATE/RPE 를 구하고, 다음을 함께 적는다.
  - 프레임 수(포즈 수)로 가중한 RMS: sqrt(sum(n_i * rmse_i^2) / sum(n_i))  (RMSE 를 합치려면 제곱 평균이 맞다)
  - 가장 긴 지도의 값
  - 자세 출력률, 지도 개수, 평가에서 제외한 짧은 지도, 처리 시간(mean/p95)
"""
import argparse
import csv
import json
import math
import re
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent


def aggregate(maps, excluded, frames, pose_frames, times_ms):
    """maps: 평가한 지도의 summary 목록(map_id, poses, ate_rmse_m, rpe_rmse_m_per_1m)."""
    total_poses = sum(m["poses"] for m in maps)
    summary = {
        "frames": frames,
        "pose_frames": pose_frames,
        "pose_ratio": pose_frames / frames if frames else 0.0,
        "maps_total": len(maps) + len(excluded),
        "maps_evaluated": len(maps),
        "poses_evaluated": total_poses,
        "excluded_maps": excluded,
        "ate_weighted_rmse_m": None,
        "rpe_weighted_rmse_m_per_1m": None,
        "longest_map": None,
        "time_ms_mean": float(np.mean(times_ms)) if times_ms else None,
        "time_ms_p95": float(np.percentile(times_ms, 95)) if times_ms else None,
    }
    if maps:
        for key, name in (("ate_rmse_m", "ate_weighted_rmse_m"), ("rpe_rmse_m_per_1m", "rpe_weighted_rmse_m_per_1m")):
            summary[name] = math.sqrt(sum(m["poses"] * m[key] ** 2 for m in maps) / total_poses)
        longest = max(maps, key=lambda m: m["poses"])
        summary["longest_map"] = {k: longest[k] for k in ("map_id", "poses", "ate_rmse_m", "rpe_rmse_m_per_1m")}
    return summary


def markdown(summary, maps):
    def f(value, unit=""):
        return "-" if value is None else f"{value:.3f}{unit}"

    longest = summary["longest_map"]
    lines = [
        "| 항목 | 값 |", "|---|---|",
        f"| 프레임 / 자세 출력 | {summary['frames']} / {summary['pose_frames']} ({100 * summary['pose_ratio']:.2f}%) |",
        f"| 지도 개수 (평가 / 전체) | {summary['maps_evaluated']} / {summary['maps_total']} |",
        f"| ATE RMSE, 포즈 수 가중 | {f(summary['ate_weighted_rmse_m'], ' m')} |",
        f"| RPE RMSE (1m), 포즈 수 가중 | {f(summary['rpe_weighted_rmse_m_per_1m'], ' m')} |",
        f"| 가장 긴 지도 | {'-' if longest is None else 'map %d, %d장, ATE %.3f m, RPE %.3f m' % (longest['map_id'], longest['poses'], longest['ate_rmse_m'], longest['rpe_rmse_m_per_1m'])} |",
        f"| 처리 시간 mean / p95 | {f(summary['time_ms_mean'], ' ms')} / {f(summary['time_ms_p95'], ' ms')} |",
        "", "| map | 포즈 수 | ATE RMSE (m) | RPE RMSE (m/1m) |", "|---|---|---|---|",
    ]
    for m in maps:
        lines.append(f"| {m['map_id']} | {m['poses']} | {m['ate_rmse_m']:.3f} | {m['rpe_rmse_m_per_1m']:.3f} |")
    if summary["excluded_maps"]:
        reasons = {"too_short": "포즈가 너무 적음", "eval_failed": "평가 실패 (기준 궤적 이동이 1m 미만 등)"}
        lines += ["", "평가에서 제외한 지도:"]
        for m in summary["excluded_maps"]:
            lines.append(f"- map {m['map_id']} ({m['poses']}장): {reasons.get(m['reason'], m['reason'])} [{m['reason']}]")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run_dir", type=Path, help="run_vo 의 출력 폴더 (vo_frames.csv, vo_map*.tum)")
    parser.add_argument("--reference", type=Path, required=True, help="ground truth (TUM)")
    parser.add_argument("--out", type=Path, required=True, help="결과 폴더")
    parser.add_argument("--min-poses", type=int, default=30,
                        help="이보다 포즈가 적은 지도는 평가에서 제외 (가정, 실측 필요)")
    args = parser.parse_args()

    with (args.run_dir / "vo_frames.csv").open() as f:
        rows = list(csv.DictReader(f))
    frames = len(rows)
    pose_frames = sum(1 for r in rows if r["has_pose"] == "1")
    times_ms = [float(r["time_ms"]) for r in rows]

    args.out.mkdir(parents=True, exist_ok=True)
    maps, excluded = [], []
    files = sorted(args.run_dir.glob("vo_map*.tum"), key=lambda p: int(re.search(r"vo_map(\d+)", p.name).group(1)))
    for path in files:
        map_id = int(re.search(r"vo_map(\d+)", path.name).group(1))
        poses = sum(1 for line in path.read_text().splitlines() if line.strip())
        if poses < args.min_poses:
            excluded.append({"map_id": map_id, "poses": poses, "reason": "too_short"})
            continue
        out = args.out / f"map{map_id}"
        done = subprocess.run([sys.executable, str(HERE / "evaluate.py"), str(args.reference), str(path), "--out", str(out)],
                              stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
        if done.returncode != 0:
            # 지도가 짧아 기준 궤적이 1m 도 안 움직이면 RPE 쌍이 비어 실패한다. 버리되 이유를 남긴다.
            last = [line for line in done.stderr.splitlines() if line.strip()][-1:] or ["(메시지 없음)"]
            print(f"warning: map {map_id} 평가 실패: {last[0]}", file=sys.stderr)
            excluded.append({"map_id": map_id, "poses": poses, "reason": "eval_failed"})
            continue
        stats = json.loads((out / "summary.json").read_text())
        maps.append({"map_id": map_id, "poses": stats["poses"], "ate_rmse_m": stats["ate_rmse_m"],
                     "rpe_rmse_m_per_1m": stats["rpe_rmse_m_per_1m"]})

    summary = aggregate(maps, excluded, frames, pose_frames, times_ms)
    summary["maps"] = maps
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    table = markdown(summary, maps)
    (args.out / "summary.md").write_text(table)
    print(table)
    if not maps and any(m["reason"] == "eval_failed" for m in excluded):
        sys.exit("error: 평가에 성공한 지도가 하나도 없다 (evo 가 설치되어 있는지 확인)")


if __name__ == "__main__":
    main()
