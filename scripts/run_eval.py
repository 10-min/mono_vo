#!/usr/bin/env python3
"""명령 하나로 V1_01 평가: run_vo 실행 -> 지도별 ATE/RPE -> 한 표.

  .venv/bin/python scripts/run_eval.py ~/datasets/euroc/V1_01_easy --out results/eval

결과: <out>/run/ (프레임별 CSV, 로그, 지도별 TUM), <out>/map<k>/ (궤적 그림), <out>/summary.json, <out>/summary.md
"""
import argparse
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("sequence_dir", type=Path)
    parser.add_argument("--out", type=Path, default=ROOT / "results" / "eval")
    parser.add_argument("--run-vo", type=Path, default=ROOT / "build" / "run_vo")
    parser.add_argument("--min-poses", type=int, default=30)
    parser.add_argument("--ba", action="store_true", help="키프레임마다 Local BA 를 돌린다 (기본은 끔)")
    args = parser.parse_args()

    if not args.run_vo.exists():
        sys.exit(f"error: {args.run_vo} 가 없다. 먼저 빌드한다: cmake -S . -B build && cmake --build build")
    args.out.mkdir(parents=True, exist_ok=True)
    run_dir = args.out / "run"
    reference = args.out / "gt_cam0.txt"
    if not reference.exists():
        subprocess.run([sys.executable, str(ROOT / "scripts" / "gt_to_tum.py"), str(args.sequence_dir), str(reference)],
                       check=True)
    subprocess.run([str(args.run_vo), str(args.sequence_dir), str(run_dir)] + (['--ba'] if args.ba else []), check=True)
    subprocess.run([sys.executable, str(ROOT / "scripts" / "evaluate_maps.py"), str(run_dir), "--reference", str(reference),
                    "--out", str(args.out), "--min-poses", str(args.min_poses)], check=True)


if __name__ == "__main__":
    main()
