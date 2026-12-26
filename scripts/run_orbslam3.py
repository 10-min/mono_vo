#!/usr/bin/env python3
"""ORB-SLAM3 단안(IMU 없음)을 V1_01 에 돌려 궤적을 TUM 으로 저장한다 (FR-007 비교용).

ORB-SLAM3 는 이 저장소에 포함하지 않는다. 별도로 내려받아 빌드해 둔 폴더를 --orbslam3 로 준다 (PLAN.md T5-4 참고).
루프 클로저와 지도 병합은 설정 파일의 `loopClosing: 0` 으로 끈다 (ORB-SLAM3 에 있는 옵션, 코드 수정 아님).
`--loop` 를 주면 켠 채로 돌린다 (참고용).

  python scripts/run_orbslam3.py ~/datasets/euroc/V1_01_easy --orbslam3 ~/third_party/ORB_SLAM3 --out results/orbslam3_noloop
결과: <out>/orbslam3.tum (모든 프레임), <out>/orbslam3_kf.tum (키프레임), <out>/stdout.txt, <out>/settings.yaml
track_times_ms.csv 는 mono_euroc 에 프레임별 tracking 시간 저장 코드를 넣은 경우에만 생긴다 (PLAN.md T5-4).
"""
import argparse
import os
import subprocess
import sys
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("sequence_dir", type=Path)
    parser.add_argument("--orbslam3", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--loop", action="store_true", help="루프 클로저를 켠다 (기본은 끔)")
    parser.add_argument("--timestamps", type=Path, help="기본값: <orbslam3>/Examples/Monocular/EuRoC_TimeStamps/V101.txt")
    args = parser.parse_args()

    root = args.orbslam3.resolve()
    exe = root / "Examples" / "Monocular" / "mono_euroc"
    vocab = root / "Vocabulary" / "ORBvoc.txt"
    settings_src = root / "Examples" / "Monocular" / "EuRoC.yaml"
    timestamps = args.timestamps or root / "Examples" / "Monocular" / "EuRoC_TimeStamps" / "V101.txt"
    for path in (exe, vocab, settings_src, timestamps):
        if not path.exists():
            sys.exit(f"error: {path} 가 없다 (ORB-SLAM3 를 빌드했는지, Vocabulary/ORBvoc.txt 를 풀었는지 확인)")

    args.out = args.out.resolve()
    args.out.mkdir(parents=True, exist_ok=True)
    settings = args.out / "settings.yaml"
    text = settings_src.read_text()
    if not args.loop:
        text = text.rstrip("\n") + "\n\nloopClosing: 0\n"
    settings.write_text(text)

    libs = [root / "lib", root / "Thirdparty" / "DBoW2" / "lib", root / "Thirdparty" / "g2o" / "lib",
            Path.home() / "third_party" / "Pangolin" / "build"]
    env = {**os.environ, "LD_LIBRARY_PATH": ":".join(str(p) for p in libs) + ":" + os.environ.get("LD_LIBRARY_PATH", "")}
    # mono_euroc 는 마지막 인자를 출력 이름으로 쓰고, 현재 폴더에 f_<이름>.txt, kf_<이름>.txt 를 쓴다.
    with open(args.out / "stdout.txt", "w") as log:
        subprocess.run([str(exe), str(vocab), str(settings), str(args.sequence_dir), str(timestamps), "orbslam3"],
                       cwd=args.out, env=env, stdout=log, stderr=subprocess.STDOUT, check=True)
    # SaveTrajectoryEuRoC 는 시각을 나노초 단위 실수로 쓴다. TUM 은 초 단위다.
    for src, dst in (("f_orbslam3.txt", "orbslam3.tum"), ("kf_orbslam3.txt", "orbslam3_kf.tum")):
        lines = []
        for line in (args.out / src).read_text().splitlines():
            fields = line.split()
            if len(fields) == 8:
                fields[0] = f"{float(fields[0]) * 1e-9:.9f}"
                lines.append(" ".join(fields))
        (args.out / dst).write_text("\n".join(lines) + "\n")
        (args.out / src).unlink()
    print(f"저장: {args.out / 'orbslam3.tum'}")


if __name__ == "__main__":
    main()
