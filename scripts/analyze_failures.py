#!/usr/bin/env python3
"""run_vo 의 결과(vo_frames.csv, vo_log.txt)와 기준 궤적으로 실패 원인을 집계한다. (분석 전용, 개선 아님)

  .venv/bin/python scripts/analyze_failures.py results/eval/run --reference results/eval/gt_cam0.txt

다루는 질문:
  1. 키프레임이 새 지도점을 못 더하는 이유 (후보가 없음 / 삼각각 / 재투영 / 깊이)
  2. PnP 실패 직전의 상태와 종류 (대응 부족 / inlier 부족), 실패 프레임의 움직임과 밝기 변화
  3. 지도 나이에 따른 PnP inlier 비율
"""
import argparse
import csv
import math
import re
import statistics as st
from pathlib import Path

import numpy as np


def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_deg(Ra, Rb):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(Ra.T @ Rb) - 1) / 2))))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--reference", type=Path, required=True)
    parser.add_argument("--min-inliers", type=int, default=20, help="PnPConfig::min_inliers 와 같은 값")
    args = parser.parse_args()

    rows = list(csv.DictReader((args.run_dir / "vo_frames.csv").open()))
    by = {int(r["frame"]): r for r in rows}
    gt = np.loadtxt(args.reference)
    ts = {f: int(r["timestamp_ns"]) for f, r in by.items()}

    def gt_pose(frame):
        i = int(np.argmin(np.abs(gt[:, 0] - ts[frame] / 1e9)))
        return gt[i, 1:4], quat_to_R(gt[i, 4:8])

    ev = {}
    for line in (args.run_dir / "vo_log.txt").read_text(encoding="utf-8").splitlines():
        m = re.match(r"frame (\d+) \(map (-?\d+)\): (.*)", line)
        if m:
            ev[int(m.group(1))] = (int(m.group(2)), m.group(3))

    # --- 1. 키프레임 ---------------------------------------------------------------------------
    pairs, last = [], {}
    for f in sorted(ev):
        mid, text = ev[f]
        if text.startswith("init: 성공"):
            last[mid] = f
        elif text.startswith("키프레임"):
            if mid in last:
                pairs.append((last[mid], f))
            last[mid] = f
    num = lambda r, k: int(r[k])
    kf = [by[b] for _, b in pairs]
    zero = [r for r in kf if num(r, "tri_added") == 0]
    no_cand = [r for r in zero if num(r, "tri_candidates") == 0]
    tot = lambda k, rs: sum(num(r, k) for r in rs)
    print("[1] 키프레임이 지도를 키우는가")
    print(f"  키프레임 {len(kf)}개 중 새 점 +0 인 것 {len(zero)}개 ({100 * len(zero) / len(kf):.0f}%)")
    print(f"    후보 자체가 없음 {len(no_cand)}개 / 후보는 있었으나 전부 탈락 {len(zero) - len(no_cand)}개")
    cand = tot("tri_candidates", kf)
    print(f"  전체 후보 {cand}개 중 추가 {tot('tri_added', kf)} ({100 * tot('tri_added', kf) / cand:.0f}%), 탈락: 삼각각 {tot('tri_rej_angle', kf)} "
          f"({100 * tot('tri_rej_angle', kf) / cand:.0f}%), 재투영 {tot('tri_rej_reproj', kf)}, 깊이 {tot('tri_rej_depth', kf)}")

    def motion(a, b):
        pa, Ra = gt_pose(a)
        pb, Rb = gt_pose(b)
        return float(np.linalg.norm(pb - pa)), rot_deg(Ra, Rb)

    groups = {"추가 10개 이상": [], "후보 있으나 80% 이상 삼각각 탈락": []}
    for a, b in pairs:
        r = by[b]
        if num(r, "tri_added") >= 10:
            groups["추가 10개 이상"].append(motion(a, b))
        elif num(r, "tri_candidates") > 0 and num(r, "tri_rej_angle") >= 0.8 * num(r, "tri_candidates"):
            groups["후보 있으나 80% 이상 삼각각 탈락"].append(motion(a, b))
    for name, v in groups.items():
        print(f"  {name}: n={len(v)}, 키프레임 사이 기선 중앙값 {st.median(x[0] for x in v):.3f} m, 회전 중앙값 {st.median(x[1] for x in v):.2f}°")
    print("  (기준 궤적 GT 로 잰 값. 기선이 절반이면 같은 시차에서도 삼각각이 작다)")
    meaning = [num(by[b], "pnp_matches") / max(num(by[b], "tracked_points"), 1) for _, b in pairs]
    zc = [num(r, "pnp_matches") / max(num(r, "tracked_points"), 1) for r in no_cand]
    print(f"  추적 점 중 이미 지도점인 비율: 후보 0 인 키프레임 중앙값 {st.median(zc):.2f}, 전체 키프레임 중앙값 {st.median(meaning):.2f}")

    # --- 2. PnP 실패 ---------------------------------------------------------------------------
    fails = [f for f in sorted(ev) if ev[f][1].startswith("pnp 실패")]
    bright = {f: float(r["mean_brightness"]) for f, r in by.items()}
    d_bright = np.abs(np.diff([bright[f] for f in sorted(by)]))
    print(f"\n[2] PnP 실패 {len(fails)}회")
    kinds = {"inlier 부족 (대응은 충분)": [], "대응 급감 (한 프레임에 절반 이하)": [], "대응 부족 (서서히)": []}
    for f in fails:
        m, prev = num(by[f], "pnp_matches"), num(by[f - 1], "pnp_matches")
        if m >= args.min_inliers:
            kinds["inlier 부족 (대응은 충분)"].append(f)
        elif m <= 0.5 * prev:
            kinds["대응 급감 (한 프레임에 절반 이하)"].append(f)
        else:
            kinds["대응 부족 (서서히)"].append(f)
    ang_all = []
    for f in range(1, len(rows)):
        ang_all.append(rot_deg(gt_pose(f - 1)[1], gt_pose(f)[1]))
    for name, fs in kinds.items():
        if not fs:
            continue
        ang = [rot_deg(gt_pose(f - 1)[1], gt_pose(f)[1]) for f in fs]
        pct = [100 * np.mean(d_bright > d_bright[f - 1]) for f in fs]
        print(f"  {name}: {len(fs)}회  프레임 {fs}")
        print(f"    회전속도 중앙값 {st.median(ang):.2f}°/장 (전체 {st.median(ang_all):.2f}),  직전 대비 밝기 변화 중앙값 {st.median(d_bright[f - 1] for f in fs):.1f} "
              f"(전체 중앙값 {np.median(d_bright):.2f}), 실패 프레임보다 밝기 변화가 큰 프레임 비율 중앙값 {st.median(pct):.1f}%")

    # --- 3. 지도 나이별 inlier 비율 --------------------------------------------------------------
    init_frame = {mid: f for f, (mid, text) in ev.items() if text.startswith("init: 성공")}
    print("\n[3] 지도 나이(초기화 후 프레임 수)별 PnP inlier/대응 비율")
    for lo, hi in [(1, 10), (11, 30), (31, 60), (61, 120), (121, 250), (251, 700)]:
        rs = [num(r, "pnp_inliers") / num(r, "pnp_matches") for r in rows
              if r["has_pose"] == "1" and num(r, "pnp_matches") > 0 and lo <= int(r["frame"]) - init_frame.get(int(r["map_id"]), 10 ** 9) <= hi]
        if rs:
            print(f"  {lo:3d}~{hi:3d}장: n={len(rs):4d}  중앙값 {st.median(rs):.2f}  p25 {np.percentile(rs, 25):.2f}")
    ages = [f - init_frame[ev[f][0]] for f in fails if ev[f][0] in init_frame]
    print(f"  실패 시점의 지도 나이: 중앙값 {st.median(ages):.0f}장")
    print("  (마지막 구간은 오래 살아남은 건강한 지도만 남는 생존 편향이 있다)")


if __name__ == "__main__":
    main()
