"""조각난 궤적(지도별 TUM)의 집계를 시험한다.

1) 집계 함수: 손으로 계산한 값과 비교 (프레임 수 가중 RMS, 가장 긴 지도, 제외된 지도).
2) 실제 실행: 기준 궤적을 임의의 Sim3 로 옮긴 조각 3개(긴 것 2개, 짧은 것 1개)로 evaluate_maps.py 를 돌린다.
"""
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

SCRIPTS = Path(__file__).resolve().parent.parent / "scripts"
sys.path.insert(0, str(SCRIPTS))
import evaluate_maps  # noqa: E402


def close(a, b, tol=1e-9):
    assert abs(a - b) < tol, (a, b)


# 1. 집계 함수 --------------------------------------------------------------
maps = [
    {"map_id": 0, "poses": 100, "ate_rmse_m": 0.1, "rpe_rmse_m_per_1m": 0.2},
    {"map_id": 3, "poses": 300, "ate_rmse_m": 0.2, "rpe_rmse_m_per_1m": 0.4},
]
agg = evaluate_maps.aggregate(maps, excluded=[{"map_id": 5, "poses": 7, "reason": "too_short"}], frames=1000, pose_frames=450,
                              times_ms=[1.0] * 95 + [11.0] * 5)
close(agg["ate_weighted_rmse_m"], math.sqrt((100 * 0.01 + 300 * 0.04) / 400))   # 가중 평균이 아니라 가중 RMS
close(agg["rpe_weighted_rmse_m_per_1m"], math.sqrt((100 * 0.04 + 300 * 0.16) / 400))
assert agg["longest_map"] == {"map_id": 3, "poses": 300, "ate_rmse_m": 0.2, "rpe_rmse_m_per_1m": 0.4}, agg
close(agg["pose_ratio"], 0.45)
assert agg["maps_total"] == 3 and agg["maps_evaluated"] == 2 and agg["poses_evaluated"] == 400, agg
assert agg["excluded_maps"] == [{"map_id": 5, "poses": 7, "reason": "too_short"}], agg
close(agg["time_ms_mean"], 1.5)
close(agg["time_ms_p95"], float(np.percentile([1.0] * 95 + [11.0] * 5, 95)))

empty = evaluate_maps.aggregate([], excluded=[{"map_id": 0, "poses": 3, "reason": "too_short"}], frames=10, pose_frames=3, times_ms=[1.0])
assert empty["ate_weighted_rmse_m"] is None and empty["longest_map"] is None, empty   # 죽지 않는다
assert empty["maps_total"] == 1 and empty["maps_evaluated"] == 0, empty

# 2. 실제 실행 ---------------------------------------------------------------
def rot_z(a):
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


def write_map(path, rows, scale, angle, shift, noise, seed):
    """기준 궤적 조각을 Sim3 로 옮기고 잡음을 더해 TUM 으로 쓴다. (지도마다 world 와 스케일이 다르다)"""
    out = rows.copy()
    out[:, 1:4] = scale * (rows[:, 1:4] @ rot_z(angle).T) + shift
    out[:, 1:4] += np.random.default_rng(seed).normal(0, noise, (len(rows), 3))
    np.savetxt(path, out, fmt="%.9f")


with tempfile.TemporaryDirectory() as folder:
    root = Path(folder)
    run_dir = root / "run"
    run_dir.mkdir()
    n = 600
    s = np.linspace(0, 4 * np.pi, n)
    t = 1.0 + np.arange(n) * 0.05
    reference = np.column_stack([t, 2 * np.cos(s), 2 * np.sin(s), 0.3 * np.sin(3 * s),
                                 np.zeros(n), np.zeros(n), np.zeros(n), np.ones(n)])
    np.savetxt(root / "reference.txt", reference, fmt="%.9f")

    write_map(run_dir / "vo_map0.tum", reference[0:200], 0.4, 0.3, [5, 1, 0], 0.0, 1)    # 잡음 없음
    write_map(run_dir / "vo_map1.tum", reference[200:300], 3.0, -1.0, [0, 2, 1], 0.9, 2)  # 짧은 것 (100장), 잡음이 가장 큼
    write_map(run_dir / "vo_map2.tum", reference[300:600], 1.0, 2.0, [-3, 0, 0], 0.05, 3)  # 잡음 0.05m
    write_map(run_dir / "vo_map3.tum", reference[0:10], 1.0, 0.0, [0, 0, 0], 0.0, 4)      # 너무 짧음 (10장)
    write_map(run_dir / "vo_map10.tum", reference[0:12], 1.0, 0.0, [0, 0, 0], 0.0, 5)     # 너무 짧음 (12장), 두 자리 번호

    with (run_dir / "vo_frames.csv").open("w") as f:
        f.write("frame,timestamp_ns,state,has_pose,map_id,map_points,pnp_matches,pnp_inliers,time_ms\n")
        for i in range(1000):
            f.write(f"{i},{i},tracking,{int(i < 610)},0,0,0,0,{2.0 if i < 990 else 20.0}\n")

    out = root / "out"
    subprocess.run([sys.executable, SCRIPTS / "evaluate_maps.py", run_dir, "--reference", root / "reference.txt",
                    "--out", out, "--min-poses", "50"], check=True, stdout=subprocess.DEVNULL)
    summary = json.loads((out / "summary.json").read_text())

    assert summary["maps_total"] == 5 and summary["maps_evaluated"] == 3, summary
    # 지도 번호는 숫자 순서 (문자열 순서면 10 이 3 보다 앞선다)
    assert summary["excluded_maps"] == [{"map_id": 3, "poses": 10, "reason": "too_short"},
                                        {"map_id": 10, "poses": 12, "reason": "too_short"}], summary
    assert summary["poses_evaluated"] == 600, summary
    close(summary["pose_ratio"], 0.61)
    assert summary["longest_map"]["map_id"] == 2 and summary["longest_map"]["poses"] == 300, summary
    assert summary["longest_map"]["ate_rmse_m"] > 0.03, summary            # 잡음 0.05m 가 보인다
    per_map = {m["map_id"]: m for m in summary["maps"]}
    assert per_map[0]["ate_rmse_m"] < 1e-6, per_map                          # Sim3 정렬이 지도마다 따로 된다 (스케일 0.4, 회전, 이동)
    assert per_map[1]["ate_rmse_m"] > per_map[2]["ate_rmse_m"], per_map      # 가장 긴 지도가 ATE 가 가장 큰 것은 아니다
    assert [m["map_id"] for m in summary["maps"]] == [0, 1, 2], summary
    expected = math.sqrt((200 * per_map[0]["ate_rmse_m"] ** 2 + 100 * per_map[1]["ate_rmse_m"] ** 2
                          + 300 * per_map[2]["ate_rmse_m"] ** 2) / 600)
    close(summary["ate_weighted_rmse_m"], expected, 1e-9)
    close(summary["time_ms_mean"], (990 * 2.0 + 10 * 20.0) / 1000)
    assert (out / "summary.md").exists() and (out / "map2" / "trajectory_map.png").exists()

    # 3. 포즈 수는 충분하지만 기준 궤적이 1m 도 안 움직인 지도는 RPE 쌍이 비어 evaluate.py 가 실패한다.
    #    실제 V1_01 에서 43장짜리 지도가 이랬다. 조용히 버리지 않고 이유와 함께 제외 목록에 남긴다.
    out2 = root / "out2"
    done = subprocess.run([sys.executable, SCRIPTS / "evaluate_maps.py", run_dir, "--reference", root / "reference.txt",
                           "--out", out2, "--min-poses", "5"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    assert done.returncode == 0, "일부 지도의 평가가 실패해도 나머지는 평가한다"
    summary2 = json.loads((out2 / "summary.json").read_text())
    failed = {m["map_id"]: m["reason"] for m in summary2["excluded_maps"]}
    assert failed == {3: "eval_failed", 10: "eval_failed"}, summary2
    assert summary2["maps_evaluated"] == 3, summary2
    assert "eval_failed" in (out2 / "summary.md").read_text()

    # 4. 평가에 성공한 지도가 하나도 없는데 평가가 실패한 지도가 있으면 오류로 끝낸다 (evo 가 없는 경우 등을 숨기지 않는다).
    only_bad = root / "only_bad"
    only_bad.mkdir()
    (only_bad / "vo_frames.csv").write_text((run_dir / "vo_frames.csv").read_text())
    (only_bad / "vo_map3.tum").write_text((run_dir / "vo_map3.tum").read_text())
    done = subprocess.run([sys.executable, SCRIPTS / "evaluate_maps.py", only_bad, "--reference", root / "reference.txt",
                           "--out", root / "out3", "--min-poses", "5"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    assert done.returncode != 0, "성공한 지도가 없고 실패가 있으면 비정상 종료"
print("ok")
