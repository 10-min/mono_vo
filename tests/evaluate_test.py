"""정답을 알고 있는 궤적으로 gt_to_tum.py 와 evaluate.py 를 시험한다."""
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

SCRIPTS = Path(__file__).resolve().parent.parent / "scripts"
# cam 은 body 에서 z 축으로 90도 돌고 (1, 0, 0) 만큼 떨어져 있다.
SENSOR = """T_BS:
  data: [0.0, -1.0, 0.0, 1.0,
         1.0, 0.0, 0.0, 0.0,
         0.0, 0.0, 1.0, 0.0,
         0.0, 0.0, 0.0, 1.0]
"""


def run(*args):
    subprocess.run([sys.executable, *map(str, args)], check=True, stdout=subprocess.DEVNULL)


def evaluate(root, reference, rows, name):
    estimate = root / f"{name}.txt"
    np.savetxt(estimate, rows, fmt="%.9f")
    run(SCRIPTS / "evaluate.py", reference, estimate, "--out", root / name, "--times", root / "times.csv")
    return json.loads((root / name / "summary.json").read_text())


with tempfile.TemporaryDirectory() as folder:
    root = Path(folder)
    cam = root / "mav0" / "cam0"
    truth = root / "mav0" / "state_groundtruth_estimate0"
    cam.mkdir(parents=True)
    truth.mkdir()
    (cam / "sensor.yaml").write_text(SENSOR)
    s = np.linspace(0, 2 * np.pi, 200)
    with (truth / "data.csv").open("w") as f:
        f.write("#header\n")
        for i, a in enumerate(s):
            # body 는 회전 없이 원을 그리며 오르내린다.
            f.write(f"{10**9 + i * 5 * 10**7},{2*np.cos(a)},{2*np.sin(a)},{0.3*np.sin(3*a)},1,0,0,0\n")
    (root / "times.csv").write_text("frame,time_ms\n0,10\n1,30\n")

    reference = root / "reference.txt"
    run(SCRIPTS / "gt_to_tum.py", root, reference)
    rows = np.loadtxt(reference)
    np.testing.assert_allclose(rows[0, 1:4], [3, 0, 0], atol=1e-8)
    np.testing.assert_allclose(np.abs(rows[0, 4:]), [0, 0, np.sqrt(0.5), np.sqrt(0.5)], atol=1e-8)

    same = evaluate(root, reference, rows, "same")
    assert same["ate_rmse_m"] < 1e-6 and same["rpe_rmse_m_per_1m"] < 1e-6, same
    assert same["poses"] == 200 and same["time_ms_mean"] == 20, same

    scaled = rows.copy()
    scaled[:, 1:4] = scaled[:, 1:4] * 0.37 + [5, -2, 1]
    result = evaluate(root, reference, scaled, "scaled")
    assert result["ate_rmse_m"] < 1e-6 and result["rpe_rmse_m_per_1m"] < 1e-6, result

    noisy = rows.copy()
    noisy[:, 1:4] += np.random.default_rng(0).normal(0, 0.05, (len(rows), 3))
    result = evaluate(root, reference, noisy, "noisy")
    assert result["ate_rmse_m"] > 0.03, result
print("ok")
