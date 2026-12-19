# mono_vo

단안 카메라 영상만으로 카메라 궤적을 추정하는 Visual Odometry(VO)를 **C++로 직접 구현**하는 프로젝트입니다.
공개 데이터셋 [EuRoC MAV](https://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets) `V1_01_easy`의 cam0 영상만 사용합니다. (IMU, 루프 클로저, ROS 2는 범위 밖)

## 현재 상태 (2026-12-19)

| 단계 | 내용 | 상태 |
|---|---|---|
| 입력과 평가 기반 | EuRoC 로더, 왜곡 보정, TUM 궤적 저장, evo 평가 스크립트 | 완료 |
| 특징점 추적 | Shi-Tomasi 검출, KLT 추적, 앞뒤 검사, 보충 | 완료 |
| 2-view 초기화 | Essential matrix, 상대 자세 | 예정 |
| PnP와 지도 갱신 | 자세 추정, 삼각측량, 전체 궤적 | 예정 |
| 평가와 실패 분석 | ATE/RPE 측정, 실패 구간 분석 | 예정 |
| Local BA, ORB-SLAM3 단안 비교 | | 선택 (1월) |

**아직 궤적을 추정하지 못합니다.** 지금 구현된 것은 특징점 추적까지이고, VO의 정확도(ATE/RPE) 결과는 아직 없습니다.

## 특징점 추적

![추적 예시](docs/tracking_example.png)

왼쪽은 정상 추적 중인 프레임(초록: 이어서 추적된 점), 오른쪽은 카메라가 갑자기 움직여 대부분 놓친 뒤 새로 채운 프레임(빨강: 새로 보충된 점)입니다.

동작은 다음과 같습니다.
1. `goodFeaturesToTrack`으로 코너를 최대 200개 뽑습니다.
2. `calcOpticalFlowPyrLK`로 다음 영상에서 점을 찾습니다.
3. 찾은 점을 거꾸로 추적해 원래 자리에서 1px 넘게 어긋나면 버립니다. (`status`가 1이어도 틀리게 추적했을 수 있기 때문입니다)
4. 점이 100개 아래로 줄면, 기존 점 주변을 마스크로 막고 새 코너로 200개까지 채웁니다.

V1_01_easy 전체 2912장에서 실행한 결과(이 PC 기준)입니다.

| 항목 | 값 |
|---|---|
| 처리 시간 | 약 9초 (영상 저장 전, CSV만 기록할 때) |
| 보충 전 평균 추적 개수 | 약 131 |
| 보충이 일어난 프레임 | 154장 |
| 보충 후에도 100개 미만인 프레임 | 4장 |
| 추적 개수가 30 미만으로 떨어진 프레임 | 5장 (797, 1016, 1763, 1817, 2075번) |

빠른 카메라 움직임에서 점을 대량으로 놓치는 구간이 있고, 이 구간은 이후 포즈 추정에서 불안정할 수 있습니다. 실패 분석에서 다룰 예정입니다.

### 검증
- 합성 영상 시험: 같은 영상을 (3, 2)px 옮긴 영상을 만들어 넣으면, 추적된 점이 모두 0.5px 이내로 그만큼 이동합니다. 일부러 기대값을 틀리게 하면 시험이 실패하는 것도 확인했습니다. (`tests/feature_tracker_test.cpp`)
- 평가 스크립트 시험: ground truth를 그대로, 또는 크기만 바꿔 넣으면 ATE가 0에 가깝고(크기 0.5배에서 3.4e-6 m), 잡음을 넣으면 커집니다.

## 빌드와 실행

필요한 것: C++17, CMake 3.22+, OpenCV 4, Eigen 3. 평가는 Python 3 가상환경이 필요합니다.

```bash
cmake -S . -B build && cmake --build build
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt   # 평가 시험용 (evo)
ctest --test-dir build                                                # 5개 시험

./build/check_dataset <EuRoC>/V1_01_easy     # 입력 확인 (2912장)
./build/track <EuRoC>/V1_01_easy             # results/track_counts.csv, results/tracking.mp4
```

데이터셋은 저장소에 포함하지 않습니다. `<EuRoC>/V1_01_easy` 아래에 `mav0/`가 있어야 합니다.

## 구조

```
include/mono_vo/   euroc_dataset, trajectory_writer, feature_tracker
src/               구현
apps/              check_dataset, track
tests/             smoke, dataset, trajectory, evaluate, feature_tracker
scripts/           gt_to_tum.py, evaluate.py (evo 기반 ATE/RPE)
PRD.md, PLAN.md    요구사항과 작업 계획
```

## 만든 사람과 AI 사용

- 직접 작성: 특징점 추적(`src/feature_tracker.cpp`, `tests/feature_tracker_test.cpp`의 핵심 부분). 이후 2-view 초기화, PnP, 지도 관리도 직접 작성합니다.
- AI(Claude Code)의 도움: 빌드 설정, EuRoC 로더, 궤적 저장, 평가 스크립트, 개념 설명, 코드 리뷰. 추적 코드는 빈칸을 단계별로 채우는 방식으로 쓰고 리뷰를 받았습니다.
