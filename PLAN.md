# PLAN: 단안 Visual Odometry 직접 구현

상태: **승인됨 (2026-12-14)** / 기준: 승인된 `PRD.md` (2026-12-14)
담당 표기: `사용자` 직접 작성 / `Claude` AI 도구로 작성 후 사용자 검토

## Phase 개요

| Phase | 목표 | 관련 FR | 상태 | 승인일 |
|---|---|---|---|---|
| 1 (~12/19) | 입력과 평가 기반, 특징점 추적 | FR-001, 002, 005 | IN_PROGRESS | |
| 2 (~12/23) | 2-view 초기화 | FR-003 | TODO | |
| 3 (~12/28) | PnP와 지도 갱신으로 전체 궤적 | FR-004 | TODO | |
| 4 (~12/31) | 3회 평가, 실패 분석, README | FR-005 | TODO | |
| 5 (1월) | Local BA, ORB-SLAM3 단안 비교 | FR-006, 007 | TODO | |

날짜는 목표이며 하루 3시간 이하 기준. 12/31까지의 범위는 Phase 1~4.

## Phase 1. 입력과 평가 기반, 특징점 추적
- 목표: 영상을 읽고 특징점을 추적하며, 궤적을 평가할 수단을 먼저 갖춘다.
- 완료 조건:
  1. clean build와 자동 시험이 통과한다.
  2. V1_01의 2912장을 시각순으로 누락 없이 읽는다.
  3. 정답을 알고 있는 궤적을 평가 스크립트에 넣으면 ATE가 0에 가깝게 나온다.
  4. 전체 시퀀스의 프레임별 추적점 수가 파일로 남고, 추적 영상을 확인할 수 있다.

### T1-1 프로젝트 뼈대  [DONE]
- 관련: 환경 구축
- 선행: 없음
- 담당: Claude
- 작업: git 초기화, CMake(C++17), 폴더 구조, `.gitignore`(데이터셋 제외), OpenCV/Eigen 연결. Ceres는 Phase 5에서 설치
- 검증(Claude): clean build, 빈 자동 시험(`ctest`) 실행
- 결과 (2026-12-14): **PASS**. `build/` 삭제 후 구성과 빌드 성공, `ctest` 1/1 통과 (g++ 13.3.0, cmake 3.28.3, OpenCV 4.6, Eigen 3.4)

### T1-2 데이터 로더와 왜곡 보정  [DONE]
- 관련: FR-001
- 선행: T1-1
- 담당: Claude (사용자 검토)
- 작업: `cam0/data.csv`, `sensor.yaml` 읽기, 왜곡 보정, 오류 시 경로 출력 후 종료
- 검증(Claude): 2912장, 시각 증가 확인, 없는 경로를 넣었을 때의 동작
- 검증(사용자): 보정 전후 영상 육안 확인
- 결과 (2026-12-14): Claude 검증 **PASS** (V1_01 2912장 전부 읽음, 시각 중복 없이 증가, 145.55초. 없는 경로는 경로를 출력하고 종료 코드 1. `ctest` 2/2). 사용자 검증(보정 전후 영상 육안 확인) **PASS** (2026-12-19)

### T1-3 평가 스크립트  [DONE]
- 관련: FR-005
- 선행: T1-1
- 담당: Claude (사용자 검토)
- 작업: TUM 형식 저장, ground truth 변환(body 좌표 → cam0, `T_BS` 적용), evo로 Sim3 ATE/RPE와 궤적 그림. evo 설치 환경 확인
- 검증(Claude): 정답 궤적 입력과, 크기를 바꾼 정답 궤적 입력에서 ATE가 0에 가까움
- 검증(사용자): ATE, RPE, Sim3 정렬이 무엇인지 설명
- 결과 (2026-12-14): Claude 검증 **PASS**. 합성 궤적 시험(그대로/크기 변경은 ATE < 1e-6m, 잡음 추가는 > 0.03m), V1_01 ground truth를 절반 크기로 줄여 넣었을 때 ATE 3.4e-6m, `ctest` 4/4. 사용자 검증 **PASS** (ATE/RPE, Sim3 정렬, `T_BS`를 설명)
- 구성: evo 1.38.3은 프로젝트 `.venv` (`requirements.txt`). C++ TUM 저장은 `TrajectoryWriter`, 평가는 `scripts/gt_to_tum.py`, `scripts/evaluate.py`

### T1-4 특징점 추적  [DONE]
- 관련: FR-002
- 선행: T1-2
- 담당: 사용자 (Claude 설명과 리뷰)
- 작업: 특징점 검출, KLT 추적, 이상치 제거, 부족할 때 보충
- 검증(Claude): 빌드, 알려진 만큼 평행 이동한 영상에서 추적 오차 확인, 전체 시퀀스 실행
- 검증(사용자): 추적 영상 육안 확인
- 진행 (2026-12-19): 검출/KLT/앞뒤 검사/보충을 `FeatureTracker`(`src/feature_tracker.cpp`)로 구현 (사용자 작성).
  전체 2912장 추적과 프레임별 개수 CSV(`results/track_counts.csv`) 저장 완료.
  합성 영상 시험(`feature_tracker_test`, (3, 2)px 이동, 허용 0.5px) PASS. 
  추적 영상 `results/tracking.mp4` 저장 (`videoio` 추가, 사용자 승인). 사용자 육안 확인 **PASS** (2026-12-19).

## 회귀 시험 목록
| ID | Task | 시험 방법 | 주체 | 관련 파일/모듈 | 상태 | 마지막 확인(날짜, 커밋) |
|---|---|---|---|---|---|---|
| R-01 | T1-1 | `rm -rf build && cmake -S . -B build && cmake --build build && ctest --test-dir build` | Claude | `CMakeLists.txt`, `tests/` | PASS | 2026-12-19, T1-4 작업 (5/5) |
| R-02 | T1-2 | `./build/check_dataset ~/datasets/euroc/V1_01_easy`: 2912장, 종료 코드 0 | Claude | `src/euroc_dataset.cpp`, `apps/check_dataset.cpp` | PASS | 2026-12-19, T1-4 작업 |
| R-03 | T1-3 | `ctest --test-dir build -R evaluate` (`.venv` 필요) | Claude | `scripts/`, `tests/evaluate_test.py`, `requirements.txt` | PASS | 2026-12-19, T1-4 작업 |
| R-04 | T1-4 | `ctest --test-dir build -R feature_tracker`: 합성 (3, 2)px 이동 영상에서 모든 점이 0.5px 이내로 일치, 80% 이상 생존 | Claude | `src/feature_tracker.cpp`, `tests/feature_tracker_test.cpp` | PASS | 2026-12-19, T1-4 작업 |

## 승인 기록
| 날짜 | 대상 | 결정 | 코멘트 |
|---|---|---|---|
| 2026-12-14 | PRD | 승인 | |
| 2026-12-14 | PLAN (Phase 개요, Phase 1 Task) | 승인 | |
