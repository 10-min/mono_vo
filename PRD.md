# PRD: 단안 Visual Odometry 직접 구현

상태: **승인 (2026-12-14)**
표기: `확정` 사용자가 결정 / `가정` 임시 설정 / `미결정` 추가 결정 필요 / `실측 필요`

## 1. Overview
- **목적**: 단안 영상으로 카메라 궤적을 추정하는 VO를 직접 구현하고, 공개 데이터셋에서 정확도와 처리 시간을 측정한다.
- **해결하려는 문제**: SLAM 핵심 알고리즘을 직접 구현한 증거가 없다.
- **결과물**: C++ VO 코드, 평가 스크립트, 결과와 실패 분석을 담은 README.

## 2. Scope
### MVP (`가정`)
EuRoC 영상 입력, 특징점 추적, 2-view 초기화, PnP 자세 추정, 삼각측량과 지도점 관리, 궤적 저장, 평가.

### Out of Scope
IMU 융합, 루프 클로저, 재위치 추정, ROS 2 연동, 실시간 카메라 입력.

### Future Work
Ceres local BA가 MVP에서 끝나지 않으면 1월에 진행. 이후 pose graph, 다른 시퀀스, 실물 로봇 데이터 적용.

## 3. Environment & Constraints
- 기간: 2026-12-31까지, 하루 3시간 이하 (약 50시간) `확정`
- 개발/실행: PC, Ubuntu 24.04, C++17, CMake `가정`
- 라이브러리: OpenCV 4.6, Eigen 3.4 (설치됨), Ceres (설치 필요, FR-006) `가정`
- 데이터: EuRoC V1_01_easy, cam0 2912장, ground truth (PC에 있음) `확정`
- 작성 분담: `가정` 핵심 알고리즘(FR-002~004, 006)은 사용자가 작성. Claude는 빌드 설정, 데이터 로더, 평가 스크립트, 개념 설명, 코드 리뷰

## 4. Functional Requirements
| ID | 이름 | 우선순위 |
|---|---|---|
| FR-001 | 데이터 입력 | Must |
| FR-002 | 특징점 추적 | Must |
| FR-003 | 2-view 초기화 | Must |
| FR-004 | 자세 추정과 지도 갱신 | Must |
| FR-005 | 평가 | Must |
| FR-006 | Local bundle adjustment | Should |
| FR-007 | ORB-SLAM3 단안과 비교 | Could |

### FR-001 데이터 입력
- 입력: EuRoC 폴더. 처리: 영상과 시각, 내부 파라미터를 읽고 왜곡 보정. 출력: 시각순 영상.
- 예외: 파일이 없거나 깨지면 경로를 출력하고 종료.
- 인수 조건: V1_01의 2912장을 시각순으로 누락 없이 읽는다.

### FR-002 특징점 추적
- 처리: 특징점 검출, 프레임 간 추적, 이상치 제거, 부족하면 보충.
- 예외: 추적점이 최소 개수(`실측 필요`) 미만이면 상태를 기록.
- 인수 조건: 프레임별 추적점 수를 파일로 남기고, 추적 영상을 눈으로 확인할 수 있다.

### FR-003 2-view 초기화
- 처리: 시차가 충분한 두 프레임에서 essential matrix(RANSAC)로 상대 자세를 구하고 삼각측량. 스케일은 임의.
- 예외: 시차나 inlier가 부족하면 초기화를 미룬다.
- 인수 조건: 합성 데이터(알려진 자세와 3D점)에서 회전 오차 0.5° 이하, 이동 방향 오차 2° 이하 `가정`.

### FR-004 자세 추정과 지도 갱신
- 처리: 2D-3D 대응으로 PnP(RANSAC), 키프레임에서 새 지도점 삼각측량. 출력: 프레임별 자세.
- 예외: PnP 실패 시 실패를 기록하고 다시 초기화. 조용히 이어 붙이지 않는다.
- 인수 조건: V1_01에서 프레임의 90% 이상 자세를 출력한다 `가정`.

### FR-005 평가
- 처리: 궤적을 TUM 형식으로 저장하고 evo로 ATE/RPE 계산. 단안은 스케일을 알 수 없으므로 Sim3 정렬.
- 인수 조건: 명령 하나로 궤적 그림, ATE RMSE, 처리 시간(mean/p95)이 나온다. 3회 실행 결과를 함께 기록한다.

### FR-006 Local bundle adjustment
- 처리: 최근 키프레임 창의 자세와 지도점을 reprojection error로 최적화.
- 예외: 최적화가 발산하면 결과를 버리고 이전 값을 유지.
- 인수 조건: 같은 입력에서 BA 적용 전후의 ATE와 처리 시간을 표로 남긴다 (개선이 없어도 원인을 기록).

### FR-007 ORB-SLAM3 비교
- 인수 조건: ORB-SLAM3 단안(IMU 없음, 루프 클로저 끔)을 같은 시퀀스, 같은 정렬로 평가해 나란히 적는다. 기존 T1-4 값은 단안+IMU라 직접 비교하지 않는다.

## 5. Non-Functional & Safety
| 구분 | 목표 | 측정 방법 |
|---|---|---|
| 정확도 | ATE RMSE 목표는 `실측 필요` (첫 전체 실행 후 정함) | evo, Sim3 |
| 처리 시간 | 프레임당 p95 50ms 이하 (PC) `가정` | 프레임별 기록 |
| 재현성 | 새 폴더에 clone 후 README 절차로 실행 가능 | 직접 실행 |

## 6. Architecture
```
DatasetLoader → Tracker → Initializer / PoseEstimator → Map → (LocalBA) → TrajectoryWriter → evo
```
| 모듈 | 책임 |
|---|---|
| DatasetLoader | 영상, 파라미터 읽기와 왜곡 보정 |
| Tracker | 특징점 검출과 추적 |
| Initializer / PoseEstimator | 2-view 초기화, PnP |
| Map | 키프레임, 지도점, 관측 |
| LocalBA | 창 최적화 |

선택(`가정`): 추적은 KLT optical flow(연속 영상에서 단순하고 빠름, descriptor matching은 대안), 최적화는 Ceres(SLAM 공고에서 자주 요구, 문서가 충분함).

## 7. Interfaces
입력: EuRoC ASL 폴더와 설정 파일. 출력: TUM 형식 궤적, 프레임별 로그(CSV).

## 8. Error Handling
| 오류 | 동작 |
|---|---|
| 입력 누락/손상 | 경로를 출력하고 종료 |
| 초기화 실패 | 다음 프레임에서 재시도 |
| 추적 상실 | 기록 후 재초기화, 평가에서 끊긴 구간을 명시 |

## 9. Assumptions, Open Questions, Risks
- **가정**: 3절 작성 분담, C++17, KLT, Ceres, 수치 기준.
- **위험**: 50시간에 BA까지는 빠듯하다 → FR-006은 Should. 순수 회전 구간에서 삼각측량 실패, 스케일 drift → 결과에 그대로 기록.

## 10. System Acceptance Criteria
- FR-001~005 충족
- README에 결과표, 궤적 그림, 실패 분석, 본인 작성 범위와 AI 사용 범위가 있다

## 11. Change Log
| 날짜 | 변경 | 사유 |
|---|---|---|
| 2026-12-14 | 초안 작성 | mono-imu 로봇 MVP를 12월 내 완성하기 어려워 데이터셋 프로젝트를 먼저 진행 |
| 2026-12-14 | 사용자 승인 | - |
