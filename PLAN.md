# PLAN: 단안 Visual Odometry 직접 구현

상태: **승인됨 (2026-12-14)** / 기준: 승인된 `PRD.md` (2026-12-14)
담당 표기: `사용자` 직접 작성 / `Claude` AI 도구로 작성 후 사용자 검토

## Phase 개요

| Phase | 목표 | 관련 FR | 상태 | 승인일 |
|---|---|---|---|---|
| 1 (~12/19) | 입력과 평가 기반, 특징점 추적 | FR-001, 002, 005 | DONE | 2026-12-19 |
| 2 (~12/23) | 2-view 초기화 | FR-003 | DONE | 2026-12-20 |
| 3 (~12/28) | PnP와 지도 갱신으로 전체 궤적 | FR-004 | DONE | 2026-12-25 |
| 4 (~12/31) | 3회 평가, 실패 분석, README | FR-005 | IN_PROGRESS | |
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

## Phase 2. 2-view 초기화
- 목표: 추적된 점 대응으로 두 프레임 사이의 상대 자세(R, t)와 3D점을 구한다. 스케일은 임의.
- 완료 조건:
  1. 합성 데이터(알려진 자세와 3D점)에서 회전 오차 0.5° 이하, 이동 방향 오차 2° 이하 `가정`.
  2. 시차나 inlier가 부족하면 초기화를 미루고 이유를 출력한다.
  3. 실제 V1_01 프레임 쌍에서 초기화가 성공하고, inlier 수와 재투영 오차를 확인할 수 있다.
  4. clean build와 자동 회귀 시험이 모두 통과한다.

### T2-1 합성 두 시점 데이터  [DONE]
- 관련: FR-003
- 선행: Phase 1
- 담당: Claude
- 작업: 알려진 R, t와 3D점으로 두 카메라의 2D 대응을 만드는 시험용 도구(`tests/synthetic_scene.hpp`). 잡음과 이상치 비율 지정 가능. 규약: X1 = R X0 + t
- 검증(Claude): 투영 정확도, 에피폴라 제약식 x1ᵀ K⁻ᵀ [t]× R K⁻¹ x0 ≈ 0, 같은 시드는 같은 결과, 잡음과 이상치 개수 확인. 일부러 틀린 규약을 넣으면 시험이 실패하는지
- 결과 (2026-12-19): **PASS**. 에피폴라 잔차 최대 3e-8, 잡음 σ 0.497px (지정 0.5), 이상치 292/1000 (지정 30%). 규약 변이 2종(t 부호 반전, E에 Rᵀ 사용) 모두 시험이 실패함을 확인. `ctest` 6/6

### T2-2 시차 확인  [DONE]
- 관련: FR-003
- 선행: T2-1
- 담당: 사용자
- 작업: 추적된 점의 평균 이동량이 기준 이상인 프레임 쌍 고르기. 정지 구간에서는 미룸
- 검증(Claude): 합성 이동량으로 기준 위아래 판정 시험
- 기준 (`가정`, V1_01 측정 175곳에서 도출): 중앙값 이동량 ≥ 15px, 앞뒤 검사 통과 점 ≥ 50개, 기준 프레임에서 최대 20장 탐색. 정지 구간(약 100번 프레임까지)은 20장 뒤에도 1px 미만
- 결과 (2026-12-19): **PASS**. 합성 5/10/30px 이동에서 측정 2.99999/10/30px, 정지 영상은 연기(nullopt), 20장 안에 못 닿으면 포기, 범위 밖 프레임 미접근. 틀린 구현 4종(점 개수 조건 제거, 범위 검사 제거, 중앙값→최솟값, >=→>)이 시험에서 실패함을 확인. `ctest` 7/7. 실제 V1_01: 0, 50번 시작은 연기, 100번 시작은 107, 150→155, 600→601, 1200→1203

### T2-3 Essential matrix와 상대 자세  [DONE]
- 관련: FR-003
- 선행: T2-1
- 담당: 사용자
- 작업: `findEssentialMat`(RANSAC)과 `recoverPose`로 R, t 추정
- 정제 (2026-12-19, 사용자 승인): RANSAC 의 E 는 최소 표본(5점) 모델이라 잡음에서 오차가 큼(σ=0.5px 이동 방향 평균 3.05° vs inlier 전체 8점 최소제곱 1.06°). `recoverPose` 뒤에 inlier 로 E 를 다시 맞추고 `recoverPose` 를 한 번 더 호출한다. 인터페이스는 그대로
- 검증(Claude): 합성 데이터에서 회전 오차 0.5° 이하, 이동 방향 오차 2° 이하 (이상치 포함 시험 포함)
- 시험 조건 변경 (2026-12-19, 사용자 승인): 잡음 0.5px 에서는 이 장면(기선/깊이 ≈ 1/10)의 이동 방향이 통계적으로 2° 를 자주 넘음(50시드 중 16~19개, 실측). 잡음 0.25px 이하는 모든 시드가 기준 만족, 이상치 포함과 0.5px 는 5시드 중앙값으로 판정. 실제 잡음 수준은 T2-5 에서 재투영 오차로 확인
- 결과 (2026-12-19): **PASS**. `two_view_test` 통과(잡음 없음/0.25px 전 시드, 이상치 30%·다른 운동 20%·0.5px 중앙값), 이상치 제거 90% 이상, 정상점 유지 80% 이상, 대응 4개 이하 nullopt. 변이 시험 6종(t 부호 반전, R 전치, 정제 생략, inliers=0, RANSAC 임계값 1000px 등)이 모두 시험에서 실패함을 확인. clean build 경고 없음, `ctest` 8/8

### T2-4 삼각측량과 초기화 판정  [DONE]
- 관련: FR-003
- 선행: T2-3
- 담당: 사용자
- 작업: 삼각측량, 깊이 양수(cheirality) 검사, inlier 부족 시 초기화 연기. 순수 회전/평면 퇴화 감지: 모든 대응에 `findHomography`(RANSAC)를 맞춰 inlier 비율이 기준(예: 90%, `가정`) 이상이면 연기. 기준은 T2-5에서 H와 E의 inlier 비율을 같이 찍어 보고 정한다
- 검증(Claude): 합성 3D점 복원(스케일 정렬 후), 대응 부족 시 연기
- 결과 (2026-12-19): **PASS**. `initializer_test` 통과: 잡음 없음/0.25px/이상치 30%에서 3D 상대 오차 중앙값(1%/5%) 이내, 스케일 = |t|, 재투영 오차 보고값이 독립 계산과 일치, 이상치 유입 5% 이하, 사유별 연기(TooFewMatches/TooFewInliers/Degenerate/TooFewPoints), 평면과 거의 순수 회전은 Degenerate, 삼각각 필터. `ctest` 9/9, clean build 경고 없음
- 판정 순서 (사용자 승인): H 비율(Degenerate)을 E 추정보다 먼저 본다. 순수 회전은 E 추정이 실패해 `TooFewMatches` 로 잘못 분류되기 때문. H 의 inlier 는 `findHomography` 의 mask 가 아니라 정제된 H 의 전달 오차로 센다 (mask 는 거의 순수 회전에서 200점 중 175~179개로 적게 셈)
- 변이 시험: 9종 중 7종 검출(H 감지 제거, point_index, E 대신 전체 inlier, P1 에 Rᵀ, 재투영 오차 0, min_inliers 제거, 삼각각 필터 제거). **미검출 2종**: 카메라 0 / 카메라 1 의 Z > 0 검사 제거. `recoverPose` 의 mask 가 이미 cheirality 를 걸러서 공개 인터페이스로는 이 검사에 닿는 입력을 만들 수 없음. 방어용 중복 검사로 두고, 시험으로 보장하지 않음
- 미결정 (T2-5 실측): `min_inliers`(50), `max_h_inlier_ratio`(0.9), `h_threshold_px`(3.0), `min_triangulation_deg`(1.0), 3D 정확도 기준(1%, 5%)

### T2-5 실제 프레임 쌍 확인  [DONE]
- 관련: FR-003
- 선행: T2-2, T2-4
- 담당: 사용자와 Claude
- 작업: V1_01에서 실행하고 inlier 수, 재투영 오차 출력, 영상으로 시각화
- 검증(사용자): 초기화가 성공한 프레임 쌍의 육안 확인
- 구현 (2026-12-20): `trackPair`(`src/track_pair.cpp`, 대응 추출)와 `apps/init_check.cpp` 추가. 사용법 `./build/init_check ~/datasets/euroc/V1_01_easy [first ...]`, 그림은 `results/init_<first>_<second>.png` (초록: 3D점이 된 대응, 빨강: 그 밖). `track_pair_test` 통과(이동량 (3, 2)px, 같은 영상, 관계없는 영상, 무늬 없는 영상, 평행 이동 영상은 Degenerate), `ctest` 10/10
- 실측 (V1_01, 시작 프레임 120~2760 을 60 간격으로 45쌍, 짝은 `findInitFrame`): 
  - Ok 18쌍: 재투영 오차 0.08~0.83px (대부분 0.08~0.35), 3D점 52~182개, E inlier 비율 0.62~0.99, H 비율(3px) 0.52~0.93
  - 순수 회전(E 비율 0.00): H 비율(3px) 0.97~1.00 이 11쌍 이상. 짝 프레임 간격은 1~3장 — 시차 15px 를 이동이 아니라 회전으로 채움
  - 경계(H 비율 0.90~0.96): E 비율 0.89~0.96 으로 E 가 잘 맞는 쌍(1320, 1380, 1560, 2160, 2700)이 `max_h_inlier_ratio` 0.9 로 Degenerate 가 됨. 기준을 0.95~0.97 로 올릴지 사용자 판단 필요
  - `TooFewPoints` 9쌍 정도: E 는 잘 맞는데(예: 120→138, E 0.91) 삼각각 1° 미만이라 점이 걸러짐. 기선이 짧음
  - 이로 보아 `findInitFrame` 의 시차 기준(중앙값 15px)이 회전과 이동을 구분하지 못함. 프레임 쌍 선택 개선은 PRD/PLAN 범위 결정 필요
- 결정 (2026-12-20, 사용자): `max_h_inlier_ratio` 0.9 → 0.95. 경계 쌍 5곳 중 4곳(1320, 1380, 2160, 2700)이 ok 가 됨, 1560(H 0.95)은 계속 Degenerate. 순수 회전은 0.97 이상이라 그대로 분리됨. 프레임 쌍 선택 개선은 미결정
- 사용자 확인 절차: `./build/init_check ~/datasets/euroc/V1_01_easy` 실행 후 `results/init_*.png` 확인. 기대 결과 — 540, 780, 1080, 1200, 1440 은 status=ok 이고 초록 대응선이 장면 이동 방향으로 일관되게 뻗음(엇갈리거나 흩어진 선이 거의 없음). 600, 240 은 degenerate(순수 회전)이고 선들이 한 방향으로 평행하게 뻗음
- 결과 (2026-12-20): **PASS**. 사용자 육안 확인 전부 PASS (540, 780, 1080, 1200, 1440 은 ok, 600, 240 은 degenerate). clean build 경고 없음, `ctest` 10/10

## Phase 3. PnP와 지도 갱신으로 전체 궤적
- 목표: 초기화한 지도로 V1_01 전체의 프레임별 자세를 구하고, 실패하면 기록하고 재초기화한다.
- 전제: Phase 2 에서 `findInitFrame` 이 회전과 이동을 구분하지 못해 순수 회전 구간에서 초기화가 오래 연기될 수 있음(45쌍 중 11쌍 이상). 연기와 재초기화를 정상 흐름으로 다룬다.
- 완료 조건:
  1. 합성 장면에서 PnP 자세 오차가 기준 이내(T3-2 에서 `가정`으로 정함)이고 지도점이 갱신된다.
  2. V1_01 에서 프레임의 90% 이상이 자세를 출력한다 `가정`.
  3. PnP 실패와 초기화 연기가 로그에 기록되고 조용히 이어 붙이지 않는다.
  4. 궤적이 TUM 형식으로 저장되고 평가 스크립트가 돈다.
  5. clean build 와 자동 회귀 시험이 모두 통과한다.

### T3-1 점 ID 유지  [DONE]
- 관련: FR-004
- 선행: Phase 2
- 담당: 사용자 (시험과 틀은 Claude)
- 작업: 지도점(3D 위치, ID), 키프레임(자세, 관측), 추적 점과 지도점의 대응을 담는 자료구조. `FeatureTracker` 가 점 ID 를 유지하도록 변경 필요(인터페이스 변경 — 착수 전 승인)
- 검증(Claude): 점이 추적되는 동안 ID 가 유지되고 사라진 점의 ID 는 재사용되지 않는지, 기존 `feature_tracker` 시험 회귀
- 범위 조정 (2026-12-20, Claude 가 보고 후 진행. 사용자 승인 아님): 이 Task 는 `FeatureTracker` 의 점 ID 부여(`TrackedPoint {id, position}`)까지만 한다. 지도점과 키프레임 자료구조는 쓰는 Task(T3-2, T3-3)에서 만든다. 아직 쓰이지 않는 자료구조를 미리 설계하지 않기 위함. 관련 문구는 위 작업 설명을 따른다
- 결과 (2026-12-20): **PASS**. `feature_tracker_id_test` 통과(한 장 안의 id 고유, 이어진 점의 id 유지, 보충된 점은 새 id 이고 이전 최댓값보다 큼, 12장 영상열에서 재사용 없음, 영상 교체 시 id 단절). 틀린 구현 4종(살아남은 점에 새 id, id 를 인덱스로 재부여, 보충마다 id 초기화, id 고정)에서 시험이 실패함을 확인. 기존 `feature_tracker_test`(R-04) 통과, `track` 이 V1_01 전체를 오류 없이 처리. clean build 경고 없음, `ctest` 11/11

### T3-2 PnP 자세 추정  [DONE]
- 관련: FR-004
- 선행: T3-1
- 담당: Claude (2026-12-25 사용자 요청: 포트폴리오 일정 때문에 구현은 Claude, 문제 해결 과정을 기록)
- 작업: 2D-3D 대응으로 `solvePnPRansac` 을 호출해 자세와 inlier 를 구한다. inlier 부족 시 실패로 반환
- 검증(Claude): 합성 장면(알려진 자세)에서 자세 오차, 잡음과 이상치 포함 시험, 점 부족 시 실패

### T3-3 키프레임 선택과 새 지도점 삼각측량  [DONE]
- 관련: FR-004
- 선행: T3-2
- 담당: Claude (2026-12-25 진행 방식 변경, 승인 기록 참조)
- 결과: `include/mono_vo/map.hpp`, `src/map.cpp`. `Map{points(id→world), keyframes}`, `Keyframe{R,t,observations}`, `shouldAddKeyframe`(중앙값 시차 20px 이상 또는 점 유지율 50% 미만, 둘 다 `가정`), `triangulateNewPoints`(깊이, 삼각각 1°, 재투영 2px 필터). 자세가 world 스케일이므로 새 점도 같은 스케일을 따른다
- 시험 한계: 깊이 양수 검사는 일관된 합성 대응에서는 결과가 자연히 양수라서 변이 시험으로 검출되지 않음 (방어용 중복 검사)
- 작업: 키프레임을 만드는 기준(추적 점 감소, 시차)을 정하고, 키프레임 사이의 새 대응을 삼각측량해 지도에 더한다. 스케일은 초기화한 지도를 기준으로 유지
- 검증(Claude): 합성 이동에서 지도 스케일 유지, 새 점의 깊이 양수와 재투영 오차

### T3-4 파이프라인 연결과 재초기화  [DONE]
- 관련: FR-004
- 선행: T3-3
- 담당: Claude (2026-12-25 진행 방식 변경)
- 결과: `include/mono_vo/visual_odometry.hpp`, `src/visual_odometry.cpp`. `VisualOdometry::process(image)` 가 `FrameResult{state, has_pose, R, t, map_points, pnp_matches, pnp_inliers, map_id, map_origin_frame, event}` 를 돌려준다. 재초기화하면 world 가 새로 정해지므로 `map_id` 가 같은 자세끼리만 한 궤적이다
- 한계: 점이 빽빽한 장면(2000개)에서는 가려짐 때문에 추적이 엉뚱한 점으로 넘어가 PnP 가 끊겼다. 합성 시험은 성긴 장면(400개)을 쓰므로 이 강건함은 시험하지 않는다 → T3-5 실제 데이터에서 확인
- 시험 한계: 초기화 시차 조건(15px)은 없어도 `initialize` 가 연기하므로 결과가 같아 변이 시험으로 검출되지 않음 (불필요한 호출을 줄이는 최적화)
- 작업: 초기화(연기 포함), 추적, PnP, 키프레임 갱신을 한 흐름으로 묶는다. PnP 실패 시 실패를 기록하고 지도를 버린 뒤 다시 초기화
- 검증(Claude): 합성 영상열에서 정상 진행, 일부러 끊은 구간에서 실패 기록과 재초기화

### T3-5 V1_01 전체 실행과 궤적 저장  [DONE]
- 관련: FR-004, FR-005
- 선행: T3-4
- 담당: 사용자와 Claude
- 작업: V1_01 전체에 실행해 프레임별 자세, 실패와 연기 로그, TUM 형식 궤적(`results/`)을 저장하고 `evaluate` 를 한 번 돌려 본다
- 검증(Claude): 자세 출력 비율 90% 이상, 로그 확인
- 검증(사용자): 궤적 그림을 보고 육안 확인
- 결과 (2026-12-25, Claude 실행): `./build/run_vo ~/datasets/euroc/V1_01_easy results` (15초, 프레임당 평균 3.2ms, p95 5.8ms)
  - 자세 출력 2637/2912장 = **90.56%** (기준 90% 이상: PASS, 여유가 거의 없음). 초기화 성공 27회, PnP 실패 26회, 지도 27개. 초기화 대기로 자세가 없는 프레임 275장
  - 재초기화마다 world 와 스케일이 바뀌므로 궤적은 지도별 `results/vo_map<k>.tum` 으로 저장. 한 번에 정렬해 평가할 수 없어 지도별로 `evaluate` 를 실행
  - 가장 긴 지도(map 0, 665장): ATE RMSE 0.161m, RPE 0.210m/1m. 긴 지도 6개(119~220장)는 ATE 0.038~0.113m, RPE 0.094~0.215m
  - PnP 실패 직전 대응 중앙값 88개 중 inlier 24개 (합성 시험에서 본 패턴과 같다. 원인은 미확인, Phase 4 실패 분석 대상)
  - 키프레임 396개 중 369개가 새 지도점을 0개 추가 (개선 여지, Phase 4 실패 분석 대상)
  - 산출물: `results/vo_frames.csv`, `results/vo_log.txt`, `results/vo_map*.tum`, `results/eval_vo_map*/` (git 밖)
- 사용자 확인 (2026-12-25): 궤적 그래프 확인 후 PASS
- 사용자 확인 절차: `results/eval_vo_map0/trajectory_map.png` 와 `trajectory_raw.png` 를 열어 추정 궤적(색)이 기준 궤적(점선)의 모양을 따라가는지, 튀는 구간이 없는지 본다. `results/vo_log.txt` 에서 PnP 실패가 어떤 프레임에서 몰리는지도 본다

## Phase 4. 3회 평가, 실패 분석, README
- 목표: 명령 하나로 평가가 나오고, 3회 실행 결과와 실패 원인 분석을 README 에 남긴다.
- 범위 결정 (2026-12-25, 사용자): 실패 분석은 **원인 확인과 기록까지만** 하고, 개선(점 보충, 키프레임 기준 변경 등)은 Phase 5 로 미룬다.
- 완료 조건:
  1. 명령 하나로 궤적 그림, ATE RMSE, 처리 시간(mean/p95)이 나온다 (FR-005).
  2. 같은 설정으로 3회 실행한 결과를 표로 기록한다.
  3. PnP 실패 26회 중 대표 사례의 원인을 계측으로 확인해 기록한다 (개선은 하지 않는다).
  4. README 에 구조, 결과, 한계, 문제 해결 과정이 있다.
  5. clean build 와 자동 회귀 시험이 모두 통과한다.

### T4-1 평가 명령 하나와 조각난 궤적의 집계  [DONE]
- 관련: FR-005
- 선행: T3-5
- 작업: `run_vo` 실행 후 지도별로 `evaluate` 를 돌려 결과를 한 표로 합치는 명령(스크립트)을 만든다. 표에는 자세 출력률, 지도 개수, 지도별 ATE/RPE, 처리 시간(mean/p95)을 담는다
- 집계 방식 (사용자 승인 2026-12-25): 포즈 수로 가중한 RMS(`sqrt(sum(n·rmse²)/sum(n))`)와 가장 긴 지도의 값을 함께 적고, 자세 출력률과 지도 개수를 같이 표시한다
- 결과: `scripts/evaluate_maps.py`(지도별 평가와 집계), `scripts/run_eval.py`(명령 하나: `.venv/bin/python scripts/run_eval.py ~/datasets/euroc/V1_01_easy --out results/eval`, 약 55초). 포즈가 30장 미만인 지도(`--min-poses`, `가정`)와 평가에 실패한 지도는 사유와 함께 제외 목록에 남긴다
- V1_01 결과 (2026-12-25): 자세 출력 90.56%, 지도 27개 중 15개 평가(포즈 2382장), ATE RMSE 가중 0.114m, RPE 0.268m/1m, 가장 긴 지도 map 0 (665장) ATE 0.161m, 처리 시간 mean 3.2ms / p95 6.1ms. 제외된 12개 지도는 포즈 255장(자세 출력 2637장의 약 10%)이며 이 수치에 반영되지 않는다
- 검증(Claude): 합성 입력(지도 파일 2~3개)에서 집계값이 손으로 계산한 값과 일치, 명령 한 번으로 결과 파일 생성
- 시험 한계: `run_eval.py` 는 세 프로그램을 잇는 얇은 연결이라 단독 시험이 없고, 실제 V1_01 실행으로만 확인함

### T4-2 실패 분석  [TODO]
- 관련: FR-005
- 선행: T3-5
- 작업: 키프레임마다 삼각측량 후보 수와 탈락 사유(깊이, 삼각각, 재투영), PnP 실패 직전 프레임의 대응 수와 inlier 를 기록하는 계측을 추가하고, 실패 직전 프레임을 시각화해 원인을 확인한다. 원인과 근거를 PLAN 의 문제 해결 기록에 적는다. **개선은 하지 않는다**
- 검증(Claude): 계측을 켜도 기존 결과(자세 출력률, 지도 개수)가 변하지 않음, 대표 실패 사례의 원인이 수치나 그림으로 뒷받침됨
- 검증(사용자): 실패 직전 프레임 그림을 보고 원인 판단에 동의하는지 확인

### T4-3 3회 실행과 결과 표  [TODO]
- 관련: FR-005
- 선행: T4-1
- 작업: 같은 설정으로 3회 실행해 결과를 표로 기록한다. 실행이 결정적이면 같다는 사실을 기록한다 (Phase 3 에서 한 번 재실행해 시간 열을 제외하고 같음을 확인함)
- 검증(Claude): 3회 결과가 표에 있고 명령 하나로 재현된다

### T4-4 README  [TODO]
- 관련: FR-005
- 선행: T4-1, T4-2, T4-3
- 작업: 구조, 빌드와 실행 방법, 결과 표와 궤적 그림, 한계, 문제 해결 기록(PLAN 에서 정리)을 README 에 쓴다
- 검증(Claude): 문서의 명령을 그대로 실행해 결과가 나옴
- 검증(사용자): 읽어 보고 빠진 내용이 없는지 확인

## 회귀 시험 목록
| ID | Task | 시험 방법 | 주체 | 관련 파일/모듈 | 상태 | 마지막 확인(날짜, 커밋) |
|---|---|---|---|---|---|---|
| R-01 | T1-1 | `rm -rf build && cmake -S . -B build && cmake --build build && ctest --test-dir build` | Claude | `CMakeLists.txt`, `tests/` | PASS | 2026-12-19, T3-1 작업 (11/11) |
| R-02 | T1-2 | `./build/check_dataset ~/datasets/euroc/V1_01_easy`: 2912장, 종료 코드 0 | Claude | `src/euroc_dataset.cpp`, `apps/check_dataset.cpp` | PASS | 2026-12-20, T3-1 작업 |
| R-03 | T1-3 | `ctest --test-dir build -R evaluate` (`.venv` 필요) | Claude | `scripts/`, `tests/evaluate_test.py`, `requirements.txt` | PASS | 2026-12-20, T3-1 작업 |
| R-04 | T1-4 | `ctest --test-dir build -R feature_tracker`: 합성 (3, 2)px 이동 영상에서 모든 점이 0.5px 이내로 일치, 80% 이상 생존 | Claude | `src/feature_tracker.cpp`, `tests/feature_tracker_test.cpp` | PASS | 2026-12-20, T3-1 작업 |
| R-05 | T2-1 | `ctest --test-dir build -R synthetic_scene`: 투영 일치, 에피폴라 제약식, 시드 재현성, 잡음 σ, 이상치 비율 | Claude | `tests/synthetic_scene.hpp` | PASS | 2026-12-20, T3-1 작업 |
| R-06 | T2-2 | `ctest --test-dir build -R parallax`: 이동량 측정, 판정 경계, 프레임 쌍 선택, 연기, 범위 | Claude | `src/parallax.cpp`, `tests/parallax_test.cpp` | PASS | 2026-12-20, T3-1 작업 |
| R-07 | T2-3 | `ctest --test-dir build -R two_view`: 합성 데이터 회전 0.5°, 이동 방향 2° (조건별 전 시드 또는 중앙값), 마스크, 대응 부족 | Claude | `src/two_view.cpp`, `tests/two_view_test.cpp` | PASS | 2026-12-20, T3-1 작업 |
| R-08 | T2-4 | `ctest --test-dir build -R initializer`: 3D 복원, 재투영 오차, 연기 사유 4종, 평면·거의 순수 회전 퇴화, 삼각각 필터, toString | Claude | `src/initializer.cpp`, `tests/initializer_test.cpp`, `tests/synthetic_scene.hpp` | PASS | 2026-12-20, T3-1 작업 |
| R-09 | T2-5 | `ctest --test-dir build -R track_pair`: 대응 추출 이동량, 평행 이동은 Degenerate | Claude | `src/track_pair.cpp`, `tests/track_pair_test.cpp` | PASS | 2026-12-20, T3-1 작업 |
| R-10 | T3-1 | `ctest --test-dir build -R feature_tracker_id`: id 유지, 새 id 증가, 재사용 없음 | Claude | `src/feature_tracker.cpp`, `include/mono_vo/feature_tracker.hpp`, `tests/feature_tracker_id_test.cpp` | PASS | 2026-12-20, T3-1 작업 |
| R-11 | T3-2 | `ctest --test-dir build -R pnp`: 5개 조건×5시드 자세 오차(회전 0.5°, 이동 0.05m), 규약 구분, inlier_index, 실패 처리 | Claude | `src/pnp.cpp`, `tests/pnp_test.cpp` | PASS | 2026-12-25, T3-2 작업 (12/12) |
| R-12 | T3-3 | `ctest --test-dir build -R map`: 스케일 유지(기선 0.3m, 2.0m), 0.5px 잡음 위치 오차, 기존 점 유지, 삼각각 필터, 재투영 필터, 키프레임 판정 | Claude | `src/map.cpp`, `tests/map_test.cpp` | PASS | 2026-12-25, T3-3 작업 (13/13) |
| R-13 | T3-4 | `ctest --test-dir build -R vo`: 합성 영상열(60장)에서 초기화, 추적(회전 1°, 위치 10% 이내), 끊긴 구간의 PnP 실패 기록, 재초기화 후 추적, 키프레임 갱신 | Claude | `src/visual_odometry.cpp`, `tests/vo_test.cpp` | PASS | 2026-12-25, T3-4 작업 (14/14) |
| R-14 | T3-5 | `./build/run_vo ~/datasets/euroc/V1_01_easy results`: 자세 출력 비율 90% 이상, 종료 코드 0 (ctest 에 넣지 않음: 데이터셋 필요) | Claude | `src/visual_odometry.cpp`, `apps/run_vo.cpp` | PASS (90.56%, 재실행 결과 시간 열 제외 동일) | 2026-12-25, T3-5 작업 |
| R-15 | T4-1 | `ctest --test-dir build -R evaluate_maps`: 가중 RMS 손계산, 가장 긴 지도, 제외·실패 지도의 사유, 평가 실패 시 종료 코드 (`.venv` 필요) | Claude | `scripts/evaluate_maps.py`, `tests/evaluate_maps_test.py` | PASS | 2026-12-25, T4-1 작업 (15/15) |

## 승인 기록
| 날짜 | 대상 | 결정 | 코멘트 |
|---|---|---|---|
| 2026-12-14 | PRD | 승인 | |
| 2026-12-14 | PLAN (Phase 개요, Phase 1 Task) | 승인 | |
| 2026-12-19 | Phase 1 완료, Phase 2 상세 Task | 승인 | T1-2, T1-4 사용자 검증 PASS 후 |
| 2026-12-20 | Phase 2 완료, Phase 3 상세 Task | 승인 | T2-5 사용자 육안 확인 PASS 후. `max_h_inlier_ratio` 0.95 |
| 2026-12-25 | 진행 방식 | 변경 | 사용자 요청: 포트폴리오 일정으로 구현은 Claude가 PLAN 대로 진행하고 문제 해결 과정을 기록. Phase 승인 지점은 그대로 |
| 2026-12-25 | Phase 3 완료, Phase 4 상세 Task | 승인 | T3-5 사용자 그래프 확인 PASS 후. 실패 분석은 원인 확인과 기록까지만, 개선은 Phase 5 로 미룸 |

## 문제 해결 기록
포트폴리오용. 형식: 증상 → 원인 → 확인 방법 → 해결 → 재발 방지.

| Task | 증상 | 원인 | 확인 | 해결 | 재발 방지 |
|---|---|---|---|---|---|
| T2-3 | 이동 방향 오차가 2° 를 자주 넘음 | RANSAC 의 E 는 5점 최소 표본 모델이라 잡음에 민감 | 합성 장면 50시드 분포 측정 | inlier 8점 최소제곱으로 E 를 다시 맞추고 recoverPose 재호출 | 조건별 시드 분포를 먼저 재고 기준을 정함 |
| T2-4 | 정상 장면이 TooFewPoints, Degenerate 가 안 걸림 | E 대신 H 의 mask 로 삼각측량, CV_32F 를 `at<double>` 로 읽음, 정수 나눗셈으로 비율 0 | 시험 실패 목록과 `Mat::type()` 출력 | E 의 mask 사용, 타입 맞춤, 비율을 double 로 계산 | 변이 시험으로 시험이 잘못된 구현을 잡는지 확인 |
| T2-4 | 거의 순수 회전이 Degenerate 가 아닌 TooFewMatches | E 추정 실패가 H 검사보다 먼저 일어남 | 시험 3건 실패 | H 검사를 E 추정 앞으로 이동 | 판정 순서를 시험에 명시 |
| T2-4 | 순수 회전 200점 중 H inlier 가 175~179개 | findHomography 의 mask 는 최종 보정 전에 셈 | 같은 H 로 전달 오차를 직접 계산해 비교 | 전달 오차로 inlier 재계산 | 라이브러리 mask 를 그대로 믿지 않고 독립 계산과 대조 |
| T2-5 | E 가 잘 맞는 쌍이 Degenerate 로 연기됨 | `max_h_inlier_ratio` 0.9 가 실제 장면에서 너무 낮음 | 45쌍 실측 (H 0.90~0.96, E 0.89~0.96) | 0.95 로 상향 (사용자 결정) | 가정값은 실측 후 확정하고 PLAN 에 기록 |
| T3-2 | (없음) | | 참조 구현으로 시험을 먼저 검증, 변이 6종 모두 검출 | `solvePnPRansac`(EPNP) 후 inlier 로 반복 최적화 | |
| T3-3 | (없음) | | 변이 8종 중 6종 검출. 깊이 검사는 합성 대응에서 자연히 양수라 검출 불가 (방어용 중복 검사로 판단) | | |
| T3-4 | 합성 영상열에서 PnP 가 중간에 끊김 (대응 77개인데 inlier 20개 미만) | 처음 가설은 "카메라가 7m 이상 움직여 장면 점이 바닥남". 장면을 넓혔는데도 같은 증상이라 기각. 점이 빽빽해(2000개) 가려짐과 비슷한 무늬 때문에 추적이 엉뚱한 점으로 넘어감 | 점 개수·무늬 크기를 바꿔 5가지 조건을 실행: 2000개는 3회 실패, 800개 이하는 의도한 끊김에서만 실패 | 시험 장면을 400개로 변경 (시험 목적은 흐름 확인). 강건함은 T3-5 에서 확인 | 시험 장면 변경 이유를 시험 코드에 주석으로 남김. 실제 데이터 결과가 나오면 이 한계를 다시 판단 |
| T3-4 | 끊긴 구간 뒤 재초기화가 "map_id 1" 이 아님 | 끊은 구간(3장)도 그 자체로 정상 장면이라 그 장면으로 먼저 초기화됨. 원래 장면으로 돌아오면 PnP 가 또 실패하는 것은 올바른 동작 | 프레임별 로그에서 24번째 장 init 성공, 25번째 장 PnP 실패 | 시험이 마지막 지도(map_id)를 기준으로 판정하도록 변경 | 프레임별 로그 출력을 시험에 남김 |
| T3-5 | 자세 출력률 90.56% 로 기준에 간신히 도달, 지도가 27개로 쪼개짐 | PnP 실패 직전 대응 88개 중 inlier 24개. 원인은 아직 모름 (가설: 추적이 엉뚱한 점으로 넘어감, 지도점 부족) | 프레임별 CSV 와 로그 집계. 합성 시험의 같은 패턴과 대조 | 해결 안 함. Phase 4 실패 분석 대상 | 지도별 파일로 저장해 쪼개진 궤적도 평가할 수 있게 함 |
| T3-5 | 키프레임 396개 중 369개가 새 지도점 +0 | 미확인. 가설: 새 점이 키프레임 두 개에 모두 관측되어야 삼각측량되는데, 보충된 점은 오래 못 산다 | 로그 집계만 함 | 해결 안 함. Phase 4 분석 대상 | |
| T4-1 | 실제 V1_01 에서 `evaluate.py` 가 지도 3개(map 2, 13, 26)에서 실패해 전체 평가가 멈춤 | RPE 가 기준 궤적을 따라 1m 간격으로 쌍을 만드는데, 짧은 지도(36~69장)는 그 구간에서 기준 궤적이 1m 도 안 움직여 쌍이 비어 evo 가 오류를 냄 | 실패한 명령을 `--silent` 없이 직접 실행해 메시지 확인 (3개 모두 `delta = 1.0 (m) produced an empty index list`) | 평가에 실패한 지도는 버리되 사유(`eval_failed`)와 함께 표에 남기고, 성공한 지도가 하나도 없을 때만 오류로 끝냄 | 시험에 "포즈는 충분하지만 이동이 1m 미만인 지도" 사례를 추가. 처음 시험은 짧은 지도를 모두 `--min-poses` 로 먼저 걸러서 이 경우를 놓쳤다 |
| T4-1 | 변이 시험에서 2건이 검출되지 않음 (가장 긴 지도를 ATE 로 고름, 지도 번호 문자열 정렬) | 시험 데이터에서 가장 긴 지도가 ATE 도 가장 컸고, 지도 번호가 한 자리뿐이었음 | 변이 7종 실행 | 짧은 지도에 더 큰 잡음을 주고 두 자리 번호(map 10)를 추가 | 시험이 통과해도 변이로 확인한다 |
