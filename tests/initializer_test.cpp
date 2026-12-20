// T2-4: 합성 데이터로 삼각측량, 초기화 판정(연기 사유), 퇴화 감지를 확인한다.
// 3D점 정확도 기준(가정): 스케일을 맞춘 뒤 상대 깊이 오차의 중앙값 — 잡음 없음 1%, 잡음 0.25px 5%.
#include "mono_vo/initializer.hpp"
#include "synthetic_scene.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <set>
#include <string>

namespace {

int failures = 0;

void check(bool ok, const std::string& what) {
  if (!ok) {
    std::cerr << "FAIL: " << what << '\n';
    ++failures;
  }
}

double median(std::vector<double> v) {
  std::sort(v.begin(), v.end());
  return v.empty() ? 0.0 : v[v.size() / 2];
}

cv::Point2f project(const cv::Matx33d& K, const cv::Vec3d& X) {
  const cv::Vec3d x = K * X;
  return {static_cast<float>(x[0] / x[2]), static_cast<float>(x[1] / x[2])};
}

// 반환한 3D점의 불변식과 정확도를 확인한다.
void checkOkResult(const mono_vo::InitResult& r, const mono_vo::testing::TwoViewScene& scene,
                   const std::string& label, double max_median_rel_error, double max_reproj_px) {
  check(r.status == mono_vo::InitStatus::Ok, label + ": status Ok (" + mono_vo::toString(r.status) + ")");
  if (r.status != mono_vo::InitStatus::Ok) return;

  check(r.points.size() == r.point_index.size(), label + ": points 와 point_index 길이");
  check(r.points.size() >= 50, label + ": 점 개수 " + std::to_string(r.points.size()));
  check(std::abs(cv::norm(r.t) - 1.0) < 1e-6, label + ": t 는 단위 벡터");

  std::set<std::size_t> unique(r.point_index.begin(), r.point_index.end());
  check(unique.size() == r.point_index.size(), label + ": point_index 중복 없음");
  const bool in_range = std::all_of(r.point_index.begin(), r.point_index.end(),
                                    [&](std::size_t i) { return i < scene.pts0.size(); });
  check(in_range, label + ": point_index 범위");
  if (!in_range || r.points.size() != r.point_index.size()) return;

  // cheirality: 반환한 점은 두 카메라 앞에 있어야 한다.
  int behind = 0;
  for (const auto& p : r.points) {
    const cv::Vec3d X0(p.x, p.y, p.z);
    const cv::Vec3d X1 = r.R * X0 + r.t;
    if (X0[2] <= 0 || X1[2] <= 0) ++behind;
  }
  check(behind == 0, label + ": 카메라 뒤의 점 " + std::to_string(behind) + "개");

  // 스케일 정렬: 추정 t 는 단위 벡터이므로 점 거리의 중앙값 비로 스케일을 구한다.
  std::vector<double> ratios;
  for (std::size_t k = 0; k < r.points.size(); ++k) {
    const auto& e = r.points[k];
    const auto& g = scene.points[r.point_index[k]];
    ratios.push_back(cv::norm(cv::Vec3d(g.x, g.y, g.z)) / cv::norm(cv::Vec3d(e.x, e.y, e.z)));
  }
  const double scale = median(ratios);
  std::vector<double> rel_errors;
  for (std::size_t k = 0; k < r.points.size(); ++k) {
    const auto& e = r.points[k];
    const auto& g = scene.points[r.point_index[k]];
    const cv::Vec3d diff(scale * e.x - g.x, scale * e.y - g.y, scale * e.z - g.z);
    rel_errors.push_back(cv::norm(diff) / cv::norm(cv::Vec3d(g.x, g.y, g.z)));
  }
  const double med = median(rel_errors);
  check(med <= max_median_rel_error, label + ": 상대 3D 오차 중앙값 " + std::to_string(med));
  // 스케일은 |t_true| 와 같아야 한다 (R, t 가 맞으면 점 스케일도 맞다)
  check(std::abs(scale - cv::norm(scene.t)) / cv::norm(scene.t) < 0.1,
        label + ": 스케일 " + std::to_string(scale) + " vs |t| " + std::to_string(cv::norm(scene.t)));

  // 재투영 오차: 보고한 값이 실제 계산과 같은가, 그리고 잡음 수준인가
  double sum = 0;
  for (std::size_t k = 0; k < r.points.size(); ++k) {
    const cv::Vec3d X0(r.points[k].x, r.points[k].y, r.points[k].z);
    const std::size_t i = r.point_index[k];
    sum += cv::norm(project(scene.K, X0) - scene.pts0[i]);
    sum += cv::norm(project(scene.K, r.R * X0 + r.t) - scene.pts1[i]);
  }
  const double expected = sum / (2.0 * r.points.size());
  check(std::abs(expected - r.reproj_error_px) < 1e-3,
        label + ": 보고한 재투영 오차 " + std::to_string(r.reproj_error_px) + " vs 계산 " + std::to_string(expected));
  check(r.reproj_error_px <= max_reproj_px, label + ": 재투영 오차 " + std::to_string(r.reproj_error_px) + "px");

  // 진단 비율
  check(r.e_inlier_ratio > 0.0 && r.e_inlier_ratio <= 1.0, label + ": e_inlier_ratio 범위");
  check(r.h_inlier_ratio >= 0.0 && r.h_inlier_ratio < 0.9, label + ": 일반 장면의 h_inlier_ratio " + std::to_string(r.h_inlier_ratio));
}

void checkNotOk(const mono_vo::InitResult& r, const std::string& label) {
  check(r.status != mono_vo::InitStatus::Ok, label + ": 미뤄야 한다");
  check(r.points.empty() && r.point_index.empty(), label + ": 미루면 점이 비어 있다");
}

}  // namespace

int main() {
  using namespace mono_vo;
  using mono_vo::testing::makeTwoViewScene;
  using mono_vo::testing::SceneConfig;

  // 1. 정상 장면: 3D 복원과 재투영 (조건별, 5개 시드)
  for (unsigned seed = 1; seed <= 5; ++seed) {
    SceneConfig clean;
    clean.seed = seed;
    const auto scene = makeTwoViewScene(clean);
    checkOkResult(initialize(scene.pts0, scene.pts1, scene.K), scene, "잡음 없음 (seed " + std::to_string(seed) + ")", 0.01, 0.1);
  }
  for (unsigned seed = 1; seed <= 5; ++seed) {
    SceneConfig noisy;
    noisy.noise_px = 0.25;
    noisy.seed = seed;
    const auto scene = makeTwoViewScene(noisy);
    checkOkResult(initialize(scene.pts0, scene.pts1, scene.K), scene, "잡음 0.25px (seed " + std::to_string(seed) + ")", 0.05, 0.5);
  }

  // 2. 이상치 30%: 이상치가 3D점으로 새어 나오지 않아야 한다
  for (unsigned seed = 1; seed <= 5; ++seed) {
    SceneConfig config;
    config.noise_px = 0.25;
    config.outlier_ratio = 0.3;
    config.seed = seed;
    const auto scene = makeTwoViewScene(config);
    const std::string label = "이상치 30% (seed " + std::to_string(seed) + ")";
    const auto r = initialize(scene.pts0, scene.pts1, scene.K);
    // 이상치가 일부 섞일 수 있으므로 정확도는 중앙값, 재투영 오차는 느슨하게 본다
    checkOkResult(r, scene, label, 0.05, 1.0);
    if (r.status == InitStatus::Ok && r.point_index.size() == r.points.size()) {
      const auto leaked = std::count_if(r.point_index.begin(), r.point_index.end(),
                                        [&](std::size_t i) { return i < scene.is_outlier.size() && scene.is_outlier[i]; });
      check(leaked <= 0.05 * r.points.size(), label + ": 이상치 유입 " + std::to_string(leaked) + "/" + std::to_string(r.points.size()));
    }
  }

  // 3. 연기 사유: 대응 부족
  {
    SceneConfig config;
    config.num_points = 4;
    const auto scene = makeTwoViewScene(config);
    const auto r = initialize(scene.pts0, scene.pts1, scene.K);
    checkNotOk(r, "대응 4개");
    check(r.status == InitStatus::TooFewMatches, "대응 4개: TooFewMatches");
    const auto empty = initialize({}, {}, scene.K);
    checkNotOk(empty, "대응 0개");
    check(empty.status == InitStatus::TooFewMatches, "대응 0개: TooFewMatches");
    auto shorter = scene.pts1;
    shorter.pop_back();
    const auto mismatch = initialize(scene.pts0, shorter, scene.K);
    check(mismatch.status == InitStatus::TooFewMatches, "길이 불일치: TooFewMatches");
  }

  // 4. 연기 사유: inlier 부족
  {
    SceneConfig config;
    config.num_points = 30;
    const auto scene = makeTwoViewScene(config);
    const auto r = initialize(scene.pts0, scene.pts1, scene.K);  // 기본 min_inliers 50
    checkNotOk(r, "대응 30개");
    check(r.status == InitStatus::TooFewInliers, "대응 30개: TooFewInliers (" + std::string(toString(r.status)) + ")");

    const auto big = makeTwoViewScene();
    InitConfig strict;
    strict.min_inliers = 1000;
    const auto r2 = initialize(big.pts0, big.pts1, big.K, strict);
    checkNotOk(r2, "min_inliers 1000");
    check(r2.status == InitStatus::TooFewInliers, "min_inliers 1000: TooFewInliers");
  }

  // 5. 퇴화: 평면 장면, 거의 순수 회전, 정확한 순수 회전
  {
    SceneConfig plane;
    plane.planar_depth = 6.0;
    plane.noise_px = 0.25;
    for (unsigned seed = 1; seed <= 3; ++seed) {
      plane.seed = seed;
      const auto scene = makeTwoViewScene(plane);
      const auto r = initialize(scene.pts0, scene.pts1, scene.K);
      checkNotOk(r, "평면 (seed " + std::to_string(seed) + ")");
      check(r.status == InitStatus::Degenerate, "평면 (seed " + std::to_string(seed) + "): Degenerate (" + toString(r.status) + ")");
      check(r.h_inlier_ratio >= 0.9, "평면: h_inlier_ratio " + std::to_string(r.h_inlier_ratio));
    }

    SceneConfig near_rotation;
    near_rotation.translation = {0.005, 0.0, 0.0};  // 시차가 잡음보다 작다 (≈0.3px)
    near_rotation.rotation_deg = 8.0;
    near_rotation.noise_px = 0.25;
    for (unsigned seed = 1; seed <= 3; ++seed) {
      near_rotation.seed = seed;
      const auto scene = makeTwoViewScene(near_rotation);
      const auto r = initialize(scene.pts0, scene.pts1, scene.K);
      checkNotOk(r, "거의 순수 회전 (seed " + std::to_string(seed) + ")");
      check(r.status == InitStatus::Degenerate, "거의 순수 회전 (seed " + std::to_string(seed) + "): Degenerate (" + toString(r.status) + ")");
    }

    SceneConfig pure_rotation;
    pure_rotation.translation = {0.0, 0.0, 0.0};
    pure_rotation.rotation_deg = 8.0;
    const auto scene = makeTwoViewScene(pure_rotation);
    checkNotOk(initialize(scene.pts0, scene.pts1, scene.K), "정확한 순수 회전");
  }

  // 7. 삼각각 필터: 기준 이하의 점은 결과에 없어야 하고, 기준을 올리면 점이 줄어야 한다
  {
    SceneConfig config;
    config.seed = 1;
    const auto scene = makeTwoViewScene(config);
    InitConfig loose;
    loose.min_triangulation_deg = 0.0;
    const auto all = initialize(scene.pts0, scene.pts1, scene.K, loose);
    InitConfig tight;
    tight.min_triangulation_deg = 4.0;  // 이 장면(기선 0.5m, 깊이 4~10m)의 삼각각은 대략 3~7°
    const auto some = initialize(scene.pts0, scene.pts1, scene.K, tight);
    check(all.status == InitStatus::Ok && some.status == InitStatus::Ok, "삼각각 필터: 둘 다 Ok");
    if (all.status == InitStatus::Ok && some.status == InitStatus::Ok) {
      check(some.points.size() < all.points.size(),
            "삼각각 4° 기준이 점을 줄인다 (" + std::to_string(all.points.size()) + " -> " + std::to_string(some.points.size()) + ")");
      const cv::Vec3d C1 = -(some.R.t() * some.t);
      int too_small = 0;
      for (const auto& p : some.points) {
        const cv::Vec3d v0(p.x, p.y, p.z);
        const cv::Vec3d v1 = v0 - C1;
        const double c = std::clamp(v0.dot(v1) / (cv::norm(v0) * cv::norm(v1)), -1.0, 1.0);
        if (std::acos(c) * 180.0 / CV_PI < 4.0 - 1e-6) ++too_small;
      }
      check(too_small == 0, "삼각각 4° 미만의 점 " + std::to_string(too_small) + "개가 남음");
    }
    InitConfig huge;
    huge.min_triangulation_deg = 60.0;
    const auto none = initialize(scene.pts0, scene.pts1, scene.K, huge);
    checkNotOk(none, "삼각각 60° 기준");
    check(none.status == InitStatus::TooFewPoints, "삼각각 60° 기준: TooFewPoints (" + std::string(toString(none.status)) + ")");
  }

  // 6. 문자열
  {
    std::set<std::string> names;
    for (auto s : {InitStatus::Ok, InitStatus::TooFewMatches, InitStatus::TooFewInliers, InitStatus::Degenerate,
                   InitStatus::TooFewPoints}) {
      const std::string name = toString(s);
      check(!name.empty(), "toString 비어 있지 않음");
      names.insert(name);
    }
    check(names.size() == 5, "toString 값이 서로 다름");
  }

  if (failures == 0) std::cout << "initializer_test: all passed\n";
  return failures == 0 ? 0 : 1;
}
