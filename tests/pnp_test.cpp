// T3-2: 합성 장면(알려진 자세와 3D점)으로 PnP 자세 추정의 정확도와 실패 처리를 확인한다.
// 규약: X_cam = R X_world + t. 합성 장면의 world 는 카메라 0 좌표계, 카메라는 카메라 1 이다.
// 기준(가정): 회전 오차 0.5° 이하, 이동 오차 0.05 m 이하 (|t| ≈ 0.5 m). 실측은 PLAN 에 기록한다.
#include "mono_vo/pnp.hpp"
#include "synthetic_scene.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <set>
#include <string>

namespace {

constexpr double kMaxRotationDeg = 0.5;
constexpr double kMaxTranslationM = 0.05;

int failures = 0;

void check(bool ok, const std::string& what) {
  if (!ok) {
    std::cerr << "FAIL: " << what << '\n';
    ++failures;
  }
}

double rotationErrorDeg(const cv::Matx33d& R_est, const cv::Matx33d& R_true) {
  const cv::Matx33d delta = R_est * R_true.t();
  const double c = std::clamp((cv::trace(delta) - 1.0) / 2.0, -1.0, 1.0);
  return std::acos(c) * 180.0 / CV_PI;
}

struct Case {
  std::string name;
  mono_vo::testing::SceneConfig config;
  double max_rotation_deg;
  double max_translation_m;
};

}  // namespace

int main() {
  using namespace mono_vo;
  using mono_vo::testing::makeTwoViewScene;
  using mono_vo::testing::SceneConfig;

  // 1. 오차 지표가 틀린 규약을 잡아내는가 (시험 도구 점검)
  {
    const auto scene = makeTwoViewScene();
    check(rotationErrorDeg(scene.R, scene.R) < 1e-6, "metric: 같은 R 의 오차는 0");
    check(rotationErrorDeg(scene.R.t(), scene.R) > kMaxRotationDeg, "metric: R 과 Rᵀ 를 구분");
    check(cv::norm(scene.t - scene.t) < 1e-9, "metric: 같은 t 의 오차는 0");
    check(cv::norm(-scene.t - scene.t) > kMaxTranslationM, "metric: t 와 -t 를 구분");
  }

  // 2. 조건별 정확도 (시드 5개, 모든 시드가 기준을 만족)
  std::vector<Case> cases;
  {
    cases.push_back({"잡음 없음", {}, 0.01, 1e-3});

    SceneConfig noisy;
    noisy.noise_px = 0.5;
    cases.push_back({"잡음 0.5px", noisy, kMaxRotationDeg, kMaxTranslationM});

    SceneConfig outliers = noisy;
    outliers.outlier_ratio = 0.3;
    cases.push_back({"잡음 0.5px + 이상치 30%", outliers, kMaxRotationDeg, kMaxTranslationM});

    SceneConfig heavy;
    heavy.noise_px = 1.0;
    heavy.outlier_ratio = 0.3;
    cases.push_back({"잡음 1.0px + 이상치 30%", heavy, kMaxRotationDeg, kMaxTranslationM});

    SceneConfig other;  // 다른 회전축과 이동 방향
    other.rotation_axis = {1, 1, 0};
    other.rotation_deg = 8.0;
    other.translation = {-0.3, 0.2, 0.4};
    other.noise_px = 0.5;
    other.outlier_ratio = 0.2;
    cases.push_back({"다른 운동 + 이상치 20%", other, kMaxRotationDeg, kMaxTranslationM});
  }

  for (const auto& c : cases) {
    for (unsigned seed = 1; seed <= 5; ++seed) {
      SceneConfig config = c.config;
      config.seed = seed;
      const auto scene = makeTwoViewScene(config);
      const std::string label = c.name + " (seed " + std::to_string(seed) + ")";

      const auto result = estimatePose(scene.points, scene.pts1, scene.K);
      check(result.has_value(), label + ": 추정 성공");
      if (!result) continue;

      const double rot = rotationErrorDeg(result->R, scene.R);
      const double trans = cv::norm(result->t - scene.t);
      check(rot <= c.max_rotation_deg, label + ": 회전 오차 " + std::to_string(rot) + "°");
      check(trans <= c.max_translation_m, label + ": 이동 오차 " + std::to_string(trans) + " m");
      check(cv::norm(result->R * result->R.t() - cv::Matx33d::eye()) < 1e-6, label + ": R 은 회전행렬");

      // inlier_index: 범위, 중복 없음, 이상치 분리
      const auto& idx = result->inlier_index;
      const std::set<std::size_t> unique(idx.begin(), idx.end());
      check(unique.size() == idx.size(), label + ": inlier_index 중복");
      check(std::all_of(idx.begin(), idx.end(), [&](std::size_t i) { return i < scene.points.size(); }),
            label + ": inlier_index 범위");
      std::size_t leaked = 0, true_inliers = 0, kept = 0;
      for (std::size_t i = 0; i < scene.is_outlier.size(); ++i)
        if (!scene.is_outlier[i]) ++true_inliers;
      for (const std::size_t i : idx) {
        if (i >= scene.is_outlier.size()) continue;
        if (scene.is_outlier[i]) ++leaked;
        else ++kept;
      }
      check(leaked <= 0.05 * idx.size(), label + ": 이상치 유입 " + std::to_string(leaked) + "/" + std::to_string(idx.size()));
      check(kept >= 0.9 * true_inliers, label + ": 정상점 유지 " + std::to_string(kept) + "/" + std::to_string(true_inliers));
    }
  }

  // 3. 실패: 점 부족, 길이 불일치, min_inliers 미만
  {
    const auto scene = makeTwoViewScene();
    std::vector<cv::Point3d> few_points(scene.points.begin(), scene.points.begin() + 3);
    std::vector<cv::Point2f> few_obs(scene.pts1.begin(), scene.pts1.begin() + 3);
    check(!estimatePose(few_points, few_obs, scene.K).has_value(), "점 3개: nullopt");
    check(!estimatePose({}, {}, scene.K).has_value(), "점 0개: nullopt");

    auto shorter = scene.pts1;
    shorter.pop_back();
    check(!estimatePose(scene.points, shorter, scene.K).has_value(), "길이 불일치: nullopt");

    PnPConfig strict;
    strict.min_inliers = 1000;
    check(!estimatePose(scene.points, scene.pts1, scene.K, strict).has_value(), "min_inliers 1000: nullopt");

    SceneConfig small;
    small.num_points = 15;  // 기본 min_inliers(20) 미만
    const auto few = makeTwoViewScene(small);
    check(!estimatePose(few.points, few.pts1, few.K).has_value(), "점 15개(min_inliers 20 미만): nullopt");
  }

  // 4. 이상치가 대부분이면 실패해야 한다 (조용히 틀린 자세를 내지 않는다)
  {
    SceneConfig config;
    config.outlier_ratio = 0.95;
    config.seed = 3;
    const auto scene = makeTwoViewScene(config);
    const auto result = estimatePose(scene.points, scene.pts1, scene.K);
    if (result) {
      check(rotationErrorDeg(result->R, scene.R) <= kMaxRotationDeg && cv::norm(result->t - scene.t) <= kMaxTranslationM,
            "이상치 95%: 성공했다면 자세가 맞아야 함");
    }
  }

  if (failures == 0) std::cout << "pnp_test: all passed\n";
  return failures == 0 ? 0 : 1;
}
