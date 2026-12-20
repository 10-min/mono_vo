#pragma once
// 시험용 합성 두 시점 데이터.
// 규약: 카메라 0 좌표계의 점 X0 는 카메라 1 좌표계에서 X1 = R * X0 + t 이다.
//       (cv::recoverPose 가 돌려주는 R, t 와 같은 규약)
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include <cmath>
#include <vector>

namespace mono_vo::testing {

struct SceneConfig {
  cv::Vec3d rotation_axis = {0, 1, 0};
  double rotation_deg = 5.0;
  cv::Vec3d translation = {0.5, 0.0, 0.1};  // 카메라 1 좌표계 기준 (X1 = R X0 + t 의 t)
  int num_points = 200;
  double noise_px = 0.0;        // 관측 잡음의 표준편차
  double outlier_ratio = 0.0;   // pts1 을 무작위 위치로 바꿀 비율
  double planar_depth = 0.0;    // > 0: 모든 점을 카메라 0 의 Z = planar_depth 평면 위에 놓는다 (평면 퇴화 시험용)
  unsigned seed = 1;
};

struct TwoViewScene {
  cv::Matx33d K;
  cv::Size image_size;
  cv::Matx33d R;                        // X1 = R X0 + t
  cv::Vec3d t;
  std::vector<cv::Point3d> points;      // 카메라 0 좌표계의 3D점 (참값)
  std::vector<cv::Point2f> pts0, pts1;  // 관측 (픽셀). 같은 인덱스가 같은 점
  std::vector<bool> is_outlier;         // pts1 을 일부러 틀리게 만든 점
};

inline cv::Matx33d defaultCamera() {  // EuRoC cam0 와 비슷한 값
  return cv::Matx33d(458.0, 0, 367.0, 0, 457.0, 248.0, 0, 0, 1);
}

inline cv::Matx33d skew(const cv::Vec3d& v) {
  return cv::Matx33d(0, -v[2], v[1], v[2], 0, -v[0], -v[1], v[0], 0);
}

// 에센셜 행렬 E = [t]x R. 정규화 좌표 x0, x1 에 대해 x1ᵀ E x0 = 0.
inline cv::Matx33d essentialMatrix(const cv::Matx33d& R, const cv::Vec3d& t) { return skew(t) * R; }

inline TwoViewScene makeTwoViewScene(const SceneConfig& config = {}) {
  TwoViewScene scene;
  scene.K = defaultCamera();
  scene.image_size = cv::Size(752, 480);
  scene.t = config.translation;

  const cv::Vec3d axis = config.rotation_axis * (1.0 / cv::norm(config.rotation_axis));
  cv::Mat R;
  cv::Rodrigues(axis * (config.rotation_deg * CV_PI / 180.0), R);
  scene.R = cv::Matx33d(R);

  cv::RNG rng(config.seed);
  auto project = [&](const cv::Vec3d& X, cv::Point2f& pixel) {
    if (X[2] <= 0.1) return false;
    const cv::Vec3d x = scene.K * X;
    pixel = cv::Point2f(static_cast<float>(x[0] / x[2]), static_cast<float>(x[1] / x[2]));
    return pixel.x >= 0 && pixel.x < scene.image_size.width && pixel.y >= 0 && pixel.y < scene.image_size.height;
  };

  // 두 카메라 모두에서 보이는 점만 모은다. (카메라 0 앞쪽 4~10 m 의 상자 안)
  while (static_cast<int>(scene.points.size()) < config.num_points) {
    cv::Vec3d X0(rng.uniform(-4.0, 4.0), rng.uniform(-3.0, 3.0), rng.uniform(4.0, 10.0));
    if (config.planar_depth > 0) X0[2] = config.planar_depth;  // 난수 소비 순서는 그대로 둔다
    const cv::Vec3d X1 = scene.R * X0 + scene.t;
    cv::Point2f p0, p1;
    if (!project(X0, p0) || !project(X1, p1)) continue;
    scene.points.emplace_back(X0[0], X0[1], X0[2]);
    scene.pts0.push_back(p0);
    scene.pts1.push_back(p1);
  }

  // 잡음과 이상치는 관측에만 넣는다. (참값 points 는 그대로)
  scene.is_outlier.assign(scene.points.size(), false);
  for (std::size_t i = 0; i < scene.points.size(); ++i) {
    if (config.noise_px > 0) {
      scene.pts0[i] += cv::Point2f(static_cast<float>(rng.gaussian(config.noise_px)),
                                   static_cast<float>(rng.gaussian(config.noise_px)));
      scene.pts1[i] += cv::Point2f(static_cast<float>(rng.gaussian(config.noise_px)),
                                   static_cast<float>(rng.gaussian(config.noise_px)));
    }
    if (rng.uniform(0.0, 1.0) < config.outlier_ratio) {
      scene.pts1[i] = cv::Point2f(static_cast<float>(rng.uniform(0.0, scene.image_size.width * 1.0)),
                                  static_cast<float>(rng.uniform(0.0, scene.image_size.height * 1.0)));
      scene.is_outlier[i] = true;
    }
  }
  return scene;
}

}  // namespace mono_vo::testing
