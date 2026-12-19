// T2-1: 합성 두 시점 데이터가 약속한 규약(X1 = R X0 + t)을 지키는지 확인한다.
#include "synthetic_scene.hpp"

#include <cstdlib>
#include <iostream>

namespace {

int failures = 0;

void check(bool ok, const char* what) {
  if (!ok) {
    std::cerr << "FAIL: " << what << '\n';
    ++failures;
  }
}

cv::Vec3d normalized(const cv::Point2f& pixel, const cv::Matx33d& K) {
  return K.inv() * cv::Vec3d(pixel.x, pixel.y, 1.0);
}

}  // namespace

int main() {
  using namespace mono_vo::testing;

  // 1. 잡음 없는 데이터: 개수, 깊이, 이미지 안, 투영 일치
  {
    SceneConfig config;
    const TwoViewScene scene = makeTwoViewScene(config);
    check(static_cast<int>(scene.points.size()) == config.num_points, "점 개수");
    check(scene.pts0.size() == scene.points.size() && scene.pts1.size() == scene.points.size(), "관측 개수");

    double max_reproj = 0;
    bool depth_ok = true, inside_ok = true;
    for (std::size_t i = 0; i < scene.points.size(); ++i) {
      const cv::Vec3d X0(scene.points[i].x, scene.points[i].y, scene.points[i].z);
      const cv::Vec3d X1 = scene.R * X0 + scene.t;
      depth_ok = depth_ok && X0[2] > 0 && X1[2] > 0;
      const cv::Vec3d x1 = scene.K * X1;
      const cv::Point2f p1(static_cast<float>(x1[0] / x1[2]), static_cast<float>(x1[1] / x1[2]));
      max_reproj = std::max(max_reproj, cv::norm(p1 - scene.pts1[i]));
      inside_ok = inside_ok && scene.pts0[i].x >= 0 && scene.pts0[i].x < scene.image_size.width &&
                  scene.pts1[i].y >= 0 && scene.pts1[i].y < scene.image_size.height;
    }
    check(depth_ok, "두 카메라 모두 깊이가 양수");
    check(inside_ok, "관측이 이미지 안");
    check(max_reproj < 1e-3, "X1 = R X0 + t 로 투영한 위치가 관측과 일치");
    std::cout << "투영 최대 오차: " << max_reproj << " px\n";
  }

  // 2. 에피폴라 제약식: x1ᵀ E x0 = 0 (T2-3 에서 findEssentialMat 이 기대는 성질)
  {
    const TwoViewScene scene = makeTwoViewScene();
    const cv::Matx33d E = essentialMatrix(scene.R, scene.t);
    double max_residual = 0;
    for (std::size_t i = 0; i < scene.pts0.size(); ++i) {
      const cv::Vec3d x0 = normalized(scene.pts0[i], scene.K);
      const cv::Vec3d x1 = normalized(scene.pts1[i], scene.K);
      max_residual = std::max(max_residual, std::abs(x1.dot(E * x0)));
    }
    check(max_residual < 1e-5, "에피폴라 제약식 x1ᵀ E x0 ≈ 0");
    std::cout << "에피폴라 잔차 최대: " << max_residual << '\n';
  }

  // 3. 같은 시드는 같은 결과, 다른 시드는 다른 결과
  {
    SceneConfig a, b;
    b.seed = 2;
    const TwoViewScene s1 = makeTwoViewScene(a), s2 = makeTwoViewScene(a), s3 = makeTwoViewScene(b);
    check(s1.pts0 == s2.pts0 && s1.pts1 == s2.pts1, "같은 시드는 같은 결과");
    check(s1.pts0 != s3.pts0, "다른 시드는 다른 결과");
  }

  // 4. 잡음: 표준편차가 지정값에 가깝다
  {
    SceneConfig clean_config, noisy_config;
    clean_config.num_points = noisy_config.num_points = 2000;
    noisy_config.noise_px = 0.5;
    const TwoViewScene clean = makeTwoViewScene(clean_config), noisy = makeTwoViewScene(noisy_config);
    double sum_sq = 0;
    for (std::size_t i = 0; i < clean.pts0.size(); ++i) {
      const cv::Point2f d = noisy.pts0[i] - clean.pts0[i];
      sum_sq += d.x * d.x + d.y * d.y;
    }
    const double sigma = std::sqrt(sum_sq / (2.0 * clean.pts0.size()));
    check(sigma > 0.45 && sigma < 0.55, "잡음 표준편차 약 0.5 px");
    std::cout << "측정한 잡음 표준편차: " << sigma << " px\n";
  }

  // 5. 이상치: 비율이 맞고, 이상치가 아닌 점은 그대로이다
  {
    SceneConfig config;
    config.num_points = 1000;
    config.outlier_ratio = 0.3;
    const TwoViewScene scene = makeTwoViewScene(config);
    int outliers = 0;
    for (bool flag : scene.is_outlier) outliers += flag;
    check(outliers > 250 && outliers < 350, "이상치 비율 약 30%");

    const cv::Matx33d E = essentialMatrix(scene.R, scene.t);
    int inlier_bad = 0, outlier_good = 0;
    for (std::size_t i = 0; i < scene.pts0.size(); ++i) {
      const double residual =
          std::abs(normalized(scene.pts1[i], scene.K).dot(E * normalized(scene.pts0[i], scene.K)));
      if (!scene.is_outlier[i] && residual > 1e-5) ++inlier_bad;
      if (scene.is_outlier[i] && residual < 1e-5) ++outlier_good;
    }
    check(inlier_bad == 0, "이상치가 아닌 점은 제약식을 만족");
    check(outlier_good < 5, "이상치는 제약식을 어김");
    std::cout << "이상치 " << outliers << "/1000\n";
  }

  if (failures == 0) std::cout << "PASS\n";
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
