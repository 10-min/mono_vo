// 합성 영상 검증: 영상을 (dx, dy) 만큼 옮기면, 추적된 점도 정확히 그만큼 옮겨 가야 한다.
#include "mono_vo/feature_tracker.hpp"

#include <opencv2/imgproc.hpp>

#include <cstdlib>
#include <iostream>

namespace {

// 고정 시드 잡음을 흐리게 만든 영상: 어느 방향으로든 추적하기 좋은 무늬가 있다.
cv::Mat makeTexture() {
  cv::Mat image(480, 640, CV_8UC1);
  cv::RNG rng(12345);
  rng.fill(image, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(image, image, cv::Size(0, 0), 2.0);
  return image;
}

cv::Mat shifted(const cv::Mat& image, double dx, double dy) {
  const cv::Mat transform = (cv::Mat_<double>(2, 3) << 1, 0, dx, 0, 1, dy);
  cv::Mat result;
  cv::warpAffine(image, result, transform, image.size(), cv::INTER_LINEAR, cv::BORDER_REFLECT);
  return result;
}

std::vector<cv::Point2f> positions(const std::vector<mono_vo::TrackedPoint>& points) {
  std::vector<cv::Point2f> result;
  for (const auto& point : points) result.push_back(point.position);
  return result;
}

}  // namespace

int main() {
  const double dx = 3.0;
  const double dy = 2.0;
  const double tolerance = 0.5;  // px

  mono_vo::TrackerConfig config;
  config.max_points = 50;
  config.min_points = 20;  // 첫 장에서 50개를 뽑고, 둘째 장에서는 보충하지 않는다
  mono_vo::FeatureTracker tracker(config);

  const cv::Mat image0 = makeTexture();
  tracker.process(image0);
  const std::vector<cv::Point2f> old_points = positions(tracker.points());
  if (old_points.size() < 30) {
    std::cerr << "FAIL: 첫 장에서 점이 너무 적음: " << old_points.size() << '\n';
    return EXIT_FAILURE;
  }

  const mono_vo::TrackResult result = tracker.process(shifted(image0, dx, dy));
  if (result.tracked < old_points.size() * 8 / 10) {
    std::cerr << "FAIL: 살아남은 점이 80% 미만: " << result.tracked << " / " << old_points.size() << '\n';
    return EXIT_FAILURE;
  }

  // 새 점마다 "(dx, dy) 만큼 되돌린 위치" 근처에 옛 점이 있어야 한다. 옛 점끼리는 20px 이상
  // 떨어져 있으므로 짝이 하나로 정해진다.
  int wrong = 0;
  for (const cv::Point2f& point : positions(tracker.points())) {
    bool found = false;
    for (const cv::Point2f& old_point : old_points) {
      // TODO 7-1 (직접 작성): 옛 점이 (dx, dy) 만큼 옮겨 간 위치를 expected 로 만든다.
      //   cv::Point2f 끼리는 더하기가 됩니다: old_point + cv::Point2f(..., ...)
      const cv::Point2f expected = old_point + cv::Point2f(dx, dy);
      // TODO 7-2 (직접 작성): point 와 expected 의 거리가 tolerance 보다 작으면 found = true
      //   거리는 cv::norm(point - expected) 입니다.
      if (cv::norm(point - expected) < tolerance) {
        found = true;
      }
    }
    if (!found) ++wrong;
  }
  if (wrong > 0) {
    std::cerr << "FAIL: 이동량이 맞지 않는 점 " << wrong << "개 (허용 오차 " << tolerance << "px)\n";
    return EXIT_FAILURE;
  }
  std::cout << "PASS: 점 " << tracker.points().size() << "개 모두 (" << dx << ", " << dy << ") px 이동과 일치\n";
  return EXIT_SUCCESS;
}
