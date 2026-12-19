#include "mono_vo/parallax.hpp"

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include <algorithm>
#include <vector>

namespace mono_vo {

ParallaxResult measureParallax(const cv::Mat& a, const cv::Mat& b, const ParallaxConfig& config) {
  std::vector<cv::Point2f> points;
  cv::goodFeaturesToTrack(a, points, 200, 0.01, 20);
  if (points.empty()) return {};

  std::vector<cv::Point2f> next_points, back_points;
  std::vector<uchar> status, back_status;
  std::vector<float> error, back_error;
  cv::calcOpticalFlowPyrLK(a, b, points, next_points, status, error);
  cv::calcOpticalFlowPyrLK(b, a, next_points, back_points, back_status, back_error);

  std::vector<double> distances;  // 앞뒤 검사를 통과한 점의 이동량(px)
  for (std::size_t i = 0; i < points.size(); ++i) {
    // TODO 8-1 (직접 작성): 앞/뒤 추적 성공 AND 앞뒤 거리(points[i] 와 back_points[i])가
    //   config.fb_threshold 이하이면, 이동량 cv::norm(next_points[i] - points[i]) 를
    //   distances 에 push_back 한다. (T1-4 의 ok 조건과 같은 모양입니다)
    const double distance = cv::norm(points[i] - back_points[i]);
    if ((status[i] && back_status[i]) && distance <= config.fb_threshold) {
      distances.push_back(cv::norm(next_points[i] - points[i]));
    }
  }
  if (distances.empty()) return {};

  std::sort(distances.begin(), distances.end());
  ParallaxResult result;
  result.survivors = distances.size();
  // TODO 8-2 (직접 작성): 정렬된 distances 의 가운데 값을 result.median_px 에 넣는다.
  //   가운데 인덱스는 distances.size() / 2 입니다.
  result.median_px = distances[result.survivors / 2];
  return result;
}

bool isEnough(const ParallaxResult& result, const ParallaxConfig& config) {
  // TODO 8-3 (직접 작성): 중앙값이 config.min_median_px 이상 AND 점 개수가 config.min_points 이상
  return (result.median_px >= config.min_median_px) && (result.survivors >= config.min_points);  // <- 이 줄을 고치세요
}

std::optional<std::size_t> findInitFrame(const std::function<cv::Mat(std::size_t)>& load_frame,
                                         std::size_t first, std::size_t frame_count,
                                         const ParallaxConfig& config) {
  const cv::Mat base = load_frame(first);
  // TODO 8-4 (직접 작성): gap 을 1 부터 config.max_gap 까지 늘려 가며
  //   1) second = first + gap 이 frame_count 이상이면 반복을 멈춘다 (범위 밖)
  //   2) measureParallax(base, load_frame(second), config) 로 잰다
  //   3) isEnough 이면 second 를 돌려준다
  for (std::size_t gap = 1; gap <= config.max_gap; gap++) {
    std::size_t second = first + gap;
    if (second >= frame_count) {
      break;
    }
    if (isEnough(measureParallax(base, load_frame(second), config), config)) {
      return second;
    }
  }
  return std::nullopt;  // 못 찾으면 초기화를 미룬다
}

}  // namespace mono_vo
