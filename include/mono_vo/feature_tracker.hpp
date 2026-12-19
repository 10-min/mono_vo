#pragma once

#include <opencv2/core.hpp>

#include <cstddef>
#include <vector>

namespace mono_vo {

struct TrackerConfig {
  std::size_t max_points = 200;  // 보충 후 목표 개수
  std::size_t min_points = 100;  // 이보다 적어지면 보충
  double quality = 0.01;         // goodFeaturesToTrack 품질 기준
  double min_distance = 20.0;    // 점 사이 최소 간격(px)
  double fb_threshold = 1.0;     // 앞뒤 추적 허용 오차(px)
};

struct TrackResult {
  std::size_t tracked;  // 이전 장에서 살아남은 개수 (보충 전)
  std::size_t total;    // 보충 후 개수
};

// 영상을 한 장씩 넣으면 특징점을 이어서 추적하고, 모자라면 보충한다.
class FeatureTracker {
 public:
  explicit FeatureTracker(TrackerConfig config = {}) : config_(config) {}

  TrackResult process(const cv::Mat& image);
  const std::vector<cv::Point2f>& points() const { return points_; }

 private:
  void trackPoints(const cv::Mat& image);  // prev_image_ -> image 로 points_ 를 옮기고 거른다
  void replenish(const cv::Mat& image);    // points_ 가 모자라면 새 코너를 채운다

  TrackerConfig config_;
  cv::Mat prev_image_;
  std::vector<cv::Point2f> points_;
};

}  // namespace mono_vo
