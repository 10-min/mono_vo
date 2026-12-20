#pragma once

#include <opencv2/core.hpp>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace mono_vo {

struct TrackerConfig {
  std::size_t max_points = 200;  // 보충 후 목표 개수
  std::size_t min_points = 100;  // 이보다 적어지면 보충
  double quality = 0.01;         // goodFeaturesToTrack 품질 기준
  double min_distance = 20.0;    // 점 사이 최소 간격(px)
  double fb_threshold = 1.0;     // 앞뒤 추적 허용 오차(px)
};

// 추적 중인 점. id 는 점이 처음 만들어질 때 한 번 정해지고, 살아 있는 동안 바뀌지 않으며,
// 점이 사라진 뒤에도 다른 점에 다시 쓰이지 않는다. (지도점과 관측을 잇는 데 쓴다)
struct TrackedPoint {
  std::uint64_t id;
  cv::Point2f position;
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
  // 앞쪽 TrackResult::tracked 개가 이전 장에서 이어진 점이고, 그 뒤가 이번 장에 새로 보충된 점이다.
  const std::vector<TrackedPoint>& points() const { return points_; }

 private:
  void trackPoints(const cv::Mat& image);  // prev_image_ -> image 로 points_ 를 옮기고 거른다
  void replenish(const cv::Mat& image);    // points_ 가 모자라면 새 코너를 채운다

  TrackerConfig config_;
  cv::Mat prev_image_;
  std::vector<TrackedPoint> points_;
  std::uint64_t next_id_ = 0;  // 다음에 부여할 id
};

}  // namespace mono_vo
