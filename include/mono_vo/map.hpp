#pragma once

#include "mono_vo/feature_tracker.hpp"

#include <opencv2/core.hpp>

#include <cstddef>
#include <cstdint>
#include <map>
#include <vector>

namespace mono_vo {

// world 는 초기화의 카메라 0 좌표계이고, 스케일은 초기화가 정한 것을 끝까지 유지한다.
// 자세 규약은 X_cam = R X_world + t.
struct Keyframe {
  cv::Matx33d R = cv::Matx33d::eye();
  cv::Vec3d t = cv::Vec3d(0, 0, 0);
  std::map<std::uint64_t, cv::Point2f> observations;  // 추적 점 id -> 이 키프레임의 픽셀 좌표
};

struct Map {
  std::map<std::uint64_t, cv::Point3d> points;  // 추적 점 id -> world 좌표
  std::vector<Keyframe> keyframes;
};

struct KeyframeConfig {
  double min_median_parallax_px = 20.0;  // 마지막 키프레임 대비 중앙값 이동량. 가정, 실측 필요
  double min_tracked_ratio = 0.5;        // 마지막 키프레임의 점이 이만큼 못 남으면 키프레임. 가정, 실측 필요
  double min_triangulation_deg = 1.0;    // 새 점의 삼각각 하한
  double max_reproj_px = 2.0;            // 새 점의 재투영 오차 상한. 가정
};

// 현재 프레임이 새 키프레임이어야 하는지.
bool shouldAddKeyframe(const Keyframe& last, const std::vector<TrackedPoint>& current,
                       const KeyframeConfig& config = {});

// 두 키프레임에 모두 관측되고 아직 지도에 없는 점을 삼각측량해 지도에 더한다. 더한 개수를 돌려준다.
// 두 키프레임의 자세가 이미 world 스케일이므로 새 점도 같은 스케일을 따른다.
std::size_t triangulateNewPoints(Map& map, const Keyframe& a, const Keyframe& b, const cv::Matx33d& K,
                                 const KeyframeConfig& config = {});

}  // namespace mono_vo
