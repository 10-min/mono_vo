#pragma once

#include <opencv2/core.hpp>

#include <cstddef>
#include <optional>
#include <vector>

namespace mono_vo {

struct PnPConfig {
  double ransac_threshold_px = 3.0;  // 가정, 실측 필요
  double confidence = 0.999;
  int max_iterations = 100;          // 가정
  std::size_t min_inliers = 20;      // 가정, 실측 필요. 미만이면 실패
};

struct PnPResult {
  cv::Matx33d R;                          // X_cam = R X_world + t (initialize 와 같은 규약)
  cv::Vec3d t;                            // 스케일 있음 (지도점의 스케일을 따른다)
  std::vector<std::size_t> inlier_index;  // 입력 대응 중 inlier 의 인덱스
};

// map_points[i] 와 observations[i] 가 같은 점 (observations 는 픽셀 좌표). 실패하면 std::nullopt.
std::optional<PnPResult> estimatePose(const std::vector<cv::Point3d>& map_points,
                                      const std::vector<cv::Point2f>& observations, const cv::Matx33d& K,
                                      const PnPConfig& config = {});

}  // namespace mono_vo
