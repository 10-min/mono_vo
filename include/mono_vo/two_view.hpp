#pragma once

#include <opencv2/core.hpp>

#include <cstddef>
#include <optional>
#include <vector>

namespace mono_vo {

struct PoseConfig {
  double ransac_prob = 0.999;
  double ransac_threshold_px = 1.0;  // 가정, 실측 필요
};

struct PoseResult {
  cv::Matx33d R;                   // X1 = R X0 + t (recoverPose 규약)
  cv::Vec3d t;                     // 단위 벡터 (스케일 임의)
  std::vector<uchar> inlier_mask;  // 입력 대응과 같은 길이. 0 이 아니면 inlier
  std::size_t inliers = 0;         // inlier_mask 에서 0 이 아닌 개수
};

// 두 프레임의 대응(픽셀 좌표, 같은 인덱스가 같은 점)으로 상대 자세를 추정한다.
// 대응이 5개 미만이거나 추정에 실패하면 std::nullopt.
std::optional<PoseResult> estimateRelativePose(const std::vector<cv::Point2f>& pts0,
                                               const std::vector<cv::Point2f>& pts1,
                                               const cv::Matx33d& K, const PoseConfig& config = {});

}  // namespace mono_vo
