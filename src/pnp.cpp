#include "mono_vo/pnp.hpp"

#include <opencv2/calib3d.hpp>

namespace mono_vo {

std::optional<PnPResult> estimatePose(const std::vector<cv::Point3d>& map_points,
                                      const std::vector<cv::Point2f>& observations, const cv::Matx33d& K,
                                      const PnPConfig& config) {
  if (map_points.size() != observations.size() || map_points.size() < 4 ||
      map_points.size() < config.min_inliers) {
    return std::nullopt;
  }

  cv::Mat rvec, tvec, inliers;
  const bool ok = cv::solvePnPRansac(map_points, observations, cv::Mat(K), cv::noArray(), rvec, tvec,
                                     false, config.max_iterations,
                                     static_cast<float>(config.ransac_threshold_px), config.confidence,
                                     inliers, cv::SOLVEPNP_EPNP);
  if (!ok || inliers.rows < 0 || static_cast<std::size_t>(inliers.rows) < config.min_inliers) {
    return std::nullopt;
  }

  // inlier 만으로 한 번 더 다듬는다 (EPnP 는 최소 표본 기반이라 잡음에 민감하다).
  std::vector<cv::Point3d> in3;
  std::vector<cv::Point2f> in2;
  PnPResult result;
  for (int i = 0; i < inliers.rows; ++i) {
    const auto idx = static_cast<std::size_t>(inliers.at<int>(i));
    in3.push_back(map_points[idx]);
    in2.push_back(observations[idx]);
    result.inlier_index.push_back(idx);
  }
  cv::solvePnP(in3, in2, cv::Mat(K), cv::noArray(), rvec, tvec, true, cv::SOLVEPNP_ITERATIVE);

  cv::Mat Rm;
  cv::Rodrigues(rvec, Rm);
  result.R = cv::Matx33d(Rm);
  result.t = cv::Vec3d(tvec);
  return result;
}

}  // namespace mono_vo
