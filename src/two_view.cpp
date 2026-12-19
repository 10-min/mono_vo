#include "mono_vo/two_view.hpp"

#include <opencv2/calib3d.hpp>

namespace mono_vo {

std::optional<PoseResult> estimateRelativePose(const std::vector<cv::Point2f>& pts0,
                                               const std::vector<cv::Point2f>& pts1,
                                               const cv::Matx33d& K, const PoseConfig& config) {
  // TODO(T2-3, 사용자 작성):
  //  1. 대응이 5개 미만이거나 pts0, pts1 길이가 다르면 nullopt
  //  2. cv::findEssentialMat(pts0, pts1, K, cv::RANSAC, config.ransac_prob, config.ransac_threshold_px, mask)
  //     E 가 비었거나 3x3 이 아니면 nullopt (여러 후보가 쌓여 나오는 경우도 확인)
  //  3. cv::recoverPose(E, pts0, pts1, K, R, t, mask) 로 R, t 와 cheirality 통과 점 갱신
  //  4. PoseResult 채우기: R, t(단위 벡터), inlier_mask(입력과 같은 길이), inliers(0 이 아닌 개수)
  if (pts0.size() < 5 || pts0.size() != pts1.size()) {
    return std::nullopt;
  }
  cv::Mat mask;
  cv::Mat E = cv::findEssentialMat(pts0, pts1, K, cv::RANSAC, config.ransac_prob, config.ransac_threshold_px, mask);
  if (E.empty()) {
    return std::nullopt;
  }
  cv::Matx33d R;
  cv::Vec3d t;
  const size_t inliers = cv::recoverPose(E, pts0, pts1, K, R, t, mask);
  if (inliers < 8) {
    return std::nullopt;
  }
  std::vector<cv::Point2f> inlier_pts0, inlier_pts1;
  inlier_pts0.reserve(inliers);
  inlier_pts1.reserve(inliers);
  for (size_t i = 0; i < pts0.size(); i++) {
    if (mask.at<uchar>(i, 0)) {
      inlier_pts0.push_back(pts0[i]);
      inlier_pts1.push_back(pts1[i]);
    }
  }
  std::vector<cv::Point2f> normalized_inlier_pts0, normalized_inlier_pts1;
  cv::undistortPoints(inlier_pts0, normalized_inlier_pts0, K, cv::Mat());
  cv::undistortPoints(inlier_pts1, normalized_inlier_pts1, K, cv::Mat());
  E = cv::findFundamentalMat(normalized_inlier_pts0, normalized_inlier_pts1, cv::FM_8POINT);
  if (E.empty()) {
    return std::nullopt;
  }
  if (cv::recoverPose(E, normalized_inlier_pts0, normalized_inlier_pts1, cv::Mat::eye(3, 3, CV_64F), R, t)) {
    PoseResult result { R, t, mask, inliers };
    return result;
  }

  return std::nullopt;
}

}  // namespace mono_vo
