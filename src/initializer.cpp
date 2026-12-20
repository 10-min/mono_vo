#include "mono_vo/initializer.hpp"

#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <cmath>
#include <utility>

namespace mono_vo {

InitResult initialize(const std::vector<cv::Point2f>& pts0, const std::vector<cv::Point2f>& pts1,
                      const cv::Matx33d& K, const InitConfig& config) {
  // TODO(T2-4, 사용자 작성): 실패하면 해당 status 로 바로 반환 (points, point_index 는 비워 둔다)
  //  1. pts0.size() < 5 또는 길이 불일치 -> TooFewMatches
  //  2. estimateRelativePose(pts0, pts1, K, config.pose) 가 nullopt -> TooFewMatches
  //  3. pose.inliers < config.min_inliers -> TooFewInliers
  //     e_inlier_ratio = pose.inliers / pts0.size()
  //  4. 퇴화 감지: cv::findHomography(pts0, pts1, cv::RANSAC, config.h_threshold_px, mask)
  //     h_inlier_ratio = countNonZero(mask) / pts0.size(). H 가 비었으면 비율 0.
  //     비율 >= config.max_h_inlier_ratio -> Degenerate (진단용 비율은 채워서 반환)
  //  5. 삼각측량: P0 = K [I|0], P1 = K [R|t], cv::triangulatePoints 는 inlier 점만 넣는다.
  //     동차좌표를 나눠 3D점을 얻고, 다음을 만족하지 않는 점은 버린다.
  //       - 카메라 0, 1 좌표계에서 Z > 0 (cheirality)
  //       - 두 시선 사이 각도 >= config.min_triangulation_deg
  //     살아남은 점이 config.min_inliers 미만이면 TooFewPoints
  //  6. 재투영 오차: 살아남은 점을 두 프레임에 투영해 관측과의 유클리드 거리를 평균 (점 수 x 2 로 나눔)
  //  7. status = Ok, R, t, points, point_index, reproj_error_px 채우기
  InitResult result;
  if (pts0.size() < 5 || pts0.size() != pts1.size()) {
    return result;
  }

  // 퇴화 감지를 E 추정보다 먼저 한다. 순수 회전이면 E 추정 자체가 실패하는데,
  // 그때 사유가 TooFewMatches 가 아니라 Degenerate 여야 하기 때문이다.
  // findHomography 의 mask 는 최종 정제 전의 RANSAC 모델 기준이라 inlier 를 적게 센다
  // (실측: 거의 순수 회전에서 200점 중 175~179개). 정제된 H 로 전달 오차를 다시 재서 센다.
  cv::Mat h_mask;
  const cv::Mat H = cv::findHomography(pts0, pts1, cv::RANSAC, config.h_threshold_px, h_mask);
  std::size_t h_inliers = 0;
  if (!H.empty()) {
    std::vector<cv::Point2f> projected;
    cv::perspectiveTransform(pts0, projected, H);
    for (std::size_t i = 0; i < pts0.size(); ++i) {
      if (cv::norm(projected[i] - pts1[i]) <= config.h_threshold_px) ++h_inliers;
    }
  }
  result.h_inlier_ratio = static_cast<double>(h_inliers) / static_cast<double>(pts0.size());
  if (result.h_inlier_ratio >= config.max_h_inlier_ratio) {
    result.status = InitStatus::Degenerate;
    return result;
  }

  const auto pose = estimateRelativePose(pts0, pts1, K, config.pose);
  if (pose == std::nullopt) {
    return result;  // status 기본값 TooFewMatches
  }

  const std::size_t inliers = pose->inliers;
  const cv::Matx33d R = pose->R;
  const cv::Vec3d t = pose->t;

  result.e_inlier_ratio = static_cast<double>(inliers) / static_cast<double>(pts0.size());

  if (inliers < config.min_inliers) {
    result.status = InitStatus::TooFewInliers;
    return result;
  }

  std::vector<cv::Point2f> inlier_pts0, inlier_pts1;
  std::vector<size_t> inliers_index, point_index;

  inlier_pts0.reserve(inliers);
  inlier_pts1.reserve(inliers);
  for (size_t i = 0; i < pts0.size(); i++) {
    if (pose->inlier_mask[i]) {
      inlier_pts0.push_back(pts0[i]);
      inlier_pts1.push_back(pts1[i]);
      inliers_index.push_back(i);
    }
  }
  cv::Matx34d Rt(
    R(0,0), R(0,1), R(0,2), t(0),
    R(1,0), R(1,1), R(1,2), t(1),
    R(2,0), R(2,1), R(2,2), t(2)
  );

  cv::Mat P0(K * cv::Matx34d::eye());
  cv::Mat P1(
    K * Rt
  );

  cv::Mat pts_4d;
  cv::triangulatePoints(P0, P1, inlier_pts0, inlier_pts1, pts_4d);

  std::vector<cv::Point3d> pts_3d;
  double error_sum = 0.0;  // 살아남은 점의 재투영 오차 합 (두 프레임)

  for (int i = 0; i < pts_4d.cols; ++i) {
    double w = pts_4d.at<float>(3, i);          // 4번째 값 (동차 성분)
    if (std::abs(w) < 1e-9) continue;        // 무한원점이면 버린다
    cv::Vec4d X0(pts_4d.at<float>(0, i) / w,
                pts_4d.at<float>(1, i) / w,
                pts_4d.at<float>(2, i) / w,
              1);
    cv::Vec3d X1 = Rt * X0;
    cv::Vec3d C1 = -(R.t() * t);        // 카메라 1 중심 (카메라 0 좌표계)
    cv::Vec3d v0(X0[0], X0[1], X0[2]);                  // 카메라 0 → 점
    cv::Vec3d v1 = v0 - C1;             // 카메라 1 → 점
    double c = v0.dot(v1) / (cv::norm(v0) * cv::norm(v1));
    c = std::clamp(c, -1.0, 1.0);       // 부동소수 오차로 ±1 을 넘지 않게
    double deg = std::acos(c) * 180.0 / CV_PI;
    if (X0[2] <= 0 || X1[2] <= 0 || deg < config.min_triangulation_deg) {
      continue;
    }
    cv::Vec3d p0 = K * v0;
    cv::Vec3d p1 = K * X1;
    error_sum += cv::norm(cv::Point2d(p0[0] / p0[2], p0[1] / p0[2]) - cv::Point2d(pts0[inliers_index[i]]));
    error_sum += cv::norm(cv::Point2d(p1[0] / p1[2], p1[1] / p1[2]) - cv::Point2d(pts1[inliers_index[i]]));
    pts_3d.push_back(v0);
    point_index.push_back(inliers_index[i]);
  }

  if (pts_3d.size() < config.min_inliers) {
    result.status = InitStatus::TooFewPoints;
    return result;
  }

  result.status = InitStatus::Ok;
  result.R = R;
  result.t = t;
  result.points = std::move(pts_3d);
  result.point_index = std::move(point_index);
  result.reproj_error_px = error_sum / (2.0 * static_cast<double>(result.points.size()));
  return result;
}

const char* toString(InitStatus status) {
  // TODO(T2-4, 사용자 작성): 값마다 서로 다른 비어 있지 않은 문자열 (예: "ok", "too few matches", ...)
  switch (status) {
    case InitStatus::Ok: {
      return "ok";
    }
    case InitStatus::TooFewMatches: {
      return "too few matches";
    }
    case InitStatus::TooFewInliers: {
      return "too few inliers";
    }
    case InitStatus::Degenerate: {
      return "degenerate";
    }
    case InitStatus::TooFewPoints: {
      return "too few points";
    }
    default:
      break;
  }
  return "";
}

}  // namespace mono_vo
