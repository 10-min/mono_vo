#pragma once

#include "mono_vo/two_view.hpp"

#include <opencv2/core.hpp>

#include <cstddef>
#include <vector>

namespace mono_vo {

// 2-view 초기화 기준. 값은 모두 `가정`이며 T2-5 에서 V1_01 로 실측해 정한다.
struct InitConfig {
  PoseConfig pose;                     // T2-3 설정 재사용
  std::size_t min_inliers = 50;        // E 의 inlier 가 이보다 적으면 미룬다
  double min_triangulation_deg = 1.0;  // 점마다 두 시선 사이 각도. 이보다 작으면 그 점을 버린다
  double max_h_inlier_ratio = 0.95;    // H inlier 비율이 이 이상이면 순수 회전/평면으로 보고 미룬다
  double h_threshold_px = 3.0;         // findHomography RANSAC 임계값
};

enum class InitStatus {
  Ok,
  TooFewMatches,  // 입력 대응 부족(5개 미만), 두 입력 길이 불일치, 또는 E 추정 실패
  TooFewInliers,  // E 의 inlier 가 min_inliers 미만
  Degenerate,     // H inlier 비율이 max_h_inlier_ratio 이상 (순수 회전/평면)
  TooFewPoints,   // 삼각측량 후 유효한 3D점이 min_inliers 미만 (깊이 음수, 삼각각 작음)
};

struct InitResult {
  InitStatus status = InitStatus::TooFewMatches;
  cv::Matx33d R = cv::Matx33d::eye();  // X1 = R X0 + t. status == Ok 일 때만 유효
  cv::Vec3d t = {0, 0, 0};             // 단위 벡터
  std::vector<cv::Point3d> points;     // 카메라 0 좌표계의 3D점 (스케일 임의). status != Ok 면 비어 있다
  std::vector<std::size_t> point_index;  // points[i] 가 입력 대응의 몇 번째인지. points 와 같은 길이
  double reproj_error_px = 0.0;        // 두 프레임 관측 전체(점 수 x 2)의 평균 재투영 오차(픽셀, 유클리드 거리)
  double h_inlier_ratio = 0.0;         // 진단용: 전체 대응 중 H 의 inlier 비율
  double e_inlier_ratio = 0.0;         // 진단용: 전체 대응 중 E 의 inlier 비율
};

// status != Ok 면 초기화를 미룬 것이다. 이유는 status 로 알 수 있다.
InitResult initialize(const std::vector<cv::Point2f>& pts0, const std::vector<cv::Point2f>& pts1,
                      const cv::Matx33d& K, const InitConfig& config = {});

// 이유 출력용. 값마다 서로 다른 비어 있지 않은 문자열.
const char* toString(InitStatus status);

}  // namespace mono_vo
