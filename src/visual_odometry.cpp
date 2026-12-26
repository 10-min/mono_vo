#include "mono_vo/visual_odometry.hpp"

#include <cstdio>

#include <algorithm>

namespace mono_vo {

FrameResult VisualOdometry::process(const cv::Mat& undistorted_image) {
  tracker_.process(undistorted_image);
  const auto& points = tracker_.points();
  FrameResult result = state_ == VoState::Initializing ? initializing(points) : tracking(points);
  result.tracked_points = points.size();
  ++frame_;
  return result;
}

void VisualOdometry::resetCandidate(const std::vector<TrackedPoint>& points) {
  candidate_.clear();
  for (const auto& p : points) candidate_[p.id] = p.position;
  candidate_frame_ = frame_;
}

FrameResult VisualOdometry::initializing(const std::vector<TrackedPoint>& points) {
  FrameResult out;
  out.state = VoState::Initializing;
  if (candidate_.empty()) {
    resetCandidate(points);
    out.event = "init: 후보 프레임 선택";
    return out;
  }

  std::vector<std::uint64_t> ids;
  std::vector<cv::Point2f> pts0, pts1;
  for (const auto& p : points) {
    const auto it = candidate_.find(p.id);
    if (it == candidate_.end()) continue;
    ids.push_back(p.id);
    pts0.push_back(it->second);
    pts1.push_back(p.position);
  }

  const bool too_old = static_cast<int>(frame_ - candidate_frame_) > config_.init_max_wait_frames;
  if (ids.size() < config_.init_min_shared || too_old) {
    resetCandidate(points);
    out.event = too_old ? "init: 후보가 오래돼 새로 선택" : "init: 공유 점 부족으로 후보를 새로 선택";
    return out;
  }

  std::vector<double> moved;
  for (std::size_t i = 0; i < ids.size(); ++i) moved.push_back(cv::norm(pts1[i] - pts0[i]));
  std::nth_element(moved.begin(), moved.begin() + moved.size() / 2, moved.end());
  if (moved[moved.size() / 2] < config_.init_min_parallax_px) return out;  // 아직 시차 부족, 기다린다

  const InitResult init = initialize(pts0, pts1, K_, config_.init);
  if (init.status != InitStatus::Ok) {
    out.event = std::string("init: 연기 (") + toString(init.status) + ")";
    return out;
  }

  map_ = Map{};
  Keyframe first, second;
  second.R = init.R;
  second.t = init.t;
  for (std::size_t i = 0; i < ids.size(); ++i) {
    first.observations[ids[i]] = pts0[i];
    second.observations[ids[i]] = pts1[i];
  }
  for (std::size_t k = 0; k < init.points.size(); ++k) {
    map_.points[ids[init.point_index[k]]] = init.points[k];
  }
  map_.keyframes = {first, second};

  state_ = VoState::Tracking;
  ++map_id_;
  map_origin_frame_ = candidate_frame_;
  candidate_.clear();

  out.state = VoState::Tracking;
  out.has_pose = true;
  out.R = init.R;
  out.t = init.t;
  out.map_points = map_.points.size();
  out.map_id = map_id_;
  out.map_origin_frame = map_origin_frame_;
  out.event = "init: 성공 (지도점 " + std::to_string(map_.points.size()) + ")";
  return out;
}

FrameResult VisualOdometry::tracking(const std::vector<TrackedPoint>& points) {
  FrameResult out;
  out.map_id = map_id_;
  out.map_origin_frame = map_origin_frame_;

  std::vector<cv::Point3d> pts3;
  std::vector<cv::Point2f> pts2;
  for (const auto& p : points) {
    const auto it = map_.points.find(p.id);
    if (it == map_.points.end()) continue;
    pts3.push_back(it->second);
    pts2.push_back(p.position);
  }

  out.pnp_matches = pts3.size();
  const auto pose = estimatePose(pts3, pts2, K_, config_.pnp);
  if (!pose) {
    out.event = "pnp 실패 (대응 " + std::to_string(pts3.size()) + "개): 지도를 버리고 재초기화";
    map_ = Map{};
    state_ = VoState::Initializing;
    resetCandidate(points);
    out.state = VoState::Initializing;
    return out;
  }

  out.state = VoState::Tracking;
  out.has_pose = true;
  out.R = pose->R;
  out.t = pose->t;
  out.pnp_inliers = pose->inlier_index.size();

  if (shouldAddKeyframe(map_.keyframes.back(), points, config_.keyframe)) {
    Keyframe kf;
    kf.R = pose->R;
    kf.t = pose->t;
    for (const auto& p : points) kf.observations[p.id] = p.position;
    const std::size_t added =
        triangulateNewPoints(map_, map_.keyframes.back(), kf, K_, config_.keyframe, &out.triangulation);
    map_.keyframes.push_back(std::move(kf));
    out.event = "키프레임: 지도점 +" + std::to_string(added);
    if (config_.use_local_ba) {
      out.ba = localBundleAdjustment(map_, K_, config_.ba);
      if (out.ba.applied) {
        // 현재 프레임이 키프레임이므로 다듬어진 자세를 출력한다.
        out.R = map_.keyframes.back().R;
        out.t = map_.keyframes.back().t;
        char buf[96];
        std::snprintf(buf, sizeof(buf), ", BA 적용 (재투영 %.2f -> %.2f px, 점 %zu)", out.ba.rmse_before_px,
                      out.ba.rmse_after_px, out.ba.points);
        out.event += buf;
      } else {
        out.event += ", BA 미적용";
      }
    }
  }
  out.map_points = map_.points.size();
  return out;
}

}  // namespace mono_vo
