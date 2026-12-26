#pragma once

#include "mono_vo/bundle_adjustment.hpp"
#include "mono_vo/feature_tracker.hpp"
#include "mono_vo/initializer.hpp"
#include "mono_vo/map.hpp"
#include "mono_vo/pnp.hpp"

#include <opencv2/core.hpp>

#include <cstddef>
#include <map>
#include <string>

namespace mono_vo {

struct VoConfig {
  TrackerConfig tracker;
  InitConfig init;
  PnPConfig pnp;
  KeyframeConfig keyframe;
  bool use_local_ba = false;           // 키프레임을 만들 때마다 Local BA 를 돌린다. 기본은 꺼짐 (T5-3 에서 전후를 비교)
  BaConfig ba;
  double init_min_parallax_px = 15.0;  // 이 이동량(중앙값) 이상일 때만 초기화를 시도. 가정 (ParallaxConfig 와 같은 값)
  std::size_t init_min_shared = 50;    // 초기화 후보와 공유하는 점이 이보다 적으면 후보를 새로 잡는다. 가정
  int init_max_wait_frames = 30;       // 후보를 잡은 뒤 이만큼 지나도 초기화가 안 되면 후보를 새로 잡는다. 가정
};

enum class VoState { Initializing, Tracking };

// 한 프레임을 처리한 결과.
struct FrameResult {
  VoState state = VoState::Initializing;  // 이 프레임을 처리한 뒤의 상태
  bool has_pose = false;
  cv::Matx33d R = cv::Matx33d::eye();  // X_cam = R X_world + t. world 는 map_origin_frame 의 카메라 좌표계
  cv::Vec3d t = cv::Vec3d(0, 0, 0);
  std::size_t map_points = 0;
  std::size_t tracked_points = 0;     // 이 프레임에서 추적 중인 점 수 (지도점 여부와 무관)
  std::size_t pnp_matches = 0;        // PnP 에 넣은 2D-3D 대응 수
  std::size_t pnp_inliers = 0;
  int map_id = -1;                    // 초기화에 성공할 때마다 1 씩 증가. 같은 id 의 자세만 한 궤적으로 이어진다
  std::size_t map_origin_frame = 0;   // world 가 된 프레임의 번호
  TriangulationStats triangulation;   // 이 프레임이 키프레임이면 새 점 삼각측량의 후보 수와 탈락 사유
  BaResult ba;                        // 이 프레임에서 Local BA 를 돌렸다면 그 결과 (돌리지 않았으면 keyframes == 0). applied 면 R, t 는 BA 로 다듬은 키프레임 자세
  std::string event;                  // 이 프레임에서 일어난 일 (없으면 빈 문자열)
};

// 영상을 한 장씩 넣으면 초기화, 추적, PnP, 키프레임 갱신을 거쳐 자세를 돌려준다.
// PnP 가 실패하면 실패를 event 에 적고 지도를 버린 뒤 다시 초기화한다.
class VisualOdometry {
 public:
  VisualOdometry(const cv::Matx33d& K, VoConfig config = {}) : K_(K), config_(config), tracker_(config.tracker) {}

  FrameResult process(const cv::Mat& undistorted_image);
  const Map& map() const { return map_; }
  // 지금 프레임에서 추적 중인 점 (분석용)
  const std::vector<TrackedPoint>& trackedPoints() const { return tracker_.points(); }

 private:
  FrameResult initializing(const std::vector<TrackedPoint>& points);
  FrameResult tracking(const std::vector<TrackedPoint>& points);
  void resetCandidate(const std::vector<TrackedPoint>& points);

  cv::Matx33d K_;
  VoConfig config_;
  FeatureTracker tracker_;
  VoState state_ = VoState::Initializing;
  Map map_;
  std::size_t frame_ = 0;  // 지금 처리 중인 프레임 번호

  // 초기화 후보: 이 프레임의 점 위치를 기억해 두고 이후 프레임과 비교한다.
  std::map<std::uint64_t, cv::Point2f> candidate_;
  std::size_t candidate_frame_ = 0;

  int map_id_ = -1;
  std::size_t map_origin_frame_ = 0;
};

}  // namespace mono_vo
