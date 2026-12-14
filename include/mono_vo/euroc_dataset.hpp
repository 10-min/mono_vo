#pragma once

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace mono_vo {

struct CameraModel {
  cv::Matx33d K;                // pinhole 내부 파라미터
  cv::Vec4d distortion;         // k1, k2, p1, p2 (radial-tangential)
  cv::Size image_size;
  Eigen::Isometry3d T_body_cam; // cam 좌표의 점을 body 좌표로 옮기는 변환 (EuRoC T_BS)
};

struct Frame {
  std::int64_t timestamp_ns;
  std::string image_path;
};

// EuRoC ASL 형식의 cam0 를 읽는다. 문제가 있으면 경로를 담은 std::runtime_error 를 던진다.
class EurocDataset {
 public:
  // sequence_dir: mav0 를 포함한 폴더 (예: .../V1_01_easy)
  explicit EurocDataset(const std::string& sequence_dir);

  const CameraModel& camera() const { return camera_; }
  const std::vector<Frame>& frames() const { return frames_; }  // 시각순

  // 왜곡을 보정한 흑백 영상. 보정 후에도 내부 파라미터는 camera().K 이다.
  cv::Mat loadUndistorted(std::size_t index) const;
  cv::Mat loadRaw(std::size_t index) const;

 private:
  CameraModel camera_;
  std::vector<Frame> frames_;
  cv::Mat map_x_, map_y_;
};

}  // namespace mono_vo
