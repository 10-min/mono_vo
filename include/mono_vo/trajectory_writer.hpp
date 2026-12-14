#pragma once

#include <Eigen/Geometry>

#include <cstdint>
#include <fstream>
#include <string>

namespace mono_vo {

// TUM 형식: "timestamp[s] tx ty tz qx qy qz qw". 자세는 카메라 → 세계(T_world_cam).
class TrajectoryWriter {
 public:
  explicit TrajectoryWriter(const std::string& path);
  void append(std::int64_t timestamp_ns, const Eigen::Isometry3d& T_world_cam);

 private:
  std::string path_;
  std::ofstream file_;
};

}  // namespace mono_vo
