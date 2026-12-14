#include "mono_vo/trajectory_writer.hpp"

#include <iomanip>
#include <stdexcept>

namespace mono_vo {

TrajectoryWriter::TrajectoryWriter(const std::string& path) : path_(path), file_(path) {
  if (!file_) throw std::runtime_error("cannot write: " + path_);
  file_ << std::fixed << std::setprecision(9);
}

void TrajectoryWriter::append(std::int64_t timestamp_ns, const Eigen::Isometry3d& T_world_cam) {
  const Eigen::Vector3d t = T_world_cam.translation();
  const Eigen::Quaterniond q(T_world_cam.linear());
  // double 로 바꾸면 ns 단위가 사라지므로 정수로 나눠 쓴다.
  file_ << timestamp_ns / 1000000000 << '.' << std::setw(9) << std::setfill('0')
        << timestamp_ns % 1000000000 << std::setfill(' ') << ' ' << t.x() << ' ' << t.y() << ' '
        << t.z() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n'
        << std::flush;
  if (!file_) throw std::runtime_error("cannot write: " + path_);
}

}  // namespace mono_vo
