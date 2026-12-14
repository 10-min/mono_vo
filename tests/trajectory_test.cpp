#include "mono_vo/trajectory_writer.hpp"

#include <cmath>
#include <fstream>
#include <iostream>
#include <string>

int main() {
  const std::string path = "trajectory_test.txt";
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(1, 2, 3);
  pose.linear() = Eigen::AngleAxisd(std::acos(-1.0) / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  mono_vo::TrajectoryWriter(path).append(1403715273000000042, pose);

  std::ifstream file(path);
  std::string stamp;
  double v[7];
  file >> stamp;
  for (double& value : v) file >> value;
  const double half = std::sqrt(0.5);
  const double expected[7] = {1, 2, 3, 0, 0, half, half};
  bool ok = static_cast<bool>(file) && stamp == "1403715273.000000042";
  for (int i = 0; i < 7; ++i) ok = ok && std::abs(v[i] - expected[i]) < 1e-8;
  if (!ok) std::cerr << "trajectory test failed, stamp=" << stamp << '\n';
  return ok ? 0 : 1;
}
