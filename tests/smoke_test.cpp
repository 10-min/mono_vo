// OpenCV와 Eigen이 컴파일, 링크, 실행되는지만 확인한다.
#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <iostream>

int main() {
  const cv::Mat cv_identity = cv::Mat::eye(3, 3, CV_64F);
  const Eigen::Matrix3d eigen_identity = Eigen::Matrix3d::Identity();
  if (cv::trace(cv_identity)[0] != 3.0 || eigen_identity.trace() != 3.0) {
    std::cerr << "smoke test failed\n";
    return 1;
  }
  return 0;
}
