// 임시 폴더에 작은 가짜 데이터셋을 만들어 로더를 시험한다.
#include "mono_vo/euroc_dataset.hpp"

#include <opencv2/imgcodecs.hpp>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace fs = std::filesystem;

#define CHECK(condition)                                                 \
  do {                                                                   \
    if (!(condition)) {                                                  \
      std::cerr << "CHECK failed at line " << __LINE__ << ": " #condition "\n"; \
      std::exit(1);                                                      \
    }                                                                    \
  } while (false)

static std::string errorOf(const fs::path& root) {
  try {
    mono_vo::EurocDataset dataset(root.string());
    dataset.loadRaw(0);
  } catch (const std::runtime_error& e) {
    return e.what();
  }
  return "";
}

int main() {
  const fs::path root = fs::current_path() / "dataset_test_data";
  const fs::path cam = root / "mav0" / "cam0";
  fs::remove_all(root);
  fs::create_directories(cam / "data");

  std::ofstream(cam / "sensor.yaml")
      << "# comment\nsensor_type: camera\n"
         "T_BS:\n  cols: 4\n  rows: 4\n"
         "  data: [0.0, -1.0, 0.0, 1.0,\n         1.0, 0.0, 0.0, 2.0,\n"
         "         0.0, 0.0, 1.0, 3.0,\n         0.0, 0.0, 0.0, 1.0]\n"
         "resolution: [32, 24]\n"
         "intrinsics: [20.0, 21.0, 16.0, 12.0] #fu, fv, cu, cv\n"
         "distortion_coefficients: [0.0, 0.0, 0.0, 0.0]\n";
  // 일부러 시각 역순, Windows 줄바꿈으로 쓴다.
  std::ofstream(cam / "data.csv") << "#timestamp [ns],filename\r\n2000,b.png\r\n1000,a.png\r\n";
  const cv::Mat image(24, 32, CV_8UC1, cv::Scalar(100));
  cv::imwrite((cam / "data" / "a.png").string(), image);
  cv::imwrite((cam / "data" / "b.png").string(), image);

  {
    const mono_vo::EurocDataset dataset(root.string());
    CHECK(dataset.frames().size() == 2);
    CHECK(dataset.frames()[0].timestamp_ns == 1000);
    CHECK(dataset.camera().K(1, 1) == 21.0);
    CHECK(dataset.camera().T_body_cam.translation() == Eigen::Vector3d(1, 2, 3));
    CHECK(dataset.camera().T_body_cam.linear()(0, 1) == -1.0);
    // 왜곡 계수가 0이면 보정 결과는 원본과 같아야 한다.
    CHECK(cv::norm(dataset.loadUndistorted(0), image, cv::NORM_INF) == 0);
  }

  std::ofstream(cam / "data" / "a.png") << "broken";
  CHECK(errorOf(root).find("a.png") != std::string::npos);
  fs::remove(cam / "data" / "a.png");
  CHECK(errorOf(root).find("a.png") != std::string::npos);
  CHECK(errorOf(root / "nowhere").find("sensor.yaml") != std::string::npos);

  fs::remove_all(root);
  return 0;
}
