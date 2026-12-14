// 전체 영상을 읽어 개수와 시각 순서를 확인하고, 보정 전후 비교 영상을 저장한다.
#include "mono_vo/euroc_dataset.hpp"

#include <opencv2/imgcodecs.hpp>

#include <filesystem>
#include <iostream>

int main(int argc, char** argv) {
  if (argc != 2 && argc != 3) {
    std::cerr << "usage: check_dataset <sequence_dir> [output_dir]\n";
    return 2;
  }
  try {
    const mono_vo::EurocDataset dataset(argv[1]);
    const std::filesystem::path output = argc == 3 ? argv[2] : "results";
    const auto& frames = dataset.frames();
    for (std::size_t i = 0; i < frames.size(); ++i) dataset.loadUndistorted(i);

    cv::Mat side_by_side;
    cv::hconcat(dataset.loadRaw(0), dataset.loadUndistorted(0), side_by_side);
    std::filesystem::create_directories(output);
    const std::string image_path = (output / "undistort_check.png").string();
    if (!cv::imwrite(image_path, side_by_side)) {
      std::cerr << "cannot write: " << image_path << '\n';
      return 1;
    }
    std::cout << "frames: " << frames.size() << '\n'
              << "duration_s: " << (frames.back().timestamp_ns - frames.front().timestamp_ns) * 1e-9 << '\n'
              << "comparison (left raw, right undistorted): " << image_path << '\n';
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
  return 0;
}
