// 전체 시퀀스에 FeatureTracker 를 돌려, 장마다 추적 개수를 CSV 로 저장한다.
// (이전 버전: results/track_step5.cpp.txt)
#include "mono_vo/euroc_dataset.hpp"
#include "mono_vo/feature_tracker.hpp"

#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "usage: track <sequence_dir>\n";
    return 2;
  }
  try {
    const mono_vo::EurocDataset dataset(argv[1]);
    mono_vo::FeatureTracker tracker;

    std::filesystem::create_directories("results");
    std::ofstream counts("results/track_counts.csv");
    counts << "frame,tracked,total\n";

    // 추적 영상: 이어서 추적된 점은 초록, 이번 장에 새로 보충된 점은 빨강.
    cv::VideoWriter video("results/tracking.mp4", cv::VideoWriter::fourcc('m', 'p', '4', 'v'), 20.0,
                          dataset.camera().image_size);
    if (!video.isOpened()) throw std::runtime_error("results/tracking.mp4 를 열 수 없음");

    for (std::size_t frame = 0; frame < dataset.frames().size(); ++frame) {
      const cv::Mat image = dataset.loadUndistorted(frame);
      const mono_vo::TrackResult result = tracker.process(image);
      counts << frame << ',' << result.tracked << ',' << result.total << '\n';

      cv::Mat view;
      cv::cvtColor(image, view, cv::COLOR_GRAY2BGR);
      const auto& points = tracker.points();
      for (std::size_t i = 0; i < points.size(); ++i) {
        const cv::Scalar color = i < result.tracked ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);
        cv::circle(view, points[i].position, 3, color, -1);
      }
      cv::putText(view, "frame " + std::to_string(frame) + "  tracked " + std::to_string(result.tracked) +
                            "  total " + std::to_string(result.total),
                  cv::Point(10, 20), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);
      video.write(view);
    }
    std::cout << "done. 마지막 장 추적 중인 점: " << tracker.points().size() << '\n';
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
  return 0;
}
