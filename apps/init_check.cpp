// 실제 프레임 쌍에서 2-view 초기화를 실행해 수치를 출력하고, 대응을 그림으로 저장한다.
// usage: init_check <sequence_dir> [first_frame ...]   (생략하면 540 780 1080 1200 1440 600 240: 앞 5개는 초기화 성공, 뒤 2개는 순수 회전으로 연기)
#include "mono_vo/euroc_dataset.hpp"
#include "mono_vo/initializer.hpp"
#include "mono_vo/parallax.hpp"
#include "mono_vo/track_pair.hpp"
#include "mono_vo/two_view.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <set>
#include <string>
#include <vector>

namespace {

// 왼쪽 첫 프레임, 오른쪽 둘째 프레임. 3D점이 된 대응은 초록, 그 밖의 대응은 빨강.
cv::Mat drawPair(const cv::Mat& a, const cv::Mat& b, const mono_vo::Matches& matches,
                 const mono_vo::InitResult& result, const std::string& title) {
  cv::Mat left, right;
  cv::cvtColor(a, left, cv::COLOR_GRAY2BGR);
  cv::cvtColor(b, right, cv::COLOR_GRAY2BGR);
  cv::Mat view;
  cv::hconcat(left, right, view);

  const std::set<std::size_t> used(result.point_index.begin(), result.point_index.end());
  const cv::Point2f shift(static_cast<float>(a.cols), 0.f);
  for (std::size_t i = 0; i < matches.pts0.size(); ++i) {
    const bool ok = used.count(i) > 0;
    const cv::Scalar color = ok ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);
    cv::circle(view, matches.pts0[i], 3, color, -1);
    cv::circle(view, matches.pts1[i] + shift, 3, color, -1);
    cv::line(view, matches.pts0[i], matches.pts1[i] + shift, color, 1);
  }
  cv::putText(view, title, cv::Point(10, 20), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);
  return view;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: init_check <sequence_dir> [first_frame ...]\n";
    return 2;
  }
  try {
    const mono_vo::EurocDataset dataset(argv[1]);
    std::vector<std::size_t> firsts;
    for (int i = 2; i < argc; ++i) firsts.push_back(static_cast<std::size_t>(std::stoul(argv[i])));
    if (firsts.empty()) firsts = {540, 780, 1080, 1200, 1440, 600, 240};

    std::filesystem::create_directories("results");
    const auto load = [&](std::size_t i) { return dataset.loadUndistorted(i); };
    const std::size_t frame_count = dataset.frames().size();

    for (const std::size_t first : firsts) {
      if (first >= frame_count) {
        std::cout << "first=" << first << " -> 건너뜀 (프레임 수 " << frame_count << " 밖)\n";
        continue;
      }
      const auto second = mono_vo::findInitFrame(load, first, frame_count);
      if (!second) {
        std::cout << "first=" << first << " -> 연기 (20장 안에 시차가 충분한 프레임이 없음)\n";
        continue;
      }
      const cv::Mat a = load(first), b = load(*second);
      const mono_vo::Matches matches = mono_vo::trackPair(a, b);
      const mono_vo::InitResult result = mono_vo::initialize(matches.pts0, matches.pts1, dataset.camera().K);
      const double parallax = mono_vo::measureParallax(a, b).median_px;

      // 진단: initialize 는 퇴화(H)를 E 추정보다 먼저 판정하므로 Degenerate 일 때 E 비율이 비어 있다.
      // H 와 E 를 같이 보려고 E 만 따로 한 번 더 추정한다.
      const auto pose = mono_vo::estimateRelativePose(matches.pts0, matches.pts1, dataset.camera().K);
      const double e_ratio = pose ? static_cast<double>(pose->inliers) / matches.pts0.size() : 0.0;
      const auto e_inliers = pose ? pose->inliers : std::size_t{0};
      std::cout << std::fixed << std::setprecision(2) << "first=" << first << " second=" << *second
                << " parallax=" << parallax << "px matches=" << matches.pts0.size()
                << " status=" << mono_vo::toString(result.status) << " e_ratio=" << e_ratio
                << " h_ratio=" << result.h_inlier_ratio << " e_inliers=" << e_inliers
                << " points=" << result.points.size() << " reproj=" << result.reproj_error_px << "px\n";

      const std::string name = "results/init_" + std::to_string(first) + "_" + std::to_string(*second) + ".png";
      const std::string title = "frames " + std::to_string(first) + " -> " + std::to_string(*second) +
                                "  status " + mono_vo::toString(result.status) + "  points " +
                                std::to_string(result.points.size());
      cv::imwrite(name, drawPair(a, b, matches, result, title));
    }
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
  return 0;
}
