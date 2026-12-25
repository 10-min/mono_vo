// PnP 가 실패한 프레임마다, 직전 성공 프레임과 실패 프레임을 나란히 그려 results/analysis/ 에 저장한다. (분석 전용)
// usage: failure_view <sequence_dir> [out_dir=results/analysis]
//  왼쪽(직전 성공 프레임): 지도점 중 추정 자세와 3px 안에서 맞는 것은 초록, 안 맞는 것은 빨강, 지도점이 아닌 추적 점은 파랑
//  오른쪽(실패 프레임): 지도점은 주황, 그 밖의 추적 점은 파랑
#include "mono_vo/euroc_dataset.hpp"
#include "mono_vo/visual_odometry.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <filesystem>
#include <iostream>

using namespace mono_vo;

namespace {
struct Snapshot {
  cv::Mat image;
  FrameResult result;
  std::size_t frame = 0;
  std::vector<TrackedPoint> points;
  std::map<std::uint64_t, cv::Point3d> map_points;
};

cv::Mat annotate(const Snapshot& s, const cv::Matx33d& K, bool judged, const std::string& title) {
  cv::Mat view;
  cv::cvtColor(s.image, view, cv::COLOR_GRAY2BGR);
  std::size_t good = 0, bad = 0, other = 0;
  for (const auto& p : s.points) {
    const auto it = s.map_points.find(p.id);
    cv::Scalar color(255, 128, 0);  // 파랑: 지도점이 아님
    if (it != s.map_points.end()) {
      if (!judged) {
        color = cv::Scalar(0, 140, 255);  // 주황: 지도점 (자세가 없어 판정하지 않음)
        ++good;
      } else {
        const cv::Vec3d c = s.result.R * cv::Vec3d(it->second.x, it->second.y, it->second.z) + s.result.t;
        const cv::Vec3d q = K * c;
        const double e = c[2] > 0 ? cv::norm(cv::Point2d(q[0] / q[2], q[1] / q[2]) - cv::Point2d(p.position)) : 1e9;
        if (e < 3.0) {
          color = cv::Scalar(0, 200, 0);
          ++good;
        } else {
          color = cv::Scalar(0, 0, 230);
          ++bad;
        }
      }
    } else {
      ++other;
    }
    cv::circle(view, p.position, 3, color, -1);
  }
  const std::string counts = judged ? "map ok " + std::to_string(good) + "  map bad " + std::to_string(bad) + "  other " + std::to_string(other)
                                    : "map " + std::to_string(good) + "  other " + std::to_string(other);
  cv::putText(view, title, cv::Point(8, 20), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 255, 255), 2);
  cv::putText(view, counts, cv::Point(8, 42), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 255, 255), 2);
  return view;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 2 || argc > 3) {
    std::cerr << "usage: failure_view <sequence_dir> [out_dir=results/analysis]\n";
    return 2;
  }
  try {
    const EurocDataset dataset(argv[1]);
    const std::filesystem::path out_dir = argc == 3 ? argv[2] : "results/analysis";
    std::filesystem::create_directories(out_dir);
    VisualOdometry vo(dataset.camera().K);

    Snapshot last_good;
    bool have_good = false;
    int saved = 0;
    for (std::size_t i = 0; i < dataset.frames().size(); ++i) {
      Snapshot now;
      now.image = dataset.loadUndistorted(i);
      now.frame = i;
      now.result = vo.process(now.image);
      now.points = vo.trackedPoints();
      now.map_points = vo.map().points;  // 실패하면 process 가 지도를 비우므로 실패 프레임은 아래에서 직전 지도를 쓴다

      if (now.result.event.rfind("pnp 실패", 0) == 0 && have_good) {
        Snapshot failed = now;
        failed.map_points = last_good.map_points;  // 실패 직전의 지도점 id 로 칠한다
        const cv::Mat left = annotate(last_good, dataset.camera().K, true,
                                      "last good f" + std::to_string(last_good.frame) + "  matches " + std::to_string(last_good.result.pnp_matches) +
                                          " inliers " + std::to_string(last_good.result.pnp_inliers));
        const cv::Mat right = annotate(failed, dataset.camera().K, false,
                                       "FAILED f" + std::to_string(i) + "  matches " + std::to_string(now.result.pnp_matches));
        cv::Mat both;
        cv::hconcat(left, right, both);
        cv::imwrite((out_dir / ("fail_" + std::to_string(i) + ".png")).string(), both);
        ++saved;
      }
      if (now.result.has_pose && now.result.state == VoState::Tracking) {
        last_good = now;
        have_good = true;
      }
    }
    std::cout << "저장한 실패 프레임 그림: " << saved << "장 (" << out_dir.string() << ")\n";
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
  return 0;
}
