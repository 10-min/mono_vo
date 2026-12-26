// 시퀀스 전체에 VisualOdometry 를 돌려 프레임별 결과, 사건 로그, 지도별 TUM 궤적을 저장한다.
// usage: run_vo <sequence_dir> [out_dir=results] [max_frames] [--ba]
// --ba: 키프레임마다 Local BA 를 돌린다 (기본은 끔).
// 재초기화마다 world 와 스케일이 새로 정해지므로 궤적은 지도(map_id)마다 파일을 따로 만든다.
#include "mono_vo/euroc_dataset.hpp"
#include "mono_vo/trajectory_writer.hpp"
#include "mono_vo/visual_odometry.hpp"

#include <opencv2/core.hpp>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <string>

int main(int argc, char** argv) {
  bool use_ba = false;
  {
    int kept = 1;
    for (int i = 1; i < argc; ++i) {
      if (std::string(argv[i]) == "--ba") use_ba = true;
      else argv[kept++] = argv[i];
    }
    argc = kept;
  }
  if (argc < 2 || argc > 4) {
    std::cerr << "usage: run_vo <sequence_dir> [out_dir=results] [max_frames] [--ba]\n";
    return 2;
  }
  try {
    const mono_vo::EurocDataset dataset(argv[1]);
    const std::filesystem::path out_dir = argc >= 3 ? argv[2] : "results";
    const std::size_t count =
        argc == 4 ? std::min<std::size_t>(std::stoul(argv[3]), dataset.frames().size()) : dataset.frames().size();
    std::filesystem::create_directories(out_dir);

    mono_vo::VoConfig config;
    config.use_local_ba = use_ba;
    mono_vo::VisualOdometry vo(dataset.camera().K, config);
    std::ofstream frames_csv(out_dir / "vo_frames.csv");
    frames_csv << "frame,timestamp_ns,state,has_pose,map_id,map_points,pnp_matches,pnp_inliers,time_ms,"
                  "tracked_points,tri_candidates,tri_added,tri_rej_infinite,tri_rej_depth,tri_rej_angle,tri_rej_reproj,mean_brightness,ba_applied,ba_rmse_before,ba_rmse_after\n";
    std::ofstream log(out_dir / "vo_log.txt");
    std::map<int, std::unique_ptr<mono_vo::TrajectoryWriter>> writers;
    std::map<int, std::size_t> map_frames;

    std::size_t with_pose = 0, failures = 0, inits = 0, ba_ran = 0, ba_applied = 0;
    for (std::size_t i = 0; i < count; ++i) {
      const cv::Mat image = dataset.loadUndistorted(i);
      const auto begin = std::chrono::steady_clock::now();
      const mono_vo::FrameResult r = vo.process(image);
      const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();

      frames_csv << i << ',' << dataset.frames()[i].timestamp_ns << ','
                 << (r.state == mono_vo::VoState::Tracking ? "tracking" : "initializing") << ',' << r.has_pose << ','
                 << r.map_id << ',' << r.map_points << ',' << r.pnp_matches << ',' << r.pnp_inliers << ',' << ms << ',' << r.tracked_points << ','
                 << r.triangulation.candidates << ',' << r.triangulation.added << ',' << r.triangulation.rejected_infinite << ','
                 << r.triangulation.rejected_depth << ',' << r.triangulation.rejected_angle << ','
                 << r.triangulation.rejected_reproj << ',' << cv::mean(image)[0] << ',' << r.ba.applied << ','
                 << r.ba.rmse_before_px << ',' << r.ba.rmse_after_px << '\n';
      if (r.ba.keyframes > 0) {
        ++ba_ran;
        if (r.ba.applied) ++ba_applied;
      }
      if (!r.event.empty()) {
        log << "frame " << i << " (map " << r.map_id << "): " << r.event << '\n';
        if (r.event.find("pnp 실패") != std::string::npos) ++failures;
        if (r.event.find("init: 성공") != std::string::npos) ++inits;
      }
      if (!r.has_pose) continue;
      ++with_pose;
      ++map_frames[r.map_id];

      // X_cam = R X_world + t  ->  T_world_cam = [R^T | -R^T t]
      Eigen::Matrix3d R;
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) R(a, b) = r.R(a, b);
      const Eigen::Vector3d t(r.t[0], r.t[1], r.t[2]);
      Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
      T.linear() = R.transpose();
      T.translation() = -R.transpose() * t;
      auto& writer = writers[r.map_id];
      if (!writer) {
        writer = std::make_unique<mono_vo::TrajectoryWriter>((out_dir / ("vo_map" + std::to_string(r.map_id) + ".tum")).string());
      }
      writer->append(dataset.frames()[i].timestamp_ns, T);
    }

    std::cout << "프레임 " << count << "장 중 자세 출력 " << with_pose << "장 ("
              << 100.0 * static_cast<double>(with_pose) / static_cast<double>(count) << "%)\n"
              << "초기화 성공 " << inits << "회, PnP 실패 " << failures << "회, 지도 " << map_frames.size() << "개\n";
    if (use_ba) std::cout << "Local BA: 키프레임 중 " << ba_ran << "번 실행, " << ba_applied << "번 적용\n";
    for (const auto& [id, n] : map_frames) std::cout << "  map " << id << ": " << n << "장\n";
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
  return 0;
}
