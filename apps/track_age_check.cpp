// 추적 나이별 에피폴라 거리. 기준 궤적(GT)의 상대 자세만 쓰므로 지도, 3D 점, 스케일, 추정 자세와 무관하다. (분석 전용)
// usage: track_age_check <sequence_dir> <gt_cam0.txt>   (gt 는 scripts/gt_to_tum.py 의 출력)
// 점의 첫 관측과 현재 관측은 GT 로 계산한 에피폴라 선 위에 있어야 한다. 추적 나이가 늘수록 거리가 커지면 2D 추적이 미끄러진 것이다.
#include "mono_vo/euroc_dataset.hpp"
#include "mono_vo/feature_tracker.hpp"
#include <Eigen/Geometry>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <algorithm>
using namespace mono_vo;
struct G { double t; Eigen::Isometry3d T; };
int main(int argc, char** argv) {
  const EurocDataset ds(argv[1]);
  std::vector<G> gt;
  { std::ifstream f(argv[2]); double t, x, y, z, qx, qy, qz, qw;
    while (f >> t >> x >> y >> z >> qx >> qy >> qz >> qw) { Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
      T.linear() = Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix(); T.translation() = Eigen::Vector3d(x, y, z); gt.push_back({t, T}); } }
  auto pose = [&](size_t i) { const double t = ds.frames()[i].timestamp_ns / 1e9; size_t b = 0; double bd = 1e9;
    for (size_t k = 0; k < gt.size(); ++k) { const double d = std::abs(gt[k].t - t); if (d < bd) { bd = d; b = k; } } return gt[b].T; };
  std::vector<Eigen::Isometry3d> P; for (size_t i = 0; i < ds.frames().size(); ++i) P.push_back(pose(i));
  const cv::Matx33d Kc = ds.camera().K; Eigen::Matrix3d K; for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) K(a, b) = Kc(a, b);
  const Eigen::Matrix3d Ki = K.inverse();
  FeatureTracker tr;
  struct Birth { size_t frame; cv::Point2f pos; };
  std::map<uint64_t, Birth> born;
  struct Acc { std::vector<double> d; };
  std::map<int, Acc> acc;
  auto bucket = [](size_t age) { return age < 5 ? 0 : age < 15 ? 1 : age < 40 ? 2 : age < 100 ? 3 : 4; };
  for (size_t i = 0; i < ds.frames().size(); ++i) {
    tr.process(ds.loadUndistorted(i));
    for (const auto& p : tr.points()) {
      auto [it, fresh] = born.emplace(p.id, Birth{i, p.position});
      if (fresh) continue;
      const size_t age = i - it->second.frame; if (age < 2) continue;
      const Eigen::Isometry3d rel = P[i].inverse() * P[it->second.frame];   // 출생 카메라 -> 현재 카메라
      const Eigen::Vector3d t = rel.translation(); if (t.norm() < 0.02) continue;   // 거의 안 움직였으면 에피폴라가 무의미
      Eigen::Matrix3d tx; tx << 0, -t.z(), t.y(), t.z(), 0, -t.x(), -t.y(), t.x(), 0;
      const Eigen::Matrix3d F = Ki.transpose() * tx * rel.linear() * Ki;
      const Eigen::Vector3d xb(it->second.pos.x, it->second.pos.y, 1), xn(p.position.x, p.position.y, 1);
      const Eigen::Vector3d l = F * xb;
      acc[bucket(age)].d.push_back(std::abs(xn.dot(l)) / std::hypot(l.x(), l.y()));
    }
  }
  const char* names[] = {"2~4장", "5~14장", "15~39장", "40~99장", "100장+"};
  for (int b = 0; b < 5; ++b) { auto& d = acc[b].d; if (d.empty()) continue; std::sort(d.begin(), d.end());
    size_t over = std::count_if(d.begin(), d.end(), [](double v) { return v > 3.0; });
    std::cout << "추적 나이 " << names[b] << ": n=" << d.size() << "  에피폴라 거리 중앙값 " << d[d.size() / 2] << "px  p90 " << d[d.size() * 9 / 10]
              << "px  3px 초과 " << 100.0 * over / d.size() << "%\n"; }
}
