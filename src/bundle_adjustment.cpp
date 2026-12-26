#include "mono_vo/bundle_adjustment.hpp"

#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <vector>

namespace mono_vo {

namespace {

// params: 자세 [angle-axis(3), t(3)], point: world 좌표(3)
struct ReprojectionError {
  ReprojectionError(double u, double v, const cv::Matx33d& K) : u_(u), v_(v), K_(K) {}

  template <typename T>
  bool operator()(const T* const pose, const T* const point, T* residual) const {
    T p[3];
    ceres::AngleAxisRotatePoint(pose, point, p);
    p[0] += pose[3];
    p[1] += pose[4];
    p[2] += pose[5];
    if (p[2] <= T(1e-9)) {  // 카메라 뒤: 큰 값을 줘서 최적화가 이쪽으로 가지 않게 한다
      residual[0] = T(1e3);
      residual[1] = T(1e3);
      return true;
    }
    residual[0] = T(K_(0, 0)) * p[0] / p[2] + T(K_(0, 2)) - T(u_);
    residual[1] = T(K_(1, 1)) * p[1] / p[2] + T(K_(1, 2)) - T(v_);
    return true;
  }

  double u_, v_;
  cv::Matx33d K_;
};

struct Observation {
  std::size_t keyframe;  // map.keyframes 의 인덱스
  std::uint64_t id;
  cv::Point2f pixel;
};

double clippedRmse(const std::vector<Observation>& obs, const std::vector<std::array<double, 6>>& poses,
                   std::size_t first, const std::map<std::uint64_t, std::array<double, 3>>& points,
                   const cv::Matx33d& K, double clip) {
  double sum = 0.0;
  for (const auto& o : obs) {
    const auto& pose = poses[o.keyframe - first];
    const auto& X = points.at(o.id);
    double p[3];
    ceres::AngleAxisRotatePoint(pose.data(), X.data(), p);
    p[0] += pose[3];
    p[1] += pose[4];
    p[2] += pose[5];
    double e = clip;
    if (p[2] > 1e-9) {
      const double du = K(0, 0) * p[0] / p[2] + K(0, 2) - o.pixel.x;
      const double dv = K(1, 1) * p[1] / p[2] + K(1, 2) - o.pixel.y;
      e = std::min(std::sqrt(du * du + dv * dv), clip);
    }
    sum += e * e;
  }
  return std::sqrt(sum / static_cast<double>(obs.size()));
}

}  // namespace

BaResult localBundleAdjustment(Map& map, const cv::Matx33d& K, const BaConfig& config) {
  BaResult result;
  const std::size_t window = std::min(config.window, map.keyframes.size());
  if (window < 2) return result;
  const std::size_t first = map.keyframes.size() - window;
  result.keyframes = window;

  // 초기 오차가 reject_px 를 넘는 관측은 이상치로 보고 뺀다.
  auto initialError = [&](const Keyframe& kf, const cv::Point3d& X, const cv::Point2f& pixel) {
    const cv::Vec3d c = kf.R * cv::Vec3d(X.x, X.y, X.z) + kf.t;
    if (c[2] <= 1e-9) return 1e9;
    return std::hypot(K(0, 0) * c[0] / c[2] + K(0, 2) - pixel.x, K(1, 1) * c[1] / c[2] + K(1, 2) - pixel.y);
  };
  std::vector<std::map<std::uint64_t, bool>> keep(map.keyframes.size());

  // 창 안에서 (이상치를 뺀 뒤) 2번 이상 관측된 점만 최적화한다.
  std::map<std::uint64_t, int> count;
  for (std::size_t i = first; i < map.keyframes.size(); ++i)
    for (const auto& [id, p] : map.keyframes[i].observations) {
      auto pt = map.points.find(id);
      if (pt == map.points.end()) continue;
      if (initialError(map.keyframes[i], pt->second, p) > config.reject_px) continue;
      keep[i][id] = true;
      ++count[id];
    }

  std::vector<Observation> obs;
  std::map<std::uint64_t, std::array<double, 3>> points;
  for (std::size_t i = first; i < map.keyframes.size(); ++i)
    for (const auto& [id, p] : map.keyframes[i].observations) {
      auto it = count.find(id);
      if (it == count.end() || it->second < 2 || !keep[i].count(id)) continue;
      obs.push_back({i, id, p});
      const cv::Point3d& X = map.points.at(id);
      points[id] = {X.x, X.y, X.z};
    }
  if (obs.empty()) return result;
  result.points = points.size();
  result.observations = obs.size();

  std::vector<std::array<double, 6>> poses(window);
  for (std::size_t k = 0; k < window; ++k) {
    const Keyframe& kf = map.keyframes[first + k];
    cv::Vec3d aa;
    cv::Rodrigues(kf.R, aa);
    poses[k] = {aa[0], aa[1], aa[2], kf.t[0], kf.t[1], kf.t[2]};
  }

  result.rmse_before_px = clippedRmse(obs, poses, first, points, K, config.huber_px);

  ceres::Problem problem;
  for (const auto& o : obs) {
    problem.AddResidualBlock(
        new ceres::AutoDiffCostFunction<ReprojectionError, 2, 6, 3>(new ReprojectionError(o.pixel.x, o.pixel.y, K)),
        new ceres::HuberLoss(config.huber_px), poses[o.keyframe - first].data(), points[o.id].data());
  }
  problem.SetParameterBlockConstant(poses[0].data());  // 창의 가장 오래된 키프레임은 고정

  ceres::Solver::Options options;
  options.linear_solver_type = ceres::SPARSE_SCHUR;
  options.max_num_iterations = config.max_iterations;
  options.num_threads = 1;  // 실행을 결정적으로 유지한다
  options.logging_type = ceres::SILENT;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);

  const bool finite = std::all_of(poses.begin(), poses.end(), [](const auto& p) {
                        return std::all_of(p.begin(), p.end(), [](double v) { return std::isfinite(v); });
                      }) &&
                      std::all_of(points.begin(), points.end(), [](const auto& kv) {
                        return std::all_of(kv.second.begin(), kv.second.end(), [](double v) { return std::isfinite(v); });
                      });
  if (!summary.IsSolutionUsable() || !finite) return result;

  result.rmse_after_px = clippedRmse(obs, poses, first, points, K, config.huber_px);
  if (result.rmse_after_px > result.rmse_before_px * config.max_reproj_increase) return result;

  // 통과했을 때만 Map 에 쓴다
  for (std::size_t k = 1; k < window; ++k) {
    Keyframe& kf = map.keyframes[first + k];
    cv::Rodrigues(cv::Vec3d(poses[k][0], poses[k][1], poses[k][2]), kf.R);
    kf.t = cv::Vec3d(poses[k][3], poses[k][4], poses[k][5]);
  }
  for (const auto& [id, X] : points) map.points[id] = cv::Point3d(X[0], X[1], X[2]);
  result.applied = true;
  return result;
}

}  // namespace mono_vo
