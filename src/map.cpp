#include "mono_vo/map.hpp"

#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <cmath>

namespace mono_vo {

bool shouldAddKeyframe(const Keyframe& last, const std::vector<TrackedPoint>& current,
                       const KeyframeConfig& config) {
  std::vector<double> moved;
  for (const auto& p : current) {
    const auto it = last.observations.find(p.id);
    if (it != last.observations.end()) moved.push_back(cv::norm(p.position - it->second));
  }
  if (moved.empty() || last.observations.empty()) return true;

  const double ratio = static_cast<double>(moved.size()) / static_cast<double>(last.observations.size());
  std::nth_element(moved.begin(), moved.begin() + moved.size() / 2, moved.end());
  const double median = moved[moved.size() / 2];
  return median >= config.min_median_parallax_px || ratio < config.min_tracked_ratio;
}

std::size_t triangulateNewPoints(Map& map, const Keyframe& a, const Keyframe& b, const cv::Matx33d& K,
                                 const KeyframeConfig& config, TriangulationStats* stats) {
  TriangulationStats local;
  TriangulationStats& st = stats ? *stats : local;
  st = TriangulationStats{};
  // P = K [R | t]: world -> 픽셀
  auto projection = [&](const Keyframe& kf) {
    cv::Matx34d Rt(kf.R(0, 0), kf.R(0, 1), kf.R(0, 2), kf.t[0], kf.R(1, 0), kf.R(1, 1), kf.R(1, 2), kf.t[1],
                   kf.R(2, 0), kf.R(2, 1), kf.R(2, 2), kf.t[2]);
    return cv::Mat(cv::Matx34d(K * Rt));
  };
  const cv::Mat Pa = projection(a), Pb = projection(b);

  std::vector<std::uint64_t> ids;
  std::vector<cv::Point2d> xa, xb;
  for (const auto& [id, pa] : a.observations) {
    if (map.points.count(id)) continue;
    const auto it = b.observations.find(id);
    if (it == b.observations.end()) continue;
    ids.push_back(id);
    xa.emplace_back(pa);
    xb.emplace_back(it->second);
  }
  st.candidates = ids.size();
  if (ids.empty()) return 0;

  cv::Mat X4;
  cv::triangulatePoints(Pa, Pb, xa, xb, X4);  // double 입력이라 4xN CV_64F
  X4.convertTo(X4, CV_64F);

  const cv::Vec3d ca = -(a.R.t() * a.t), cb = -(b.R.t() * b.t);  // 카메라 중심 (world)
  const double min_cos = std::cos(config.min_triangulation_deg * CV_PI / 180.0);
  std::size_t added = 0;
  for (std::size_t i = 0; i < ids.size(); ++i) {
    const double w = X4.at<double>(3, static_cast<int>(i));
    if (std::abs(w) < 1e-12) {
      ++st.rejected_infinite;
      continue;
    }
    const cv::Vec3d X(X4.at<double>(0, static_cast<int>(i)) / w, X4.at<double>(1, static_cast<int>(i)) / w,
                      X4.at<double>(2, static_cast<int>(i)) / w);

    const cv::Vec3d xa_cam = a.R * X + a.t, xb_cam = b.R * X + b.t;
    if (xa_cam[2] <= 0 || xb_cam[2] <= 0) {
      ++st.rejected_depth;
      continue;
    }

    const cv::Vec3d va = X - ca, vb = X - cb;
    const double cos_angle = va.dot(vb) / (cv::norm(va) * cv::norm(vb));
    if (cos_angle > min_cos) {  // 삼각각이 하한보다 작다
      ++st.rejected_angle;
      continue;
    }

    const cv::Vec3d pa = K * xa_cam, pb = K * xb_cam;
    const double ea = cv::norm(cv::Point2d(pa[0] / pa[2], pa[1] / pa[2]) - xa[i]);
    const double eb = cv::norm(cv::Point2d(pb[0] / pb[2], pb[1] / pb[2]) - xb[i]);
    if (ea > config.max_reproj_px || eb > config.max_reproj_px) {
      ++st.rejected_reproj;
      continue;
    }

    map.points[ids[i]] = cv::Point3d(X[0], X[1], X[2]);
    ++added;
  }
  st.added = added;
  return added;
}

}  // namespace mono_vo
