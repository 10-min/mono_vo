// T5-2: Local BA 를 합성 장면(알려진 자세와 3D점)으로 확인한다.
// 장면: 카메라가 옆으로 이동하는 키프레임 8개, 점 150개. 점마다 연속된 키프레임 구간에서 관측된다.
// 기본 창(5)이면 키프레임 3..7 이 창이고, 3 은 고정되며 0..2 는 창 밖이다.
#include "mono_vo/bundle_adjustment.hpp"

#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>
#include <random>
#include <set>
#include <string>

using namespace mono_vo;

namespace {
int g_failures = 0;
void check(bool ok, const std::string& what) {
  if (!ok) {
    ++g_failures;
    std::cerr << "FAIL: " << what << "\n";
  }
}

const cv::Matx33d K(458, 0, 320, 0, 458, 240, 0, 0, 1);
constexpr int kKeyframes = 8;
constexpr std::size_t kWindowFirst = 3;  // 기본 창(5)의 첫 키프레임. 고정된다.

cv::Matx33d rotation(const cv::Vec3d& axis_angle) {
  cv::Matx33d R;
  cv::Rodrigues(axis_angle, R);
  return R;
}

cv::Point2f project(const cv::Matx33d& R, const cv::Vec3d& t, const cv::Point3d& X, bool* in_front = nullptr) {
  const cv::Vec3d c = R * cv::Vec3d(X.x, X.y, X.z) + t;
  if (in_front) *in_front = c[2] > 0.1;
  const cv::Vec3d p = K * c;
  return {static_cast<float>(p[0] / p[2]), static_cast<float>(p[1] / p[2])};
}

double rotationErrorDeg(const cv::Matx33d& a, const cv::Matx33d& b) {
  cv::Vec3d r;
  cv::Rodrigues(a * b.t(), r);
  return cv::norm(r) * 180.0 / CV_PI;
}

cv::Vec3d center(const Keyframe& k) { return -(k.R.t() * k.t); }

struct Scene {
  Map truth;  // 참값
  Map map;    // 섞은 입력
};

struct SceneOptions {
  double obs_noise_px = 0.5;
  double pose_rot_deg = 0.6;   // 자유 키프레임에 주는 회전 오차
  double pose_trans = 0.03;    // 자유 키프레임에 주는 위치 오차 (m)
  double point_noise = 0.05;   // 지도점에 주는 위치 오차 (m)
  double outlier_ratio = 0.0;  // 창 안 관측 중 무작위 위치로 바꿀 비율
  unsigned seed = 1;
};

Scene makeScene(const SceneOptions& o) {
  std::mt19937 rng(o.seed);
  std::uniform_real_distribution<double> ux(-2.5, 2.5), uy(-1.5, 1.5), uz(4, 9), u01(0, 1), upix_x(0, 640), upix_y(0, 480);
  std::normal_distribution<double> nd(0, 1);

  Scene s;
  for (int i = 0; i < kKeyframes; ++i) {
    Keyframe k;
    k.R = rotation({0, 0.026 * i, 0.004 * i});  // 약 1.5° 씩 회전
    const cv::Vec3d c(0.25 * i, 0.02 * i, 0.05 * i);
    k.t = -(k.R * c);
    s.truth.keyframes.push_back(k);
  }
  for (std::uint64_t id = 0; id < 150; ++id) {
    const cv::Point3d X(ux(rng), uy(rng), uz(rng));
    s.truth.points[id] = X;
    const int first = static_cast<int>(u01(rng) * kKeyframes) % kKeyframes;
    const int len = 2 + static_cast<int>(u01(rng) * 7);
    for (int i = first; i < std::min(kKeyframes, first + len); ++i) {
      auto& kf = s.truth.keyframes[i];
      bool front = false;
      const cv::Point2f p = project(kf.R, kf.t, X, &front);
      if (front && p.x >= 0 && p.x < 640 && p.y >= 0 && p.y < 480) kf.observations[id] = p;
    }
  }

  s.map = s.truth;
  for (auto& kf : s.map.keyframes)
    for (auto& [id, p] : kf.observations) {
      p += cv::Point2f(static_cast<float>(nd(rng) * o.obs_noise_px), static_cast<float>(nd(rng) * o.obs_noise_px));
    }
  // 창 안 관측의 일부를 이상치로
  for (std::size_t i = kWindowFirst; i < s.map.keyframes.size(); ++i)
    for (auto& [id, p] : s.map.keyframes[i].observations)
      if (u01(rng) < o.outlier_ratio) p = cv::Point2f(static_cast<float>(upix_x(rng)), static_cast<float>(upix_y(rng)));
  // 자유 키프레임(창 안, 고정 제외)에 자세 오차
  for (std::size_t i = kWindowFirst + 1; i < s.map.keyframes.size(); ++i) {
    auto& kf = s.map.keyframes[i];
    cv::Vec3d axis(nd(rng), nd(rng), nd(rng));
    axis *= (o.pose_rot_deg * CV_PI / 180.0) / cv::norm(axis);
    cv::Vec3d dc(nd(rng), nd(rng), nd(rng));
    dc *= o.pose_trans / cv::norm(dc);
    const cv::Vec3d c = center(kf) + dc;
    kf.R = rotation(axis) * kf.R;
    kf.t = -(kf.R * c);
  }
  for (auto& [id, X] : s.map.points) {
    X.x += nd(rng) * o.point_noise;
    X.y += nd(rng) * o.point_noise;
    X.z += nd(rng) * o.point_noise;
  }
  return s;
}

// NaN 이 들어 있어도 "같다" 를 판정할 수 있도록 비트 단위로 비교한다.
template <typename T>
bool bitEqual(const T& a, const T& b) {
  return std::memcmp(&a, &b, sizeof(T)) == 0;
}

bool sameKeyframe(const Keyframe& a, const Keyframe& b) {
  if (!bitEqual(a.R, b.R) || !bitEqual(a.t, b.t)) return false;
  if (a.observations.size() != b.observations.size()) return false;
  for (const auto& [id, p] : a.observations) {
    auto it = b.observations.find(id);
    if (it == b.observations.end() || !bitEqual(it->second, p)) return false;
  }
  return true;
}

bool sameMap(const Map& a, const Map& b) {
  if (a.keyframes.size() != b.keyframes.size() || a.points.size() != b.points.size()) return false;
  for (std::size_t i = 0; i < a.keyframes.size(); ++i)
    if (!sameKeyframe(a.keyframes[i], b.keyframes[i])) return false;
  for (const auto& [id, X] : a.points) {
    auto it = b.points.find(id);
    if (it == b.points.end() || !bitEqual(it->second, X)) return false;
  }
  return true;
}

// 창 안(first 이후) 관측 횟수
std::map<std::uint64_t, int> windowObservationCount(const Map& m, std::size_t first) {
  std::map<std::uint64_t, int> n;
  for (std::size_t i = first; i < m.keyframes.size(); ++i)
    for (const auto& [id, p] : m.keyframes[i].observations) ++n[id];
  return n;
}

struct Errors {
  double rot_deg = 0, pos = 0, point_median = 0;  // 자유 키프레임 평균, 최적화 대상 점의 중앙값
  double scale = 1.0;  // 고정 키프레임에서 자유 키프레임까지 이동량이 참값의 몇 배인지 (최소제곱)
};

Errors measure(const Scene& s, const Map& m, std::size_t first) {
  Errors e;
  int n = 0;
  for (std::size_t i = first + 1; i < m.keyframes.size(); ++i, ++n) {
    e.rot_deg += rotationErrorDeg(m.keyframes[i].R, s.truth.keyframes[i].R);
    e.pos += cv::norm(center(m.keyframes[i]) - center(s.truth.keyframes[i]));
  }
  e.rot_deg /= n;
  e.pos /= n;
  double num = 0, den = 0;
  for (std::size_t i = first + 1; i < m.keyframes.size(); ++i) {
    const cv::Vec3d est = center(m.keyframes[i]) - center(m.keyframes[first]);
    const cv::Vec3d gt = center(s.truth.keyframes[i]) - center(s.truth.keyframes[first]);
    num += est.dot(gt);
    den += gt.dot(gt);
  }
  e.scale = num / den;
  const auto cnt = windowObservationCount(s.truth, first);
  std::vector<double> d;
  for (const auto& [id, c] : cnt)
    if (c >= 2) d.push_back(cv::norm(m.points.at(id) - s.truth.points.at(id)));
  std::sort(d.begin(), d.end());
  e.point_median = d.empty() ? 0 : d[d.size() / 2];
  return e;
}
}  // namespace

int main() {
  // 0. 장면이 시험하려는 범주를 모두 담고 있는지 (시험 자체의 점검)
  {
    Scene s = makeScene({});
    const auto cnt = windowObservationCount(s.map, kWindowFirst);
    int multi = 0, single = 0;
    for (const auto& [id, c] : cnt) (c >= 2 ? multi : single)++;
    int outside_only = 0;
    for (const auto& [id, X] : s.map.points)
      if (!cnt.count(id)) ++outside_only;
    check(multi > 40, "창 안에서 2번 이상 관측된 점이 충분 (" + std::to_string(multi) + ")");
    check(single > 0, "창 안에서 한 번만 관측된 점이 있어야 함 (" + std::to_string(single) + ")");
    check(outside_only > 0, "창 밖에서만 관측된 점이 있어야 함 (" + std::to_string(outside_only) + ")");
  }

  // 1. 잡음이 있는 장면에서 오차가 줄어든다 (시드 5개 모두)
  for (unsigned seed = 1; seed <= 5; ++seed) {
    SceneOptions o;
    o.seed = seed;
    Scene s = makeScene(o);
    const Errors before = measure(s, s.map, kWindowFirst);
    const BaResult r = localBundleAdjustment(s.map, K);
    const Errors after = measure(s, s.map, kWindowFirst);
    const std::string tag = "seed " + std::to_string(seed) + ": ";
    check(r.applied, tag + "적용됨");
    check(r.rmse_before_px > 0 && r.rmse_after_px < 0.5 * r.rmse_before_px,
          tag + "재투영 오차가 절반 아래로 (" + std::to_string(r.rmse_before_px) + " -> " + std::to_string(r.rmse_after_px) + ")");
    // 잡음 0.5px 에서는 회전은 확실히 줄지만 위치와 지도점은 깊이 방향이 약하게 관측되어 거의 줄지 않는다.
    // (실측: 회전 0.6° -> 0.06~0.27°, 위치 0.03 -> 0.010~0.031, 지도점 중앙값 0.07 -> 0.06~0.11)
    check(after.rot_deg < 0.5 && after.rot_deg < 0.6 * before.rot_deg,
          tag + "회전 오차 감소 (" + std::to_string(before.rot_deg) + " -> " + std::to_string(after.rot_deg) + ")");
    check(after.pos < 0.08, tag + "위치 오차가 크게 나빠지지 않음 (" + std::to_string(after.pos) + ")");
    check(after.point_median < 0.2, tag + "지도점 오차가 크게 나빠지지 않음 (" + std::to_string(after.point_median) + ")");
    check(after.scale > 0.85 && after.scale < 1.15, tag + "스케일 유지 (" + std::to_string(after.scale) + ")");
    check(r.keyframes == 5, tag + "창 안 키프레임 수");
  }

  // 2. 바뀌지 않아야 할 것: 고정 키프레임, 창 밖 키프레임, 관측값, 창 밖 점, 창 안에서 한 번만 보인 점
  {
    Scene s = makeScene({});
    const Map input = s.map;
    const BaResult r = localBundleAdjustment(s.map, K);
    check(r.applied, "적용됨");
    for (std::size_t i = 0; i < input.keyframes.size(); ++i) {
      check(input.keyframes[i].observations == s.map.keyframes[i].observations,
            "키프레임 " + std::to_string(i) + " 관측값이 그대로");
      const bool fixed = i <= kWindowFirst;  // 창 밖 + 고정
      const bool same = cv::norm(input.keyframes[i].R - s.map.keyframes[i].R) == 0 &&
                        cv::norm(input.keyframes[i].t - s.map.keyframes[i].t) == 0;
      if (fixed) check(same, "키프레임 " + std::to_string(i) + " (고정 또는 창 밖) 자세가 그대로");
      else check(!same, "키프레임 " + std::to_string(i) + " (자유) 자세가 바뀜");
    }
    const auto cnt = windowObservationCount(input, kWindowFirst);
    for (const auto& [id, X] : input.points) {
      auto it = cnt.find(id);
      const bool optimized = it != cnt.end() && it->second >= 2;
      const bool same = s.map.points.at(id) == X;
      if (!optimized) check(same, "점 " + std::to_string(id) + " (최적화 대상 아님) 위치가 그대로");
    }
    check(s.map.points.size() == input.points.size(), "점 개수가 그대로");
  }

  // 3. 결과 보고의 개수
  {
    Scene s = makeScene({});
    const auto cnt = windowObservationCount(s.map, kWindowFirst);
    std::size_t points = 0, observations = 0;
    for (const auto& [id, c] : cnt)
      if (c >= 2) { ++points; observations += c; }
    const BaResult r = localBundleAdjustment(s.map, K);
    check(r.points == points, "점 수 " + std::to_string(r.points) + " (기대 " + std::to_string(points) + ")");
    check(r.observations == observations,
          "관측 수 " + std::to_string(r.observations) + " (기대 " + std::to_string(observations) + ")");
  }

  // 4. 이상치 관측 10% 가 섞여도 망가지지 않는다 (Huber)
  for (unsigned seed = 1; seed <= 5; ++seed) {
    SceneOptions o;
    o.seed = seed;
    o.outlier_ratio = 0.10;
    Scene s = makeScene(o);
    const Errors before = measure(s, s.map, kWindowFirst);
    const BaResult r = localBundleAdjustment(s.map, K);
    const Errors after = measure(s, s.map, kWindowFirst);
    const std::string tag = "이상치 seed " + std::to_string(seed) + ": ";
    check(r.applied, tag + "적용됨");
    check(after.rot_deg < 0.5 && after.rot_deg < 0.9 * before.rot_deg,
          tag + "회전 오차 감소 (" + std::to_string(before.rot_deg) + " -> " + std::to_string(after.rot_deg) + ")");
    check(after.pos < 0.08, tag + "위치 오차가 크게 나빠지지 않음 (" + std::to_string(after.pos) + ")");
    check(after.point_median < 0.2, tag + "지도점 오차가 크게 나빠지지 않음 (" + std::to_string(after.point_median) + ")");
    check(after.scale > 0.85 && after.scale < 1.15, tag + "스케일 유지 (" + std::to_string(after.scale) + ")");
  }

  // 4-1. 이상치 30%, 반복 100회에서도 안정적이다 (이상치를 거르지 않으면 스케일이 무너졌던 경우)
  for (unsigned seed = 1; seed <= 5; ++seed) {
    SceneOptions o;
    o.seed = seed;
    o.outlier_ratio = 0.30;
    Scene s = makeScene(o);
    BaConfig c;
    c.max_iterations = 100;
    const BaResult r = localBundleAdjustment(s.map, K, c);
    const Errors after = measure(s, s.map, kWindowFirst);
    const std::string tag = "이상치 30% 반복 100 seed " + std::to_string(seed) + ": ";
    check(r.applied, tag + "적용됨");
    check(after.rot_deg < 0.6, tag + "회전 오차 (" + std::to_string(after.rot_deg) + ")");
    check(after.scale > 0.85 && after.scale < 1.15, tag + "스케일 유지 (" + std::to_string(after.scale) + ")");
  }

  // 4-2. 관측 잡음이 없으면 참값으로 수렴한다 (BA 가 맞는 문제를 푸는지 확인하는 가장 강한 시험)
  for (unsigned seed = 1; seed <= 5; ++seed) {
    SceneOptions o;
    o.seed = seed;
    o.obs_noise_px = 0.0;
    Scene s = makeScene(o);
    const BaResult r = localBundleAdjustment(s.map, K);
    const Errors after = measure(s, s.map, kWindowFirst);
    const std::string tag = "잡음 없음 seed " + std::to_string(seed) + ": ";
    check(r.applied, tag + "적용됨");
    check(r.rmse_after_px < 0.05, tag + "재투영 오차 (" + std::to_string(r.rmse_after_px) + ")");
    check(after.rot_deg < 0.01, tag + "회전 오차 (" + std::to_string(after.rot_deg) + ")");
    check(after.pos < 0.005, tag + "위치 오차 (" + std::to_string(after.pos) + ")");
    check(after.point_median < 0.03, tag + "지도점 오차 (" + std::to_string(after.point_median) + ")");
  }

  // 5. 결과를 버려야 하는 경우: Map 이 호출 전과 완전히 같고 applied=false
  {
    Scene s = makeScene({});
    const Map input = s.map;
    BaConfig c;
    c.max_reproj_increase = 0.0;  // 오차가 0 이 아니면 항상 "나빠졌다" 로 본다
    const BaResult r = localBundleAdjustment(s.map, K, c);
    check(!r.applied, "오차 증가 기준을 넘으면 적용하지 않음");
    check(sameMap(input, s.map), "적용하지 않으면 Map 이 그대로");
    check(r.rmse_before_px > 0, "적용하지 않아도 before 오차는 보고");
  }
  {
    // 키프레임이 하나뿐, 창이 1, 빈 지도: 최적화할 것이 없다
    Scene s = makeScene({});
    Map one;
    one.keyframes.push_back(s.map.keyframes[0]);
    one.points = s.map.points;
    const Map one_in = one;
    check(!localBundleAdjustment(one, K).applied, "키프레임 1개는 적용하지 않음");
    check(sameMap(one_in, one), "키프레임 1개: Map 그대로");

    const Map in = s.map;
    BaConfig w1;
    w1.window = 1;
    check(!localBundleAdjustment(s.map, K, w1).applied, "창 1 은 적용하지 않음");
    check(sameMap(in, s.map), "창 1: Map 그대로");

    Map empty;
    check(!localBundleAdjustment(empty, K).applied, "빈 지도는 적용하지 않음");
  }
  {
    // 창 안에서 2번 이상 관측된 점이 하나도 없으면 적용하지 않는다
    Scene s = makeScene({});
    for (auto& kf : s.map.keyframes) {
      std::set<std::uint64_t> seen;
      for (auto it = kf.observations.begin(); it != kf.observations.end();) {
        if (!seen.insert(it->first).second) it = kf.observations.erase(it); else ++it;
      }
    }
    // 키프레임마다 서로 다른 점만 남긴다: 점 id 를 키프레임 번호로 나눠 갖는다
    for (std::size_t i = 0; i < s.map.keyframes.size(); ++i) {
      auto& obs = s.map.keyframes[i].observations;
      for (auto it = obs.begin(); it != obs.end();) {
        if (it->first % s.map.keyframes.size() != i) it = obs.erase(it); else ++it;
      }
    }
    const Map in = s.map;
    check(!localBundleAdjustment(s.map, K).applied, "2번 이상 관측된 점이 없으면 적용하지 않음");
    check(sameMap(in, s.map), "관측 부족: Map 그대로");
  }

  // 5-1. 입력에 NaN 이 있어서 최적화가 실패하면 적용하지 않고 Map 을 그대로 둔다
  {
    Scene s = makeScene({});
    const auto cnt = windowObservationCount(s.map, kWindowFirst);
    for (const auto& [id, c] : cnt)
      if (c >= 2) {
        s.map.points[id].x = std::nan("");
        break;
      }
    const Map input = s.map;
    const BaResult r = localBundleAdjustment(s.map, K);
    check(!r.applied, "NaN 입력이면 적용하지 않음");
    check(sameMap(input, s.map), "NaN 입력: Map 그대로");
  }

  // 6. 창이 키프레임 수보다 크면 전체를 쓰고, 가장 오래된 키프레임(0)이 고정된다
  {
    SceneOptions o;
    Scene s = makeScene(o);
    // 이 경우 키프레임 0..2 에도 오차를 주지 않았으므로 자세는 참값에서 시작한다. 고정 여부만 본다.
    const Map input = s.map;
    BaConfig c;
    c.window = 100;
    const BaResult r = localBundleAdjustment(s.map, K, c);
    check(r.keyframes == kKeyframes, "창이 크면 키프레임 전체 사용 (" + std::to_string(r.keyframes) + ")");
    check(cv::norm(input.keyframes[0].R - s.map.keyframes[0].R) == 0 &&
              cv::norm(input.keyframes[0].t - s.map.keyframes[0].t) == 0,
          "가장 오래된 키프레임은 고정");
  }

  if (g_failures == 0) std::cout << "bundle_adjustment_test: all passed\n";
  return g_failures == 0 ? 0 : 1;
}
