// T3-3: 키프레임 판정과 새 지도점 삼각측량(스케일 유지, 깊이, 재투영 오차)을 합성 장면으로 확인한다.
#include "mono_vo/map.hpp"

#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>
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

cv::Point2f project(const cv::Matx33d& R, const cv::Vec3d& t, const cv::Point3d& X) {
  const cv::Vec3d c = R * cv::Vec3d(X.x, X.y, X.z) + t;
  const cv::Vec3d p = K * c;
  return {static_cast<float>(p[0] / p[2]), static_cast<float>(p[1] / p[2])};
}

cv::Matx33d rotY(double deg) {
  const double a = deg * CV_PI / 180.0;
  return {std::cos(a), 0, std::sin(a), 0, 1, 0, -std::sin(a), 0, std::cos(a)};
}

struct World {
  std::vector<cv::Point3d> pts;
  Keyframe a, b;  // a: 원점, b: 옆으로 크게(스케일 s) 이동
};

// 스케일 s: 두 키프레임 사이 거리. 점 id 는 0..n-1.
World makeWorld(double s, double noise_px, unsigned seed, int n = 150) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> ux(-2, 2), uy(-1.5, 1.5), uz(4, 9);
  std::normal_distribution<double> nd(0, noise_px > 0 ? noise_px : 1.0);
  World w;
  w.a.R = cv::Matx33d::eye();
  w.a.t = {0, 0, 0};
  w.b.R = rotY(4.0);
  w.b.t = cv::Vec3d(-s, 0.0, -0.1 * s);  // 카메라 b 는 world 에서 +x 쪽으로 이동
  for (int i = 0; i < n; ++i) {
    const cv::Point3d X(ux(rng), uy(rng), uz(rng));
    w.pts.push_back(X);
    cv::Point2f pa = project(w.a.R, w.a.t, X), pb = project(w.b.R, w.b.t, X);
    if (noise_px > 0) {
      pa += cv::Point2f(static_cast<float>(nd(rng)), static_cast<float>(nd(rng)));
      pb += cv::Point2f(static_cast<float>(nd(rng)), static_cast<float>(nd(rng)));
    }
    w.a.observations[static_cast<std::uint64_t>(i)] = pa;
    w.b.observations[static_cast<std::uint64_t>(i)] = pb;
  }
  return w;
}

double dist(const cv::Point3d& p, const cv::Point3d& q) { return cv::norm(p - q); }
}  // namespace

int main() {
  // 1. 스케일 유지: 키프레임 간격이 0.3 m 든 2.0 m 든 점이 절대 좌표(world)로 복원된다.
  for (double s : {0.3, 2.0}) {
    for (unsigned seed = 1; seed <= 3; ++seed) {
      World w = makeWorld(s, 0.0, seed);
      Map map;
      const std::size_t added = triangulateNewPoints(map, w.a, w.b, K);
      check(added > 120, "s=" + std::to_string(s) + " 점 대부분 추가 (" + std::to_string(added) + ")");
      check(added == map.points.size(), "반환 개수 = 지도 점 수");
      double worst = 0;
      for (const auto& [id, X] : map.points) worst = std::max(worst, dist(X, w.pts[id]));
      check(worst < 1e-3, "s=" + std::to_string(s) + " 잡음 없음 위치 오차 " + std::to_string(worst));
    }
  }

  // 2. 잡음 0.5px: 위치 오차의 중앙값이 깊이의 몇 % 이내, 깊이 양수.
  for (unsigned seed = 1; seed <= 5; ++seed) {
    World w = makeWorld(1.0, 0.5, seed);
    Map map;
    triangulateNewPoints(map, w.a, w.b, K);
    std::vector<double> rel;
    for (const auto& [id, X] : map.points) {
      rel.push_back(dist(X, w.pts[id]) / w.pts[id].z);
      check(X.z > 0, "카메라 a 에서 깊이 양수");
      const cv::Vec3d cb = w.b.R * cv::Vec3d(X.x, X.y, X.z) + w.b.t;
      check(cb[2] > 0, "카메라 b 에서 깊이 양수");
    }
    check(!rel.empty(), "점이 남아 있음");
    if (rel.empty()) continue;
    std::sort(rel.begin(), rel.end());
    check(rel[rel.size() / 2] < 0.05, "0.5px 상대 위치 오차 중앙값 " + std::to_string(rel[rel.size() / 2]));
  }

  // 3. 이미 지도에 있는 점은 건드리지 않는다. 한쪽에만 관측된 점은 더하지 않는다.
  {
    World w = makeWorld(1.0, 0.0, 7);
    Map map;
    map.points[0] = cv::Point3d(100, 100, 100);  // 일부러 틀린 값
    w.a.observations[9999] = {10, 10};           // b 에는 없음
    triangulateNewPoints(map, w.a, w.b, K);
    check(map.points[0] == cv::Point3d(100, 100, 100), "기존 점 유지");
    check(map.points.count(9999) == 0, "한쪽에만 있는 점은 추가하지 않음");
  }

  // 4. 삼각각이 작은 점(기선이 너무 짧음)은 걸러진다.
  {
    World w = makeWorld(0.001, 0.0, 3);
    Map map;
    const std::size_t added = triangulateNewPoints(map, w.a, w.b, K);
    check(added == 0, "기선 1mm 이면 삼각각 부족으로 0개 (" + std::to_string(added) + ")");
  }

  // 5. 재투영 오차가 큰 점(잘못된 대응)은 걸러진다.
  {
    World w = makeWorld(1.0, 0.0, 5);
    for (int i = 0; i < 30; ++i) w.b.observations[static_cast<std::uint64_t>(i)] += cv::Point2f(0, 40);
    Map map;
    triangulateNewPoints(map, w.a, w.b, K);
    int leaked = 0;
    for (int i = 0; i < 30; ++i) leaked += map.points.count(static_cast<std::uint64_t>(i));
    check(leaked <= 3, "수직으로 40px 어긋난 점이 새어 들어간 수 " + std::to_string(leaked));
    for (const auto& [id, X] : map.points) {
      if (id < 30) continue;
      check(dist(X, w.pts[id]) < 1e-3, "정상 점은 정확");
    }
  }

  // 5-1. 계측: 후보 수와 탈락 사유 개수. 계측을 켜도 결과는 같다.
  {
    World w = makeWorld(1.0, 0.0, 5);
    for (int i = 0; i < 30; ++i) w.b.observations[static_cast<std::uint64_t>(i)] += cv::Point2f(0, 40);
    w.a.observations[7777] = {1, 1};  // 한쪽에만 있는 점은 후보가 아니다
    Map with_stats, without;
    TriangulationStats st;
    const std::size_t n1 = triangulateNewPoints(with_stats, w.a, w.b, K, {}, &st);
    const std::size_t n2 = triangulateNewPoints(without, w.a, w.b, K);
    check(n1 == n2 && with_stats.points == without.points, "계측을 켜도 결과가 같다");
    check(st.candidates == 150, "후보는 두 키프레임에 모두 있는 150개 (" + std::to_string(st.candidates) + ")");
    check(st.added == n1, "added 는 반환값과 같다");
    check(st.added + st.rejected_infinite + st.rejected_depth + st.rejected_angle + st.rejected_reproj == st.candidates,
          "추가 + 탈락 = 후보");
    check(st.rejected_reproj >= 25, "어긋난 30개는 재투영 오차로 탈락 (" + std::to_string(st.rejected_reproj) + ")");

    // 이미 지도에 있는 점은 후보가 아니다.
    TriangulationStats again;
    triangulateNewPoints(with_stats, w.a, w.b, K, {}, &again);
    check(again.candidates == st.rejected_infinite + st.rejected_depth + st.rejected_angle + st.rejected_reproj,
          "두 번째 호출의 후보는 탈락했던 점뿐");

    // 이상치가 없는 장면에서도 계측이 결과를 바꾸지 않고, 같은 stats 를 다시 써도 이전 값이 남지 않는다.
    World clean = makeWorld(1.0, 0.0, 9);
    Map c1, c2;
    TriangulationStats cs;
    const std::size_t k1 = triangulateNewPoints(c1, clean.a, clean.b, K, {}, &cs);
    const std::size_t k2 = triangulateNewPoints(c2, clean.a, clean.b, K);
    check(k1 == k2 && c1.points == c2.points && k1 > 100, "이상치 없는 장면에서도 계측이 결과를 바꾸지 않는다");
    triangulateNewPoints(c1, clean.a, clean.b, K, {}, &cs);  // 이미 전부 지도에 있다
    check(cs.candidates == 0 && cs.added == 0, "같은 stats 를 다시 쓰면 새로 센다 (" + std::to_string(cs.candidates) + ")");

    // 기선이 짧으면 전부 삼각각 때문에 탈락.
    World tiny = makeWorld(0.001, 0.0, 3);
    Map m3;
    TriangulationStats st3;
    triangulateNewPoints(m3, tiny.a, tiny.b, K, {}, &st3);
    check(st3.rejected_angle == st3.candidates && st3.candidates == 150, "기선 1mm: 후보 전부가 삼각각 탈락 (" + std::to_string(st3.rejected_angle) + ")");
  }

  // 6. 키프레임 판정.
  {
    Keyframe last;
    std::vector<TrackedPoint> cur;
    for (std::uint64_t i = 0; i < 100; ++i) {
      last.observations[i] = {static_cast<float>(10 * i % 600), static_cast<float>(5 * i % 400)};
    }
    auto make = [&](std::size_t keep, float dx) {
      cur.clear();
      for (std::uint64_t i = 0; i < keep; ++i) {
        cur.push_back({i, last.observations[i] + cv::Point2f(dx, 0)});
      }
    };
    make(100, 2.0f);
    check(!shouldAddKeyframe(last, cur), "거의 안 움직임 -> 키프레임 아님");
    make(100, 30.0f);
    check(shouldAddKeyframe(last, cur), "중앙값 30px 이동 -> 키프레임");
    make(30, 2.0f);
    check(shouldAddKeyframe(last, cur), "점이 30% 만 남음 -> 키프레임");
    make(0, 0.0f);
    check(shouldAddKeyframe(last, cur), "공통 점 없음 -> 키프레임");
    cur.clear();
    cur.push_back({5000, {1, 1}});  // 마지막 키프레임에 없는 id 는 세지 않는다
    check(shouldAddKeyframe(last, cur), "id 가 겹치지 않으면 공통 점 없음으로 본다");
    Keyframe empty;
    make(10, 0.0f);
    (void)shouldAddKeyframe(empty, cur);  // 빈 키프레임에서도 죽지 않아야 한다 (0 나누기)
  }

  if (g_failures == 0) std::cout << "map_test: all passed\n";
  return g_failures == 0 ? 0 : 1;
}
