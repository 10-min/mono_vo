// T3-1: 점 id 의 유지와 비재사용을 합성 영상열로 확인한다.
#include "mono_vo/feature_tracker.hpp"

#include <opencv2/imgproc.hpp>

#include <cstdint>
#include <iostream>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace {

int failures = 0;

void check(bool ok, const std::string& what) {
  if (!ok) {
    std::cerr << "FAIL: " << what << '\n';
    ++failures;
  }
}

cv::Mat makeTexture(unsigned seed) {
  cv::Mat image(480, 640, CV_8UC1);
  cv::RNG rng(seed);
  rng.fill(image, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(image, image, cv::Size(0, 0), 2.0);
  return image;
}

cv::Mat shifted(const cv::Mat& image, double dx, double dy) {
  const cv::Mat transform = (cv::Mat_<double>(2, 3) << 1, 0, dx, 0, 1, dy);
  cv::Mat result;
  cv::warpAffine(image, result, transform, image.size(), cv::INTER_LINEAR, cv::BORDER_REFLECT);
  return result;
}

}  // namespace

int main() {
  using namespace mono_vo;
  const cv::Mat texture = makeTexture(12345);
  const double dx = 3.0, dy = 2.0;

  // 1. 한 장 안에서 id 는 서로 다르다
  {
    FeatureTracker tracker;
    tracker.process(texture);
    std::set<std::uint64_t> ids;
    for (const auto& p : tracker.points()) ids.insert(p.id);
    check(tracker.points().size() >= 50, "첫 장에서 점이 충분해야 함");
    check(ids.size() == tracker.points().size(), "한 장 안의 id 는 서로 달라야 함");
  }

  // 2. 이어진 점은 같은 id 를 유지한다: 영상을 (dx, dy) 옮기면 점도 그만큼 옮겨 가고, id 는 그대로여야 한다
  {
    TrackerConfig config;
    config.max_points = 50;
    config.min_points = 20;  // 둘째 장에서는 보충하지 않는다
    FeatureTracker tracker(config);
    tracker.process(texture);
    const std::vector<TrackedPoint> before = tracker.points();
    const TrackResult r = tracker.process(shifted(texture, dx, dy));
    check(r.tracked >= before.size() * 8 / 10, "80% 이상 살아남아야 함");
    check(tracker.points().size() == r.total, "points() 크기는 TrackResult::total 과 같아야 함");

    int wrong_id = 0, unmatched = 0;
    for (const auto& now : tracker.points()) {
      const TrackedPoint* origin = nullptr;  // (dx, dy) 만큼 되돌린 위치에 있던 옛 점
      for (const auto& old : before)
        if (cv::norm(now.position - (old.position + cv::Point2f(dx, dy))) < 0.5) origin = &old;
      if (!origin) {
        ++unmatched;
      } else if (origin->id != now.id) {
        ++wrong_id;
      }
    }
    check(unmatched == 0, "옛 점과 짝이 안 맞는 점 " + std::to_string(unmatched) + "개");
    check(wrong_id == 0, "위치로는 같은 점인데 id 가 바뀐 점 " + std::to_string(wrong_id) + "개");
  }

  // 3. 보충된 점은 새 id 를 받고, 앞쪽 tracked 개는 이전 장의 id 이다. id 는 한 번 쓰이면 다시 쓰이지 않는다
  {
    TrackerConfig config;
    config.max_points = 60;
    config.min_points = 60;  // 하나라도 잃으면 보충
    FeatureTracker tracker(config);

    std::set<std::uint64_t> ever_seen;   // 지금까지 나온 모든 id
    std::set<std::uint64_t> previous;    // 직전 장의 id
    std::uint64_t max_seen = 0;
    bool any_seen = false;
    int replenished_frames = 0;

    // 장마다 (2, 1)px 씩 이동하고, 6번째 장에서는 전혀 다른 영상으로 바꿔 모든 점을 잃게 한다
    const cv::Mat other = makeTexture(999);
    for (int frame = 0; frame < 12; ++frame) {
      const cv::Mat image = frame < 6 ? shifted(texture, 2.0 * frame, 1.0 * frame) : shifted(other, 2.0 * frame, 1.0 * frame);
      const TrackResult r = tracker.process(image);
      const auto& points = tracker.points();
      const std::string label = "장 " + std::to_string(frame);

      std::set<std::uint64_t> now;
      for (const auto& p : points) now.insert(p.id);
      check(now.size() == points.size(), label + ": id 중복");

      for (std::size_t i = 0; i < points.size(); ++i) {
        const bool continued = i < r.tracked;
        if (continued) {
          check(previous.count(points[i].id) == 1, label + ": 이어진 점 " + std::to_string(i) + " 의 id 가 직전 장에 없음");
        } else {
          check(ever_seen.count(points[i].id) == 0, label + ": 보충된 점 " + std::to_string(i) + " 의 id 가 이미 쓰였음 (재사용)");
          if (any_seen) check(points[i].id > max_seen, label + ": 새 id 는 이전 id 보다 커야 함");
        }
      }
      if (r.total > r.tracked) ++replenished_frames;

      // 이번 장에서 사라진 id 는 다시 나오지 않는다 (다음 장들의 검사가 ever_seen 으로 확인)
      for (const auto id : now) {
        ever_seen.insert(id);
        max_seen = std::max(max_seen, id);
        any_seen = true;
      }
      previous = now;
    }
    check(replenished_frames >= 2, "보충이 일어난 장이 2번 이상이어야 시험이 의미 있음 (" + std::to_string(replenished_frames) + ")");
  }

  // 4. 영상을 통째로 바꾸면 이전 id 가 하나도 남지 않는다
  {
    FeatureTracker tracker;
    tracker.process(texture);
    std::set<std::uint64_t> before;
    for (const auto& p : tracker.points()) before.insert(p.id);
    tracker.process(makeTexture(999));
    int kept = 0;
    for (const auto& p : tracker.points()) kept += static_cast<int>(before.count(p.id));
    check(kept * 10 <= static_cast<int>(before.size()), "전혀 다른 영상에서는 이전 id 가 거의 남지 않아야 함 (" + std::to_string(kept) + ")");
  }

  if (failures == 0) std::cout << "feature_tracker_id_test: all passed\n";
  return failures == 0 ? 0 : 1;
}
