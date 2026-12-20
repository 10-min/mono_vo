// T2-5: 두 영상의 대응 추출과, 추출한 대응이 초기화 판정으로 이어지는 흐름을 합성 영상으로 확인한다.
#include "mono_vo/initializer.hpp"
#include "mono_vo/track_pair.hpp"

#include <opencv2/imgproc.hpp>

#include <cmath>
#include <iostream>
#include <string>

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

  // 1. 알려진 이동 (3, 2)px: 모든 대응의 이동량이 맞아야 하고, 점이 충분히 남아야 한다
  {
    const Matches m = trackPair(texture, shifted(texture, 3.0, 2.0));
    check(m.pts0.size() == m.pts1.size(), "pts0 와 pts1 의 길이가 같아야 함");
    check(m.pts0.size() >= 50, "점이 50개 이상 살아남아야 함 (" + std::to_string(m.pts0.size()) + ")");
    int wrong = 0;
    for (std::size_t i = 0; i < m.pts0.size(); ++i) {
      // 가장자리 10px 안의 점은 제외: 이동하면 영상 밖으로 나가고 합성 영상의 BORDER_REFLECT 가 값을 왜곡한다
      if (m.pts0[i].x > texture.cols - 10 || m.pts0[i].y > texture.rows - 10) continue;
      const cv::Point2f d = m.pts1[i] - m.pts0[i];
      if (std::abs(d.x - 3.0f) > 0.5f || std::abs(d.y - 2.0f) > 0.5f) ++wrong;
    }
    check(wrong == 0, "이동량이 (3, 2) 에서 0.5px 이상 벗어난 대응 " + std::to_string(wrong) + "개");
  }

  // 2. 같은 영상: 이동량 0
  {
    const Matches m = trackPair(texture, texture);
    check(m.pts0.size() >= 50, "같은 영상에서도 점이 남아야 함");
    int moved = 0;
    for (std::size_t i = 0; i < m.pts0.size(); ++i)
      if (cv::norm(m.pts1[i] - m.pts0[i]) > 0.1) ++moved;
    check(moved == 0, "같은 영상에서 움직인 점 " + std::to_string(moved) + "개");
  }

  // 3. 관계없는 두 영상: 앞뒤 검사가 대부분을 걸러야 한다
  {
    const Matches unrelated = trackPair(texture, makeTexture(999));
    const Matches related = trackPair(texture, shifted(texture, 3.0, 2.0));
    check(unrelated.pts0.size() * 2 < related.pts0.size(),
          "관계없는 영상의 대응 " + std::to_string(unrelated.pts0.size()) + " 개는 관련 영상의 " +
              std::to_string(related.pts0.size()) + " 개보다 훨씬 적어야 함");
  }

  // 4. 빈 입력과 점이 없는 영상
  {
    const Matches flat = trackPair(cv::Mat(480, 640, CV_8UC1, cv::Scalar(128)), cv::Mat(480, 640, CV_8UC1, cv::Scalar(128)));
    check(flat.pts0.empty() && flat.pts1.empty(), "무늬 없는 영상에서는 빈 결과");
  }

  // 5. 흐름: 영상을 평행 이동만 했다면 하나의 호모그래피로 설명되므로 초기화는 미뤄야 한다
  {
    const cv::Mat a = texture;
    const cv::Mat b = shifted(texture, 15.0, 0.0);
    const Matches m = trackPair(a, b);
    const cv::Matx33d K(458.0, 0, 320.0, 0, 457.0, 240.0, 0, 0, 1);
    const InitResult r = initialize(m.pts0, m.pts1, K);
    check(r.status != InitStatus::Ok, "평행 이동한 영상은 초기화를 미뤄야 함 (" + std::string(toString(r.status)) + ")");
    check(r.status == InitStatus::Degenerate, "평행 이동한 영상: Degenerate (" + std::string(toString(r.status)) + ")");
    check(r.h_inlier_ratio >= 0.9, "평행 이동의 h_inlier_ratio " + std::to_string(r.h_inlier_ratio));
  }

  if (failures == 0) std::cout << "track_pair_test: all passed\n";
  return failures == 0 ? 0 : 1;
}
