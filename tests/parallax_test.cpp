// T2-2: 알려진 이동량의 합성 영상으로 시차 측정과 프레임 쌍 선택을 확인한다.
#include "mono_vo/parallax.hpp"

#include <opencv2/imgproc.hpp>

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

int failures = 0;

void check(bool ok, const std::string& what) {
  if (!ok) {
    std::cerr << "FAIL: " << what << '\n';
    ++failures;
  }
}

cv::Mat makeTexture() {
  cv::Mat image(480, 640, CV_8UC1);
  cv::RNG rng(12345);
  rng.fill(image, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(image, image, cv::Size(0, 0), 2.0);
  return image;
}

cv::Mat shifted(const cv::Mat& image, double dx) {
  const cv::Mat transform = (cv::Mat_<double>(2, 3) << 1, 0, dx, 0, 1, 0);
  cv::Mat result;
  cv::warpAffine(image, result, transform, image.size(), cv::INTER_LINEAR, cv::BORDER_REFLECT);
  return result;
}

}  // namespace

int main() {
  using namespace mono_vo;
  const cv::Mat texture = makeTexture();

  // 1. 이동량 측정: 알려진 만큼 옮기면 중앙값도 그만큼 (오차 0.5px 이내)
  for (double dx : {0.0, 3.0, 10.0, 30.0}) {
    const ParallaxResult result = measureParallax(texture, shifted(texture, dx));
    std::cout << "dx=" << dx << " -> median " << result.median_px << " px, 점 " << result.survivors << "개\n";
    check(std::abs(result.median_px - dx) < 0.5, "이동량 " + std::to_string(dx) + "px 의 중앙값이 맞아야 함");
    check(result.survivors >= 50, "이동량 " + std::to_string(dx) + "px 에서 점이 50개 이상 살아남아야 함");
  }

  // 2. 판정: 기준(15px, 점 50개) 위아래
  {
    ParallaxConfig config;
    check(!isEnough({14.9, 100}, config), "14.9px 는 부족");
    check(isEnough({15.0, 100}, config), "15px 는 충분");
    check(!isEnough({40.0, 49}, config), "시차가 커도 점이 49개면 부족");
    check(isEnough({40.0, 50}, config), "점 50개면 충분");
    check(!isEnough({0.0, 0}, config), "빈 결과는 부족");
  }

  // 3. 프레임 쌍 선택: 앞 10장은 정지, 이후 장마다 2px 씩 이동
  auto moving = [&](std::size_t i) { return shifted(texture, i <= 10 ? 0.0 : 2.0 * (i - 10)); };
  {
    const auto found = findInitFrame(moving, 0, 100);
    check(found.has_value(), "움직이는 영상에서 짝을 찾아야 함");
    // 이동량 2*(k-10) >= 15 인 첫 k 는 18 (16px)
    check(found && *found == 18, "정지 구간을 건너뛰고 처음으로 15px 를 넘는 프레임 18 을 골라야 함");
    if (found) std::cout << "선택한 프레임: " << *found << '\n';
  }
  {
    const auto found = findInitFrame([&](std::size_t) { return texture; }, 0, 100);
    check(!found.has_value(), "정지 영상에서는 초기화를 미뤄야 함 (nullopt)");
  }
  {
    // 이동이 너무 느려 max_gap(20) 안에서 15px 에 못 닿으면 포기
    auto slow = [&](std::size_t i) { return shifted(texture, 0.5 * i); };
    check(!findInitFrame(slow, 0, 100).has_value(), "20장 안에 15px 를 못 넘으면 포기해야 함");
  }
  {
    // 프레임 수가 모자라면 범위 밖을 읽지 않는다 (load 가 호출되면 실패)
    bool out_of_range = false;
    auto guarded = [&](std::size_t i) {
      if (i >= 5) out_of_range = true;
      return shifted(texture, 0.1 * i);
    };
    findInitFrame(guarded, 0, 5);
    check(!out_of_range, "frame_count 밖의 프레임을 읽으면 안 됨");
  }

  if (failures == 0) std::cout << "PASS\n";
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
