#pragma once

#include <opencv2/core.hpp>

#include <cstddef>
#include <functional>
#include <optional>

namespace mono_vo {

// 2-view 초기화에 쓸 프레임 쌍을 고르는 기준. 값은 PRD 의 `가정`이며 V1_01 측정으로 정했다.
struct ParallaxConfig {
  double min_median_px = 15.0;     // 점 이동량의 중앙값이 이 이상이어야 시차가 충분하다
  std::size_t min_points = 50;     // 앞뒤 검사를 통과한 점이 이 이상이어야 믿을 수 있다
  std::size_t max_gap = 20;        // 기준 프레임에서 이만큼 떨어진 곳까지만 찾는다
  double fb_threshold = 1.0;       // 앞뒤 추적 허용 오차(px)
};

struct ParallaxResult {
  double median_px = 0.0;     // 살아남은 점의 이동량 중앙값
  std::size_t survivors = 0;  // 앞뒤 검사를 통과한 점 개수
};

// 영상 a 에서 코너를 뽑아 영상 b 까지 직접 추적하고, 이동량을 잰다.
ParallaxResult measureParallax(const cv::Mat& a, const cv::Mat& b, const ParallaxConfig& config = {});

// 시차와 점 개수가 둘 다 기준을 넘는가.
bool isEnough(const ParallaxResult& result, const ParallaxConfig& config = {});

// first 프레임과 짝지을 프레임을 찾는다. first+1, first+2, ... 순서로 max_gap 까지 보고,
// 처음으로 isEnough 인 프레임 번호를 돌려준다. 없으면 std::nullopt (초기화를 미룬다).
std::optional<std::size_t> findInitFrame(const std::function<cv::Mat(std::size_t)>& load_frame,
                                         std::size_t first, std::size_t frame_count,
                                         const ParallaxConfig& config = {});

}  // namespace mono_vo
