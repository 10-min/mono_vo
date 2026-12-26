#pragma once

#include "mono_vo/map.hpp"

#include <opencv2/core.hpp>

#include <cstddef>

namespace mono_vo {

struct BaConfig {
  std::size_t window = 5;            // 최적화할 최근 키프레임 수. 가정, 실측 필요
  int max_iterations = 20;           // 가정
  double huber_px = 2.0;             // Huber 손실의 임계값(픽셀). 가정
  // 최적화 전에 재투영 오차가 이 값보다 큰 관측은 이상치로 보고 쓰지 않는다. 가정, 실측 필요.
  // Huber 만으로는 큰 이상치의 당기는 힘이 남아서, 합성 시험에서 이상치 10% 가 섞이면 자세와 스케일이 크게 틀어졌다.
  double reject_px = 20.0;
  // 최적화 뒤 rmse_after 가 rmse_before 의 이 배수보다 크면 결과를 버린다. 1.0 이면 나빠지는 즉시 버린다.
  double max_reproj_increase = 1.0;
};

struct BaResult {
  bool applied = false;  // false 면 Map 은 호출 전과 완전히 같다 (발산, 관측 부족, 오차 증가)
  // 재투영 오차의 제곱평균제곱근(픽셀). huber_px 를 넘는 오차는 huber_px 로 잘라서 센다
  // (이상치 하나가 값을 지배하지 않게 하기 위함).
  double rmse_before_px = 0.0;
  double rmse_after_px = 0.0;
  std::size_t keyframes = 0;     // 창 안 키프레임 수
  std::size_t points = 0;        // 최적화한 지도점 수
  std::size_t observations = 0;  // 사용한 관측 수
};

// 마지막 config.window 개 키프레임의 자세와, 그 안에서 2번 이상 관측된 지도점을 재투영 오차로 최적화한다.
// 창에서 가장 오래된 키프레임은 고정해서 world 좌표계가 흐르지 않게 한다.
// 창 밖 키프레임과, 창 안에서 한 번만 관측된 점은 바꾸지 않는다.
BaResult localBundleAdjustment(Map& map, const cv::Matx33d& K, const BaConfig& config = {});

}  // namespace mono_vo
