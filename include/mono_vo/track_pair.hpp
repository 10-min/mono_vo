#pragma once

#include <opencv2/core.hpp>

#include <vector>

namespace mono_vo {

// 같은 인덱스가 같은 점인 두 영상의 대응 (픽셀 좌표).
struct Matches {
  std::vector<cv::Point2f> pts0, pts1;
};

// 영상 a 에서 코너를 뽑아 영상 b 까지 직접 추적한다. 앞뒤 추적이 fb_threshold(px) 안에 돌아오는 점만 남긴다.
// 검출 설정은 measureParallax 와 같다. 점을 못 찾으면 빈 결과.
Matches trackPair(const cv::Mat& a, const cv::Mat& b, double fb_threshold = 1.0);

}  // namespace mono_vo
