// 밝기 급변이 KLT 추적 손실의 원인인지 확인: 프레임 f 를 직전 프레임(f-1)의 평균 밝기에 맞춘 뒤 다시 추적해 본다. (분석 전용)
// usage: brightness_check <sequence_dir> <frame> [frame ...]
// 밝기만 맞춰서 추적 성공 개수가 크게 늘면 원인은 밝기 변화다. 개선 적용이 아니라 원인 확인용 실험이다.
#include "mono_vo/euroc_dataset.hpp"
#include "mono_vo/track_pair.hpp"
#include <iostream>
using namespace mono_vo;
int main(int argc, char** argv) {
  const EurocDataset ds(argv[1]);
  for (int a = 2; a < argc; ++a) {
    const size_t f = std::stoul(argv[a]);
    const cv::Mat prev = ds.loadUndistorted(f - 1), cur = ds.loadUndistorted(f);
    cv::Mat adj; cur.convertTo(adj, CV_8U, cv::mean(prev)[0] / cv::mean(cur)[0]);   // 평균 밝기만 맞춘다
    const auto raw = trackPair(prev, cur), fixed = trackPair(prev, adj);
    std::cout << "프레임 " << f << ": 직전 대비 평균 밝기 " << cv::mean(prev)[0] << " -> " << cv::mean(cur)[0]
              << "   추적 성공(앞뒤 검사 통과) 원본 " << raw.pts0.size() << "개, 밝기 맞춘 뒤 " << fixed.pts0.size() << "개\n";
  }
}
