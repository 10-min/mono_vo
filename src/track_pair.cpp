#include "mono_vo/track_pair.hpp"

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace mono_vo {

Matches trackPair(const cv::Mat& a, const cv::Mat& b, double fb_threshold) {
  Matches matches;
  std::vector<cv::Point2f> points;
  cv::goodFeaturesToTrack(a, points, 200, 0.01, 20);
  if (points.empty()) return matches;

  std::vector<cv::Point2f> next_points, back_points;
  std::vector<uchar> status, back_status;
  std::vector<float> error, back_error;
  cv::calcOpticalFlowPyrLK(a, b, points, next_points, status, error);
  cv::calcOpticalFlowPyrLK(b, a, next_points, back_points, back_status, back_error);

  for (std::size_t i = 0; i < points.size(); ++i) {
    if (status[i] && back_status[i] && cv::norm(points[i] - back_points[i]) <= fb_threshold) {
      matches.pts0.push_back(points[i]);
      matches.pts1.push_back(next_points[i]);
    }
  }
  return matches;
}

}  // namespace mono_vo
