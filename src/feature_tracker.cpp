#include "mono_vo/feature_tracker.hpp"

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include <stdexcept>

namespace mono_vo {

TrackResult FeatureTracker::process(const cv::Mat& image) {
    if (!prev_image_.empty()) trackPoints(image);  // 첫 장에서는 추적할 이전 장이 없다
    const std::size_t tracked = points_.size();
    replenish(image);
    prev_image_ = image;
    return {tracked, points_.size()};
}

void FeatureTracker::trackPoints(const cv::Mat& image) {
    std::vector<cv::Point2f> prev_points;  // calcOpticalFlowPyrLK 는 점 좌표만 받는다
    prev_points.reserve(points_.size());
    for (const TrackedPoint& point : points_) prev_points.push_back(point.position);

    std::vector<cv::Point2f> next_points;
    std::vector<uchar> status;
    std::vector<float> error;
    // TODO 6-1 (직접 작성): 앞으로 추적 (prev_image_ -> image, points_ -> next_points)
    cv::calcOpticalFlowPyrLK(prev_image_, image, prev_points, next_points, status, error);

    std::vector<cv::Point2f> back_points;
    std::vector<uchar> back_status;
    std::vector<float> back_error;
    // TODO 6-2 (직접 작성): 거꾸로 추적 (image -> prev_image_, next_points -> back_points)
    cv::calcOpticalFlowPyrLK(image, prev_image_, next_points, back_points, back_status, back_error);

    if (status.size() != points_.size() || back_status.size() != points_.size()) {
        throw std::runtime_error("TODO 6-1, 6-2 를 먼저 작성하세요");
    }

    std::vector<TrackedPoint> kept;  // 살아남은 점은 id 를 그대로 가져간다
    for (std::size_t i = 0; i < points_.size(); ++i) {
        const double distance = cv::norm(prev_points[i] - back_points[i]);
        // TODO 6-3 (직접 작성): 앞/뒤 추적 성공 AND distance 가 config_.fb_threshold 이하
        const bool ok = status[i] && back_status[i] && distance <= config_.fb_threshold;
        if (ok) kept.push_back({points_[i].id, next_points[i]});
    }
    points_ = kept;
}

void FeatureTracker::replenish(const cv::Mat& image) {
    if (points_.size() >= config_.min_points) return;

    cv::Mat mask(image.size(), CV_8UC1, cv::Scalar(255));
    // TODO 6-4 (직접 작성): points_ 의 각 점에 검은 원을 그려 마스크를 막는다.
    //   반지름은 20 대신 config_.min_distance 를 쓴다. (cv::circle 의 반지름은 int 라 형 변환이 필요합니다)
    for (const auto& point : points_) {
        cv::circle(mask, point.position, static_cast<int>(config_.min_distance), cv::Scalar(0), -1);
    }

    std::vector<cv::Point2f> new_points;
    // TODO 6-5 (직접 작성): goodFeaturesToTrack 으로 new_points 를 뽑는다.
    //   최대 개수: config_.max_points - points_.size(), 품질: config_.quality,
    //   최소 간격: config_.min_distance, 마지막 인자: mask
    cv::goodFeaturesToTrack(image, new_points, config_.max_points - points_.size(), config_.quality, config_.min_distance, mask);

    // TODO 6-6 (직접 작성): new_points 를 points_ 뒤에 붙인다.
    for (const cv::Point2f& position : new_points) points_.push_back({next_id_++, position});
}

}  // namespace mono_vo
