#include "mono_vo/euroc_dataset.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace mono_vo {
namespace fs = std::filesystem;

namespace {

std::ifstream openFile(const fs::path& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot open: " + path.string());
  return file;
}

std::vector<double> readNumbers(const cv::FileNode& node, std::size_t count,
                                const std::string& name, const fs::path& path) {
  std::vector<double> values;
  if (node.isSeq()) {
    for (const auto& item : node) values.push_back(static_cast<double>(item));
  }
  if (values.size() != count) {
    throw std::runtime_error("invalid field '" + name + "' in: " + path.string());
  }
  return values;
}

CameraModel readCamera(const fs::path& path) {
  std::ifstream file = openFile(path);
  std::stringstream text;
  // EuRoC yaml 에는 OpenCV FileStorage 가 요구하는 머리글이 없어서 붙인다.
  text << "%YAML:1.0\n---\n" << file.rdbuf();

  cv::FileStorage yaml;
  try {
    yaml.open(text.str(), cv::FileStorage::READ | cv::FileStorage::MEMORY);
  } catch (const cv::Exception&) {
    throw std::runtime_error("cannot parse: " + path.string());
  }

  const auto k = readNumbers(yaml["intrinsics"], 4, "intrinsics", path);
  const auto d = readNumbers(yaml["distortion_coefficients"], 4, "distortion_coefficients", path);
  const auto size = readNumbers(yaml["resolution"], 2, "resolution", path);
  const auto t = readNumbers(yaml["T_BS"]["data"], 16, "T_BS.data", path);

  CameraModel camera;
  camera.K = cv::Matx33d(k[0], 0, k[2], 0, k[1], k[3], 0, 0, 1);
  camera.distortion = cv::Vec4d(d[0], d[1], d[2], d[3]);
  camera.image_size = cv::Size(static_cast<int>(size[0]), static_cast<int>(size[1]));
  camera.T_body_cam.matrix() = Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>>(t.data());
  return camera;
}

std::vector<Frame> readFrames(const fs::path& cam_dir) {
  const fs::path csv = cam_dir / "data.csv";
  std::ifstream file = openFile(csv);
  std::vector<Frame> frames;
  std::string line;
  while (std::getline(file, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty() || line.front() == '#') continue;

    const auto comma = line.find(',');
    std::size_t parsed = 0;
    Frame frame{};
    try {
      frame.timestamp_ns = std::stoll(line, &parsed);
    } catch (const std::exception&) {
      parsed = 0;
    }
    if (comma == std::string::npos || parsed != comma || comma + 1 == line.size()) {
      throw std::runtime_error("invalid line '" + line + "' in: " + csv.string());
    }
    const fs::path image = cam_dir / "data" / line.substr(comma + 1);
    if (!fs::is_regular_file(image)) throw std::runtime_error("missing image: " + image.string());
    frame.image_path = image.string();
    frames.push_back(frame);
  }
  if (frames.empty()) throw std::runtime_error("no frames in: " + csv.string());

  std::sort(frames.begin(), frames.end(),
            [](const Frame& a, const Frame& b) { return a.timestamp_ns < b.timestamp_ns; });
  const auto duplicate = std::adjacent_find(
      frames.begin(), frames.end(),
      [](const Frame& a, const Frame& b) { return a.timestamp_ns == b.timestamp_ns; });
  if (duplicate != frames.end()) {
    throw std::runtime_error("duplicate timestamp in: " + csv.string());
  }
  return frames;
}

}  // namespace

EurocDataset::EurocDataset(const std::string& sequence_dir) {
  const fs::path cam_dir = fs::path(sequence_dir) / "mav0" / "cam0";
  camera_ = readCamera(cam_dir / "sensor.yaml");
  frames_ = readFrames(cam_dir);
  cv::initUndistortRectifyMap(camera_.K, camera_.distortion, cv::noArray(), camera_.K,
                              camera_.image_size, CV_32FC1, map_x_, map_y_);
}

cv::Mat EurocDataset::loadRaw(std::size_t index) const {
  const std::string& path = frames_.at(index).image_path;
  cv::Mat image = cv::imread(path, cv::IMREAD_GRAYSCALE);
  if (image.empty()) throw std::runtime_error("cannot read image: " + path);
  if (image.size() != camera_.image_size) {
    throw std::runtime_error("unexpected image size: " + path);
  }
  return image;
}

cv::Mat EurocDataset::loadUndistorted(std::size_t index) const {
  cv::Mat undistorted;
  cv::remap(loadRaw(index), undistorted, map_x_, map_y_, cv::INTER_LINEAR);
  return undistorted;
}

}  // namespace mono_vo
