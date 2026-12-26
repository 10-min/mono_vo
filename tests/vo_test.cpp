// T3-4: 합성 3D 장면을 렌더링한 영상열로 초기화 -> 추적 -> 실패 -> 재초기화 흐름을 확인한다.
// 장면: 3D 점마다 모서리가 있는 작은 무늬를 그린다. 카메라는 옆으로 움직이며 조금씩 돈다.
// 22~24번째 장은 전혀 다른 장면으로 바꿔 끊는다.
#include "mono_vo/visual_odometry.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>
#include <string>

using namespace mono_vo;

namespace {
int g_failures = 0;
void check(bool ok, const std::string& what) {
  if (!ok) {
    ++g_failures;
    std::cerr << "FAIL: " << what << "\n";
  }
}

const cv::Matx33d K(458, 0, 320, 0, 458, 240, 0, 0, 1);
const cv::Size kSize(640, 480);

struct Blob {
  cv::Point3d X;
  int outer;
};

// 카메라가 옆으로 8m 가까이 움직이므로 장면을 그만큼 넓게 만든다. 점이 너무 빽빽하면(2000개) 가려짐 때문에 추적이
// 엉뚱한 점으로 넘어가 PnP 가 끊긴다. 이 시험은 파이프라인 흐름을 보는 것이라 성긴 장면(400개)을 쓰고,
// 가려짐에 대한 강건함은 T3-5 의 실제 데이터에서 본다.
std::vector<Blob> makeScene(unsigned seed, int n = 400) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> ux(-4.5, 14.0), uy(-3, 3), uz(4, 10);
  std::uniform_int_distribution<int> ui(40, 215);
  std::vector<Blob> scene;
  for (int i = 0; i < n; ++i) scene.push_back({{ux(rng), uy(rng), uz(rng)}, ui(rng)});
  return scene;
}

cv::Matx33d rotY(double deg) {
  const double a = deg * CV_PI / 180.0;
  return {std::cos(a), 0, std::sin(a), 0, 1, 0, -std::sin(a), 0, std::cos(a)};
}

// i 번째 장의 진짜 자세 (X_cam = R (X - C))
struct Pose {
  cv::Matx33d R;
  cv::Vec3d C;
};
Pose truePose(int i) { return {rotY(-0.25 * i), cv::Vec3d(0.12 * i, 0.0, 0.03 * i)}; }

cv::Mat render(const std::vector<Blob>& scene, const Pose& pose, unsigned noise_seed) {
  cv::Mat img(kSize, CV_8U, cv::Scalar(128));
  std::vector<std::pair<double, const Blob*>> order;
  for (const auto& b : scene) {
    const cv::Vec3d c = pose.R * (cv::Vec3d(b.X.x, b.X.y, b.X.z) - pose.C);
    if (c[2] > 0.5) order.push_back({c[2], &b});
  }
  std::sort(order.begin(), order.end(), [](auto& a, auto& b) { return a.first > b.first; });  // 먼 것부터
  for (const auto& [z, b] : order) {
    const cv::Vec3d c = pose.R * (cv::Vec3d(b->X.x, b->X.y, b->X.z) - pose.C);
    const cv::Vec3d p = K * c;
    const cv::Point center(cvRound(p[0] / p[2]), cvRound(p[1] / p[2]));
    cv::rectangle(img, center - cv::Point(4, 4), center + cv::Point(4, 4), cv::Scalar(b->outer), cv::FILLED);
    cv::rectangle(img, center - cv::Point(1, 1), center + cv::Point(1, 1), cv::Scalar(255 - b->outer), cv::FILLED);
  }
  cv::Mat noise(kSize, CV_8S);
  cv::RNG rng(noise_seed);
  rng.fill(noise, cv::RNG::NORMAL, 0, 2);
  cv::Mat noisy;
  cv::add(img, noise, noisy, cv::noArray(), CV_8U);
  return noisy;
}

// 지도 좌표계(map_origin_frame 의 카메라)에서 본 자세와 비교한다. 단안이라 스케일은 모르므로 맞춰 본다.
struct Errors {
  double rot_deg_max = 0;
  double pos_rel_max = 0;  // 스케일을 맞춘 뒤 위치 오차 / 경로 길이
  int n = 0;
};

Errors compare(const std::vector<std::pair<int, FrameResult>>& frames, int origin) {
  const Pose p0 = truePose(origin);
  std::vector<cv::Vec3d> est, tru;
  Errors e;
  for (const auto& [i, r] : frames) {
    const Pose pi = truePose(i);
    // 진짜 상대 자세: 지도 좌표계의 점 -> i 번째 카메라
    const cv::Matx33d Rrel = pi.R * p0.R.t();
    const cv::Matx33d D = r.R * Rrel.t();
    const double c = std::clamp((cv::trace(D) - 1.0) / 2.0, -1.0, 1.0);
    e.rot_deg_max = std::max(e.rot_deg_max, std::acos(c) * 180.0 / CV_PI);
    est.push_back(-(r.R.t() * r.t));            // 지도 좌표계에서의 카메라 중심
    tru.push_back(p0.R * (pi.C - p0.C));        // 같은 좌표계에서의 진짜 카메라 중심
    ++e.n;
  }
  double num = 0, den = 0, path = 0;
  for (std::size_t k = 0; k < est.size(); ++k) {
    num += est[k].dot(tru[k]);
    den += est[k].dot(est[k]);
  }
  const double s = den > 0 ? num / den : 1.0;  // est * s ~= tru
  for (std::size_t k = 0; k < est.size(); ++k) {
    e.pos_rel_max = std::max(e.pos_rel_max, cv::norm(est[k] * s - tru[k]));
  }
  for (std::size_t k = 1; k < tru.size(); ++k) path += cv::norm(tru[k] - tru[k - 1]);
  e.pos_rel_max = path > 0 ? e.pos_rel_max / path : 1e9;
  return e;
}
}  // namespace

int main() {
  const auto scene = makeScene(11), other = makeScene(99);
  const int total = 60, break_begin = 22, break_end = 24;

  // 한 설정으로 시퀀스를 돌린다. BA 가 적용된 프레임에서는 출력 자세가 지도의 마지막 키프레임 자세와 같은지도 기록한다.
  std::vector<bool> ba_pose_is_keyframe_pose;
  auto runSequence = [&](const VoConfig& cfg) {
    VisualOdometry vo(K, cfg);
    std::vector<FrameResult> out;
    ba_pose_is_keyframe_pose.clear();
    for (int i = 0; i < total; ++i) {
      const bool broken = i >= break_begin && i <= break_end;
      const cv::Mat img = broken ? render(other, truePose(i), 1000 + i) : render(scene, truePose(i), 1000 + i);
      out.push_back(vo.process(img));
      if (out.back().ba.applied) {
        const Keyframe& kf = vo.map().keyframes.back();
        ba_pose_is_keyframe_pose.push_back(cv::norm(kf.R - out.back().R) == 0 && cv::norm(kf.t - out.back().t) == 0);
      }
    }
    return out;
  };
  const std::vector<FrameResult> results = runSequence(VoConfig{});

  std::cout << "프레임별 결과 (상태/자세/지도점/inlier/사건):\n";
  for (int i = 0; i < total; ++i) {
    const auto& r = results[i];
    std::cout << "  " << i << " " << (r.state == VoState::Tracking ? "T" : "I") << (r.has_pose ? "+" : "-")
              << " map=" << r.map_id << " pts=" << r.map_points << " inl=" << r.pnp_inliers
              << (r.event.empty() ? "" : "  " + r.event) << "\n";
  }

  // 1. 첫 구간: 초기화에 성공하고, 끊기기 전까지 매 프레임 자세가 나온다.
  int first_init = -1;
  for (int i = 0; i < break_begin; ++i) {
    if (results[i].has_pose && first_init < 0) first_init = i;
  }
  check(first_init >= 0 && first_init <= 12, "끊기기 전에 초기화 성공 (프레임 " + std::to_string(first_init) + ")");
  if (first_init >= 0) {
    std::vector<std::pair<int, FrameResult>> seg;
    for (int i = first_init; i < break_begin; ++i) {
      check(results[i].has_pose, "첫 구간 프레임 " + std::to_string(i) + " 에 자세가 있음");
      if (results[i].has_pose) seg.push_back({i, results[i]});
      check(results[i].map_id == 0, "첫 구간 map_id 는 0");
    }
    const int origin = static_cast<int>(results[first_init].map_origin_frame);
    const Errors e = compare(seg, origin);
    std::cout << "첫 구간: origin=" << origin << " 회전 오차 최대 " << e.rot_deg_max << "°, 위치 오차/경로 "
              << e.pos_rel_max << " (" << e.n << "장)\n";
    check(e.rot_deg_max < 1.0, "첫 구간 회전 오차 " + std::to_string(e.rot_deg_max));
    check(e.pos_rel_max < 0.1, "첫 구간 위치 오차 " + std::to_string(e.pos_rel_max));
  }

  // 2. 끊긴 구간: PnP 실패가 기록되고 자세는 나오지 않는다.
  int failed_at = -1;
  for (int i = break_begin; i < total; ++i) {
    if (results[i].event.find("pnp 실패") != std::string::npos) {
      failed_at = i;
      break;
    }
  }
  check(failed_at >= break_begin && failed_at <= break_end + 2, "끊긴 구간에서 PnP 실패 기록 (프레임 " + std::to_string(failed_at) + ")");
  if (failed_at >= 0) check(!results[failed_at].has_pose, "실패한 프레임에는 자세가 없음");

  // 3. 재초기화: 끊긴 뒤 새 map_id 로 다시 Tracking 이 되고, 마지막 구간의 자세가 맞다.
  //    (끊은 구간도 그 자체로 정상 장면이라 그 장면으로 먼저 초기화될 수 있어서, 마지막 지도를 본다.)
  const int last_map = results.back().map_id;
  check(results.back().has_pose && last_map >= 1, "마지막 프레임까지 새 지도로 추적 중 (map_id " + std::to_string(last_map) + ")");
  int reinit = -1;
  for (int i = total - 1; i >= 0 && results[i].has_pose && results[i].map_id == last_map; --i) reinit = i;
  if (reinit >= 0) {
    std::vector<std::pair<int, FrameResult>> seg;
    for (int i = reinit; i < total; ++i) seg.push_back({i, results[i]});
    const int origin = static_cast<int>(results[reinit].map_origin_frame);
    check(origin > break_end, "마지막 지도의 기준 프레임은 끊긴 구간 뒤 (" + std::to_string(origin) + ")");
    const Errors e = compare(seg, origin);
    std::cout << "마지막 구간: 프레임 " << reinit << "~" << total - 1 << " origin=" << origin << " 회전 오차 최대 "
              << e.rot_deg_max << "°, 위치 오차/경로 " << e.pos_rel_max << " (" << e.n << "장)\n";
    check(e.rot_deg_max < 1.0, "마지막 구간 회전 오차 " + std::to_string(e.rot_deg_max));
    check(e.pos_rel_max < 0.1, "마지막 구간 위치 오차 " + std::to_string(e.pos_rel_max));
    check(reinit <= 35, "재초기화가 끊긴 뒤 10장 안쪽에 일어남 (프레임 " + std::to_string(reinit) + ")");
  }

  // 4. 키프레임이 갱신되어 지도가 커진다.
  bool keyframe_event = false;
  for (const auto& r : results) keyframe_event |= r.event.find("키프레임") != std::string::npos;
  check(keyframe_event, "키프레임이 한 번 이상 추가됨");

  // 5. 계측 필드: 추적 중인 점 수, 삼각측량 통계. 키프레임 사건의 "+N" 은 통계의 added 와 같다.
  for (int i = 0; i < total; ++i) {
    const auto& r = results[i];
    const auto& st = r.triangulation;
    check(r.tracked_points > 0, "프레임 " + std::to_string(i) + " 추적 점 수가 기록됨");
    check(r.pnp_matches <= r.tracked_points, "PnP 대응은 추적 점보다 많을 수 없다");
    check(st.added + st.rejected_infinite + st.rejected_depth + st.rejected_angle + st.rejected_reproj == st.candidates,
          "프레임 " + std::to_string(i) + " 삼각측량 통계의 합이 맞음");
    const bool keyframe = r.event.find("키프레임") != std::string::npos;
    if (keyframe) {
      check(r.event.find("+" + std::to_string(st.added)) != std::string::npos, "프레임 " + std::to_string(i) + " 사건의 +N 이 통계와 같음: " + r.event);
    } else {
      check(st.candidates == 0, "키프레임이 아닌 프레임은 삼각측량하지 않음 (프레임 " + std::to_string(i) + ")");
    }
  }

  // 6. Local BA (T5-3): 기본값은 꺼져 있고, 켜면 키프레임에서만 돌며 정확도는 유지된다.
  for (const auto& r : results) {
    check(r.ba.keyframes == 0 && !r.ba.applied, "BA 를 켜지 않으면 BA 결과가 비어 있음");
    check(r.event.find("BA") == std::string::npos, "BA 를 켜지 않으면 사건에 BA 가 나오지 않음: " + r.event);
  }
  VoConfig with_ba;
  with_ba.use_local_ba = true;
  const std::vector<FrameResult> ba_results = runSequence(with_ba);
  const std::vector<bool> pose_matches = ba_pose_is_keyframe_pose;
  {
    int applied = 0, ran = 0;
    for (int i = 0; i < total; ++i) {
      const auto& r = ba_results[i];
      const bool keyframe = r.event.find("키프레임") != std::string::npos;
      if (!keyframe) check(r.ba.keyframes == 0, "키프레임이 아닌 프레임(" + std::to_string(i) + ")에서는 BA 를 돌리지 않음");
      if (keyframe) {
        check(r.event.find("BA") != std::string::npos, "BA 를 켜면 키프레임 사건에 BA 결과가 나옴: " + r.event);
        ++ran;
        if (r.ba.applied) ++applied;
      }
      if (r.ba.applied) {
        check(r.ba.rmse_after_px <= r.ba.rmse_before_px, "적용된 BA 는 오차를 늘리지 않음");
        check(r.ba.keyframes >= 2 && r.ba.keyframes <= with_ba.ba.window, "BA 창 크기");
      }
    }
    check(ran >= 3, "BA 시험이 의미 있으려면 키프레임이 여러 번 있어야 함 (" + std::to_string(ran) + ")");
    check(applied >= 1, "BA 가 한 번 이상 적용됨 (" + std::to_string(applied) + "/" + std::to_string(ran) + ")");
    check(!pose_matches.empty(), "BA 가 적용된 프레임이 있음");
    for (bool ok : pose_matches) check(ok, "BA 가 적용된 프레임의 출력 자세는 지도의 키프레임 자세와 같음");
    std::cout << "BA: 키프레임 " << ran << "개 중 " << applied << "개 적용\n";

    // PnP 실패 위치와 재초기화는 BA 를 켜도 같은 구간에서 일어난다.
    int failed_ba = -1;
    for (int i = break_begin; i < total; ++i)
      if (ba_results[i].event.find("pnp 실패") != std::string::npos) { failed_ba = i; break; }
    check(failed_ba >= break_begin && failed_ba <= break_end + 2, "BA 를 켜도 끊긴 구간에서 PnP 실패 (프레임 " + std::to_string(failed_ba) + ")");

    // 정확도: 첫 구간과 마지막 구간
    int first_ba = -1;
    for (int i = 0; i < break_begin; ++i)
      if (ba_results[i].has_pose) { first_ba = i; break; }
    check(first_ba >= 0, "BA 를 켜도 초기화에 성공");
    if (first_ba >= 0) {
      std::vector<std::pair<int, FrameResult>> seg;
      for (int i = first_ba; i < break_begin; ++i)
        if (ba_results[i].has_pose) seg.push_back({i, ba_results[i]});
      const Errors e = compare(seg, static_cast<int>(ba_results[first_ba].map_origin_frame));
      std::cout << "BA 첫 구간: 회전 오차 최대 " << e.rot_deg_max << "°, 위치 오차/경로 " << e.pos_rel_max << "\n";
      check(e.rot_deg_max < 1.0, "BA 첫 구간 회전 오차 " + std::to_string(e.rot_deg_max));
      check(e.pos_rel_max < 0.1, "BA 첫 구간 위치 오차 " + std::to_string(e.pos_rel_max));
    }
    const int last_map_ba = ba_results.back().map_id;
    int reinit_ba = -1;
    for (int i = total - 1; i >= 0 && ba_results[i].has_pose && ba_results[i].map_id == last_map_ba; --i) reinit_ba = i;
    check(reinit_ba >= 0, "BA 를 켜도 마지막 프레임까지 추적 중");
    if (reinit_ba >= 0) {
      std::vector<std::pair<int, FrameResult>> seg;
      for (int i = reinit_ba; i < total; ++i) seg.push_back({i, ba_results[i]});
      const Errors e = compare(seg, static_cast<int>(ba_results[reinit_ba].map_origin_frame));
      std::cout << "BA 마지막 구간: 회전 오차 최대 " << e.rot_deg_max << "°, 위치 오차/경로 " << e.pos_rel_max << "\n";
      check(e.rot_deg_max < 1.0, "BA 마지막 구간 회전 오차 " + std::to_string(e.rot_deg_max));
      check(e.pos_rel_max < 0.1, "BA 마지막 구간 위치 오차 " + std::to_string(e.pos_rel_max));
    }
  }
  {
    // 같은 입력이면 같은 결과 (BA 는 단일 스레드로 돌려 결정적이다)
    const std::vector<FrameResult> again = runSequence(with_ba);
    bool same = again.size() == ba_results.size();
    for (std::size_t i = 0; same && i < again.size(); ++i)
      same = again[i].has_pose == ba_results[i].has_pose && cv::norm(again[i].R - ba_results[i].R) == 0 &&
             cv::norm(again[i].t - ba_results[i].t) == 0 && again[i].map_points == ba_results[i].map_points;
    check(same, "BA 를 켠 실행이 결정적임");
  }

  if (g_failures == 0) std::cout << "vo_test: all passed\n";
  return g_failures == 0 ? 0 : 1;
}
