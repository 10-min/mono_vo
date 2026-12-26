// T5-1: Ceres 가 빌드에 연결되어 동작하는지 확인하는 최소 시험.
// y = exp(m x + c) 를 잡음 없는 데이터에 맞춰 (m, c) 를 복원한다.
#include <ceres/ceres.h>

#include <cmath>
#include <iostream>
#include <vector>

namespace {

struct ExpResidual {
  ExpResidual(double x, double y) : x_(x), y_(y) {}
  template <typename T>
  bool operator()(const T* const m, const T* const c, T* residual) const {
    residual[0] = T(y_) - ceres::exp(m[0] * T(x_) + c[0]);
    return true;
  }
  double x_, y_;
};

}  // namespace

int main() {
  const double true_m = 0.3, true_c = 0.1;
  double m = 0.0, c = 0.0;  // 초기값은 일부러 멀리
  ceres::Problem problem;
  for (int i = 0; i < 50; ++i) {
    const double x = 0.05 * i;
    const double y = std::exp(true_m * x + true_c);
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<ExpResidual, 1, 1, 1>(new ExpResidual(x, y)),
                             nullptr, &m, &c);
  }
  ceres::Solver::Options options;
  options.linear_solver_type = ceres::DENSE_QR;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);

  int failures = 0;
  if (!summary.IsSolutionUsable()) { std::cerr << "FAIL: 해를 쓸 수 없음\n"; ++failures; }
  if (std::abs(m - true_m) > 1e-6 || std::abs(c - true_c) > 1e-6) {
    std::cerr << "FAIL: 복원 값 m=" << m << " c=" << c << " (기대 0.3, 0.1)\n";
    ++failures;
  }
  if (failures == 0) std::cout << "ceres_test: all passed (m=" << m << ", c=" << c << ")\n";
  return failures == 0 ? 0 : 1;
}
