#ifndef TOOLS__EXTENDED_KALMAN_FILTER_HPP
#define TOOLS__EXTENDED_KALMAN_FILTER_HPP

#include <Eigen/Dense>
#include <deque>
#include <functional>
#include <map>
#include <optional>
#include <string>

namespace tools
{
class ExtendedKalmanFilter
{
public:
  struct Innovation
  {
    Eigen::VectorXd residual;
    double nis;
    double log_likelihood;
  };

  // 先算出候选后验，IMM 的两个模型都成功后再一起提交。
  struct Update
  {
    Eigen::VectorXd x;
    Eigen::MatrixXd P;
    Innovation innovation;
  };

  static constexpr double NIS_THRESHOLD_95_DOF_4 = 9.487729036781154;

  Eigen::VectorXd x;
  Eigen::MatrixXd P;

  ExtendedKalmanFilter() = default;
  ExtendedKalmanFilter(
    const Eigen::VectorXd & x0, const Eigen::MatrixXd & P0,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> x_add =
      [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) { return a + b; });

  Eigen::VectorXd predict(const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q);

  Eigen::VectorXd predict(
    const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &)> f);

  Eigen::VectorXd update(
    const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract =
      [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) { return a - b; });

  Eigen::VectorXd update(
    const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &)> h,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract =
      [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) { return a - b; });

  std::optional<Innovation> innovation(
    const Eigen::VectorXd & residual, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
    Eigen::MatrixXd * gain = nullptr) const;
  std::optional<Update> prepare_update(
    const Eigen::VectorXd & residual, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R) const;
  void record_innovation(const Innovation & statistics, double correction_norm);
  void invalidate_innovation();

  std::map<std::string, double> data{
    {"residual_yaw", 0}, {"residual_pitch", 0}, {"residual_distance", 0}, {"residual_angle", 0},
    {"nis", 0}, {"nis_valid", 0}, {"nis_fail", 0}, {"nis_threshold", NIS_THRESHOLD_95_DOF_4},
    {"update_correction_norm", 0}, {"recent_nis_failures", 0}};
  std::deque<int> recent_nis_failures;
  static constexpr std::size_t window_size = 100;
  double last_nis = 0;

private:
  Eigen::MatrixXd I;
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> x_add;
};
}  // namespace tools

#endif  // TOOLS__EXTENDED_KALMAN_FILTER_HPP
