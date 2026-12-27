#include <cmath>
#include <limits>
#include <stdexcept>

#include "tasks/auto_aim/target.hpp"
#include "tools/math_tools.hpp"

namespace
{
using Filter = tools::ExtendedKalmanFilter;

void check(bool ok, const char * message)
{
  if (!ok) throw std::runtime_error(message);
}

void near(double actual, double expected)
{
  check(std::isfinite(actual) && std::abs(actual - expected) < 1e-9, "Unexpected statistic");
}

void check_ekf()
{
  const Eigen::Matrix4d I = Eigen::Matrix4d::Identity();
  const Eigen::Vector4d zero = Eigen::Vector4d::Zero();
  Filter filter(zero, I);
  check(filter.recent_nis_failures.empty() && filter.data.at("nis_valid") == 0, "Initial NIS");
  near(filter.last_nis, 0);
  near(filter.data.at("nis_threshold"), 9.487729036781154);
  int calls = 0;
  filter.update(Eigen::Vector4d{5, 0, 0, 0}, I, I, [&](const Eigen::VectorXd & x) {
    ++calls;
    return x;
  });
  check(calls == 1, "Observation model evaluated more than once");
  near(filter.last_nis, 12.5);  // 先验 S = 2I，创新为 5。
  near(filter.data.at("residual_yaw"), 5);
  near(filter.data.at("update_correction_norm"), 2.5);
  near(filter.x[0], 2.5);
  near(filter.P(0, 0), 0.5);
  near(filter.data.at("nis_fail"), 1);
  filter.update(filter.x, I, I);
  near(filter.data.at("nis_fail"), 0);
  near(filter.data.at("recent_nis_failures"), 0.5);
  const auto prior_x = filter.x;
  const auto prior_P = filter.P;
  filter.update(zero, I, -prior_P);
  check(
    filter.data.at("nis_valid") == 0 && filter.x == prior_x && filter.P == prior_P,
    "Singular innovation changed posterior");
  filter.update(Eigen::Vector4d::Constant(std::numeric_limits<double>::quiet_NaN()), I, I);
  check(
    filter.recent_nis_failures.size() == 2 && filter.data.at("nis_valid") == 0,
    "Invalid data entered the NIS window");

  Filter fixed(zero, Eigen::Matrix4d::Zero());
  for (double nis : {9.48, 9.49}) {
    fixed.update(Eigen::Vector4d{0, 0, std::sqrt(nis), 0}, I, I);
    near(fixed.data.at("nis_fail"), nis > 9.488);
  }
  for (std::size_t i = 0; i < Filter::window_size; ++i) fixed.update(zero, I, I);
  check(fixed.recent_nis_failures.size() == Filter::window_size, "Wrong rolling window length");
  near(fixed.data.at("recent_nis_failures"), 0);
}

void check_imm()
{
  auto_aim::Armor armor(9, 1.f, {0, 0, 40, 20}, {{0, 0}, {40, 0}, {40, 20}, {0, 20}});
  armor.xyz_in_world = {3, 0, 0};
  armor.ypr_in_world.setZero();
  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
  auto_aim::Target target(armor, {}, 0.2, 4, Eigen::VectorXd::Ones(11));
  target.fix_normal_geometry(0.2, 0, 0, 0, false);
  const auto & filter = target.ekf();
  std::size_t samples = 0;
  for (double distance : {3.2, 3.7, 4.4, 4.5, 10.0, 4.6}) {
    target.predict(0.1);
    const double residual = distance - (filter.x[0] - filter.x[8]);
    // 目标沿 x 轴移动、半径固定时，距离创新方差恰为融合预测 Pxx + 1。
    const double expected = residual * residual / (filter.P(0, 0) + 1);
    armor.xyz_in_world.x() = distance;
    armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
    check(target.update(armor), "Valid observation rejected");
    near(filter.last_nis, expected);
    near(filter.data.at("nis"), expected);
    near(filter.data.at("residual_distance"), residual);
    near(filter.data.at("nis_fail"), expected > Filter::NIS_THRESHOLD_95_DOF_4);
    check(filter.recent_nis_failures.size() == ++samples, "IMM must record once per observation");
    check(filter.P.allFinite() && filter.P.row(8).isZero(), "Singular fixed geometry corrupted");
    target.predict(0.01);
    near(filter.data.at("nis"), expected);
    check(filter.recent_nis_failures.size() == samples, "Prediction changed NIS history");
  }
  armor.ypr_in_world[0] = 2 * CV_PI - 0.01;
  check(target.update(armor), "Wrapped angle rejected");
  near(filter.data.at("residual_angle"), -0.01);
  const auto prior = filter.x;
  armor.ypr_in_world[0] = std::numeric_limits<double>::infinity();
  check(
    !target.update(armor) && filter.x == prior && filter.recent_nis_failures.size() == samples + 1,
    "Invalid observation changed target");
}
}  // namespace

int main()
{
  check_ekf();
  check_imm();
}
