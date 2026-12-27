#include "extended_kalman_filter.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "tools/logger.hpp"
//卡尔曼滤波 (EKF)理解它是如何根据目标过去的位置，预测出子弹飞行到目标所需的时间后，目标会在哪里的。
namespace tools
{
ExtendedKalmanFilter::ExtendedKalmanFilter(
  const Eigen::VectorXd & x0, const Eigen::MatrixXd & P0,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> x_add)
: x(x0), P(P0), I(Eigen::MatrixXd::Identity(x0.rows(), x0.rows())), x_add(x_add)
{
}

Eigen::VectorXd ExtendedKalmanFilter::predict(const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q)
{
  return predict(F, Q, [&](const Eigen::VectorXd & x) { return F * x; });
}

Eigen::VectorXd ExtendedKalmanFilter::predict(
  const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &)> f)
{
  P = F * P * F.transpose() + Q;
  x = f(x);
  if ((!x.allFinite() || !P.allFinite())) {
    static bool logged_nonfinite_predict = false;
    if (!logged_nonfinite_predict) {
      logged_nonfinite_predict = true;
      tools::logger()->error(
        "[EKF] non-finite after predict: x_finite={} P_finite={}", x.allFinite(),
        P.allFinite());
    }
  }
  return x;
}

Eigen::VectorXd ExtendedKalmanFilter::update(
  const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract)
{
  return update(z, H, R, [&](const Eigen::VectorXd & x) { return H * x; }, z_subtract);
}

Eigen::VectorXd ExtendedKalmanFilter::update(
  const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &)> h,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract)
{
  invalidate_innovation();
  if (H.cols() != x.size() || H.rows() != z.size() || !x.allFinite() || !z.allFinite()) return x;
  const Eigen::VectorXd predicted = h(x);
  if (predicted.size() != z.size() || !predicted.allFinite()) return x;
  auto next = prepare_update(z_subtract(z, predicted), H, R);
  if (!next) return x;
  record_innovation(next->innovation, (next->x - x).norm());
  x = std::move(next->x);
  P = std::move(next->P);
  return x;
}

std::optional<ExtendedKalmanFilter::Innovation> ExtendedKalmanFilter::innovation(
  const Eigen::VectorXd & residual, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
  Eigen::MatrixXd * gain) const
{
  const auto n = residual.size();
  if (n == 0 || H.rows() != n || H.cols() != x.size() || R.rows() != n || R.cols() != n ||
      P.rows() != x.size() || P.cols() != x.size() || !residual.allFinite() || !x.allFinite() ||
      !P.allFinite() || !H.allFinite() || !R.allFinite())
    return std::nullopt;

  // 创新、增益和模型似然共用更新前的 S 和一次 Cholesky 分解。
  const Eigen::MatrixXd pht = P * H.transpose();
  const Eigen::MatrixXd S = H * pht + R;
  if (!S.allFinite()) return std::nullopt;
  const Eigen::LLT<Eigen::MatrixXd> llt(S);
  if (llt.info() != Eigen::Success) return std::nullopt;

  const double nis = llt.matrixL().solve(residual).squaredNorm();
  const double log_det = 2.0 * llt.matrixLLT().diagonal().array().log().sum();
  const double log_likelihood = -0.5 * (n * std::log(2.0 * std::acos(-1.0)) + log_det + nis);
  if (!std::isfinite(log_likelihood)) return std::nullopt;
  if (gain) {
    *gain = llt.solve(pht.transpose()).transpose();
    if (!gain->allFinite()) return std::nullopt;
  }
  return Innovation{residual, nis, log_likelihood};
}

std::optional<ExtendedKalmanFilter::Update> ExtendedKalmanFilter::prepare_update(
  const Eigen::VectorXd & residual, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R) const
{
  Eigen::MatrixXd K;
  auto stats = innovation(residual, H, R, &K);
  if (!stats || !x_add) return std::nullopt;
  const Eigen::VectorXd correction = K * residual;
  if (!correction.allFinite()) return std::nullopt;
  Eigen::VectorXd next_x = x_add(x, correction);
  // Joseph 形式允许固定几何状态对应的 P 行列为零。
  const Eigen::MatrixXd A = I - K * H;
  Eigen::MatrixXd next_P = A * P * A.transpose() + K * R * K.transpose();
  if (!next_x.allFinite() || !next_P.allFinite()) return std::nullopt;
  return Update{std::move(next_x), std::move(next_P), std::move(*stats)};
}

void ExtendedKalmanFilter::invalidate_innovation()
{
  data["nis_valid"] = 0;
  data["nis_fail"] = 0;
  data["update_correction_norm"] = 0;
}

void ExtendedKalmanFilter::record_innovation(const Innovation & stats, double correction_norm)
{
  last_nis = stats.nis;
  data["nis"] = last_nis;
  data["nis_valid"] = 1;
  data["update_correction_norm"] = correction_norm;
  // 只有四维 YPDA 观测使用这组阈值和残差名称。
  if (stats.residual.size() != 4) return;
  const bool failed = last_nis > NIS_THRESHOLD_95_DOF_4;
  recent_nis_failures.push_back(failed);
  if (recent_nis_failures.size() > window_size) recent_nis_failures.pop_front();
  const auto failures = std::count(recent_nis_failures.begin(), recent_nis_failures.end(), 1);
  data["recent_nis_failures"] = static_cast<double>(failures) / recent_nis_failures.size();
  data["nis_fail"] = failed;
  data["residual_yaw"] = stats.residual[0];
  data["residual_pitch"] = stats.residual[1];
  data["residual_distance"] = stats.residual[2];
  data["residual_angle"] = stats.residual[3];
}
}  // namespace tools
