// Copyright 2022 Chen Jun

#include "armor_tracker/extended_kalman_filter.hpp"

namespace rm_auto_aim
{
ExtendedKalmanFilter::ExtendedKalmanFilter(
  const VecVecFunc & f, const VecVecFunc & h, const VecMatFunc & j_f, const VecMatFunc & j_h,
  const VoidMatFunc & u_q, const VecMatFunc & u_r, const Eigen::MatrixXd & P0)
: f(f),
  h(h),
  jacobian_f(j_f),
  jacobian_h(j_h),
  update_Q(u_q),
  update_R(u_r),
  P0_(P0),
  P_pri(P0),
  P_post(P0),
  n(P0.rows()),
  I(Eigen::MatrixXd::Identity(n, n)),
  x_pri(n),
  x_post(n)
{
}

void ExtendedKalmanFilter::setState(const Eigen::VectorXd & x0)
{
  x_pri = x0;
  x_post = x0;
  P_pri = P_post;
}

void ExtendedKalmanFilter::projectState(
  const Eigen::VectorXd & state, const Eigen::MatrixXd & jacobian)
{
  const Eigen::MatrixXd projected = jacobian * P_post * jacobian.transpose();
  P_post = 0.5 * (projected + projected.transpose());
  setState(state);
}

void ExtendedKalmanFilter::reset(const Eigen::VectorXd & x0)
{
  setState(x0);
  P_pri = P0_;
  P_post = P0_;
}

void ExtendedKalmanFilter::inflateCovariance(const Eigen::VectorXd & variance)
{
  // Adding a nonnegative diagonal preserves positive semidefiniteness and
  // retains the correlations needed to estimate velocity from measurements.
  P_post.diagonal() += variance;
  P_pri = P_post;
}

Eigen::MatrixXd ExtendedKalmanFilter::predict()
{
  F = jacobian_f(x_post), Q = update_Q();

  x_pri = f(x_post);
  P_pri = F * P_post * F.transpose() + Q;

  // handle the case when there will be no measurement before the next predict
  x_post = x_pri;
  P_post = P_pri;

  return x_pri;
}

Eigen::MatrixXd ExtendedKalmanFilter::update(const Eigen::VectorXd & z)
{
  H = jacobian_h(x_pri), R = update_R(z);

  K = P_pri * H.transpose() * (H * P_pri * H.transpose() + R).inverse();
  x_post = x_pri + K * (z - h(x_pri));
  P_post = (I - K * H) * P_pri;

  return x_post;
}

}  // namespace rm_auto_aim
