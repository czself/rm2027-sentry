// Copyright 2026 RM2027 Sentry contributors
// Standalone regression: links the production tracker.cpp and EKF implementation.
#include "armor_tracker/tracker.hpp"

#include <cmath>
#include <cstring>
#include <iostream>
#include <new>
#include <stdexcept>

namespace
{
using rm_auto_aim::ExtendedKalmanFilter;
using rm_auto_aim::Tracker;
constexpr double kDt = 1.0 / 120.0;
unsigned checks = 0;

void require(bool condition, const char * message)
{
  ++checks;
  if (!condition) {
    throw std::runtime_error(message);
  }
}

void near(double actual, double expected)
{
  require(std::abs(actual - expected) < 1e-9, "EKF prediction mismatch");
}

Eigen::MatrixXd observation_jacobian(const Eigen::VectorXd & x)
{
  Eigen::MatrixXd out = Eigen::MatrixXd::Zero(4, 9);
  out(0, 0) = out(1, 2) = out(2, 4) = out(3, 6) = 1.0;
  out(0, 6) = x(8) * std::sin(x(6));
  out(1, 6) = -x(8) * std::cos(x(6));
  out(0, 8) = -std::cos(x(6));
  out(1, 8) = -std::sin(x(6));
  return out;
}

ExtendedKalmanFilter filter()
{
  // Constant-velocity, 9-state fixture. The state machine and EKF being tested
  // are production code; this supplies their configurable process/measurement model.
  const auto f = [](const Eigen::VectorXd & x) {
    Eigen::VectorXd next = x;
    for (int i : {0, 2, 4, 6}) {
      next(i) += kDt * x(i + 1);
    }
    return next;
  };
  const auto jf = [](const Eigen::VectorXd &) {
    Eigen::MatrixXd out = Eigen::MatrixXd::Identity(9, 9);
    for (int i : {0, 2, 4, 6}) {
      out(i, i + 1) = kDt;
    }
    return out;
  };
  const auto h = [](const Eigen::VectorXd & x) {
    Eigen::VectorXd out(4);
    out << x(0) - x(8) * std::cos(x(6)), x(2) - x(8) * std::sin(x(6)), x(4), x(6);
    return out;
  };
  return ExtendedKalmanFilter(
    f, h, jf, observation_jacobian,
    []() -> Eigen::MatrixXd {return Eigen::MatrixXd::Identity(9, 9) * 1e-6;},
    [](const Eigen::VectorXd &) -> Eigen::MatrixXd {
      return Eigen::MatrixXd::Identity(4, 4) * 1e-3;
    }, Eigen::MatrixXd::Identity(9, 9));
}

Tracker::Armors::SharedPtr observation(const Eigen::VectorXd & x, const std::string & id)
{
  auto msg = std::make_shared<Tracker::Armors>();
  Tracker::Armor armor;
  armor.number = id;
  armor.type = "small";
  armor.pose.position.x = x(0) - x(8) * std::cos(x(6));
  armor.pose.position.y = x(2) - x(8) * std::sin(x(6));
  armor.pose.position.z = x(4);
  armor.pose.orientation.z = std::sin(x(6) / 2.0);
  armor.pose.orientation.w = std::cos(x(6) / 2.0);
  msg->armors.push_back(armor);
  return msg;
}

void confirm(Tracker & tracker, const Tracker::Armors::SharedPtr & msg)
{
  require(tracker.tracker_state == Tracker::DETECTING, "initial detection state");
  tracker.update(msg);
  require(tracker.tracker_state == Tracker::DETECTING, "confirmation counter must start at zero");
  tracker.update(msg);
  require(tracker.tracker_state == Tracker::TRACKING, "two matches should confirm target");
}

void expect_full_loss_budget(Tracker & tracker, const Tracker::Armors::SharedPtr & empty)
{
  for (int missed = 1; missed <= 9; ++missed) {
    tracker.update(empty);
    require(tracker.tracker_state == Tracker::TEMP_LOST, "blink exhausted loss budget early");
  }
  tracker.update(empty);
  require(tracker.tracker_state == Tracker::LOST, "tenth missed frame must clear tracking");
}

void check_radius_projection(double bound, double sign)
{
  Tracker tracker(0.15, 1.0);
  tracker.ekf = filter();
  tracker.tracking_thres = 1;
  tracker.lost_thres = 9;
  Eigen::VectorXd x = Eigen::VectorXd::Zero(9);
  x(0) = 4.0;
  x(2) = 0.5;
  x(6) = 0.7;
  x(8) = bound - sign * 0.001;
  tracker.init(observation(x, "4"));
  tracker.ekf.reset(x);

  // Compare the bounded observation with the same update before projection.
  auto reference = tracker.ekf;
  x(8) += sign * 0.04;
  tracker.update(observation(x, "4"));
  reference.predict();
  const Eigen::VectorXd raw = reference.update(tracker.measurement);
  require(sign * (raw(8) - bound) > 0, "fixture did not cross radius limit");
  near(tracker.target_state(8), bound);
  const auto before = observation(raw, "4")->armors.front().pose.position;
  const auto after = observation(tracker.target_state, "4")->armors.front().pose.position;
  near(after.x, before.x);
  near(after.y, before.y);
  const auto & p = tracker.ekf.getCovariance();
  require(p.allFinite() && p.isApprox(p.transpose()), "invalid projected covariance");
  near(p.row(8).norm(), 0.0);
  const auto a = observation_jacobian(raw);
  const auto b = observation_jacobian(tracker.target_state);
  require(
    (a * reference.getCovariance() * a.transpose()).isApprox(b * p * b.transpose(), 1e-9),
    "projection changed the observation covariance");
  const Eigen::VectorXd next = tracker.ekf.predict();
  near(next(0), tracker.target_state(0) + kDt * tracker.target_state(1));
  near(next(2), tracker.target_state(2) + kDt * tracker.target_state(3));
  near(next(8), bound);
  require(tracker.ekf.getCovariance()(8, 8) > 0, "missing process noise after clipping");
}
void check_multi_plate_handoff()
{
  for (bool reverse : {false, true}) {
    Tracker tracker(0.35, 0.6);
    tracker.ekf=filter(); tracker.tracking_thres=1; tracker.lost_thres=9;
    Eigen::VectorXd x=Eigen::VectorXd::Zero(9);
    x(0)=3; x(4)=.5; x(6)=.9; x(7)=2.576; x(8)=.24;
    tracker.init(observation(x,"4"));
    tracker.tracker_state=Tracker::TRACKING;
    tracker.ekf.reset(x); tracker.another_r=.28; tracker.dz=.02;
    x(6)+=kDt*x(7);
    auto outgoing=observation(x,"4");
    Eigen::VectorXd next=x; next(6)-=std::acos(-1.)/2; next(8)=.28; next(4)+=.02;
    auto incoming=observation(next,"4");
    auto both=reverse ? incoming : outgoing;
    both->armors.push_back((reverse ? outgoing : incoming)->armors.front());
    tracker.update(both);
    require(tracker.hasValidEstimate(false),"two visible plates blocked handoff");
    near(tracker.target_state(6),next(6));
    near(tracker.target_state(7),2.576);
    near(tracker.target_state(8),.28);
    near(tracker.another_r,.24);
    near(tracker.dz,-.02);
    near(tracker.target_state(3),0.0);
  }
}
}  // namespace

int main()
{
  // Deterministically expose regressions that read uninitialized counters.
  alignas(Tracker) unsigned char storage[sizeof(Tracker)];
  std::memset(storage, 0x7f, sizeof(storage));
  Tracker * tracker = new (storage) Tracker(0.15, 1.0);
  try {
    check_multi_plate_handoff();
    tracker->ekf = filter();
    tracker->tracking_thres = 1;
    tracker->lost_thres = static_cast<int>(0.08 / kDt);
    require(tracker->lost_thres == 9, "120Hz loss threshold fixture");
    Eigen::VectorXd state = Eigen::VectorXd::Zero(9);
    state(0) = 4.0;
    state(2) = 0.5;
    state(4) = 0.3;
    state(8) = 0.26;
    auto msg = observation(state, "1");
    const auto empty = std::make_shared<Tracker::Armors>();
    tracker->init(msg);
    confirm(*tracker, msg);

    state = tracker->target_state;
    state(1) = 0.5;
    state(3) = -0.25;
    state(5) = 0.1;
    state(7) = 4.0;
    tracker->ekf.setState(state);
    tracker->update(empty);
    tracker->update(empty);
    require(tracker->tracker_state == Tracker::TEMP_LOST, "two-frame blink should bridge");
    require(tracker->hasValidEstimate(true), "consistent history should remain valid");
    require(!tracker->hasValidEstimate(false), "prediction disabled");
    for (int i : {0, 2, 4, 6}) {
      near(tracker->target_state(i), state(i) + 2.0 * kDt * state(i + 1));
    }
    Eigen::VectorXd next = tracker->target_state;
    for (int i : {0, 2, 4, 6}) {
      next(i) += kDt * next(i + 1);
    }
    tracker->update(observation(next, "1"));
    require(tracker->tracker_state == Tracker::TRACKING, "matching target must recover from blink");
    expect_full_loss_budget(*tracker, empty);

    // Interrupt DETECTING and TEMP_LOST, then reinitialize a different target.
    // Neither confirmation counts nor missed-frame counts may leak across init().
    msg = observation(state, "2");
    tracker->init(msg);
    tracker->update(msg);
    require(tracker->tracker_state == Tracker::DETECTING, "partial confirmation fixture");
    tracker->init(observation(state, "3"));
    confirm(*tracker, observation(state, "3"));
    for (int i = 0; i < 5; ++i) {
      tracker->update(empty);
    }
    require(tracker->tracker_state == Tracker::TEMP_LOST, "partial loss fixture");
    tracker->init(msg);
    require(tracker->tracked_id == "2", "reinitialized target ID");
    confirm(*tracker, msg);
    expect_full_loss_budget(*tracker, empty);

    check_radius_projection(0.40, 1.0);
    check_radius_projection(0.12, -1.0);

    // A corrupt prior must not be rehabilitated by projection or a blink.
    tracker->init(msg);
    confirm(*tracker, msg);
    require(tracker->hasValidEstimate(false), "valid observation was rejected");
    auto inconsistent = tracker->target_state;
    inconsistent(0) += std::cos(inconsistent(6));
    inconsistent(2) += std::sin(inconsistent(6));
    inconsistent(8) += 1.0;
    tracker->ekf.setState(inconsistent);
    tracker->update(observation(inconsistent, "2"));
    require(tracker->tracker_state == Tracker::TRACKING, "fixture must pass prior association");
    require(!tracker->hasValidEstimate(true), "invalid prior published");
    tracker->update(empty);
    require(!tracker->hasValidEstimate(true), "invalid estimate leaked through a blink");
    tracker->init(msg);
    require(!tracker->hasValidEstimate(true), "unconfirmed track published");
    tracker->~Tracker();
    std::cout << checks << " checks PASS: tracker initialization, 2-frame EKF blink prediction, recovery, "
      "9+1 missed-frame timeout, reinitialization, radius bounds/covariance, two-candidate handoff in both orders\n";
    return 0;
  } catch (const std::exception & ex) {
    tracker->~Tracker();
    std::cerr << "FAIL: " << ex.what() << '\n';
    return 1;
  }
}
