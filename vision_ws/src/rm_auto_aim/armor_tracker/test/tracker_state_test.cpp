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

void require(bool condition, const char * message)
{
  if (!condition) {
    throw std::runtime_error(message);
  }
}

void near(double actual, double expected)
{
  require(std::abs(actual - expected) < 1e-9, "EKF prediction mismatch");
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
  const auto jh = [](const Eigen::VectorXd & x) {
    Eigen::MatrixXd out = Eigen::MatrixXd::Zero(4, 9);
    out(0, 0) = out(1, 2) = out(2, 4) = out(3, 6) = 1.0;
    out(0, 6) = x(8) * std::sin(x(6));
    out(1, 6) = -x(8) * std::cos(x(6));
    out(0, 8) = -std::cos(x(6));
    out(1, 8) = -std::sin(x(6));
    return out;
  };
  return ExtendedKalmanFilter(
    f, h, jf, jh, []() -> Eigen::MatrixXd {return Eigen::MatrixXd::Identity(9, 9) * 1e-6;},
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
}  // namespace

int main()
{
  // Deterministically expose regressions that read uninitialized counters.
  alignas(Tracker) unsigned char storage[sizeof(Tracker)];
  std::memset(storage, 0x7f, sizeof(storage));
  Tracker * tracker = new (storage) Tracker(0.15, 1.0);
  try {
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
    tracker->~Tracker();
    std::cout << "PASS: tracker initialization, 2-frame EKF blink prediction, recovery, "
      "9+1 missed-frame timeout, and target reinitialization counters\n";
    return 0;
  } catch (const std::exception & ex) {
    tracker->~Tracker();
    std::cerr << "FAIL: " << ex.what() << '\n';
    return 1;
  }
}
