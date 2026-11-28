// Copyright 2026 aatb-ch
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Robustness against what the link, the host and the configuration can do:
// sequence numbers out of order, a stalled controller manager, a command the
// step limit cannot follow (lag trip), malformed datagrams, unsafe
// parameters, partial claims. Each test asserts the safe outcome; numbers are
// recorded as test properties. Datagrams from another sender on the EGM port
// are kept out by the host firewall (see ANALYSIS.md), not the driver.

#include "hw_test_fixture.hpp"

#include <limits>

using namespace abb_test;
using namespace std::chrono_literals;

namespace
{
const Joints START{ 0.0, 20.0, -30.0, 0.0, 45.0, 0.0 };
constexpr double VMAX = 2.0;  // rad/s

// The fake robot plus single datagrams with a chosen sequence number and
// position (sent from another socket).
class InjectingRobot : public FakeEgmRobot
{
public:
  InjectingRobot(uint16_t port, const Joints& start) : FakeEgmRobot(port, start), port_(port)
  {
    other_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  }
  ~InjectingRobot()
  {
    ::close(other_);
  }
  uint32_t seqno()
  {
    std::lock_guard<std::mutex> l(m_);
    return seqno_;
  }
  // planned != measured without motion.
  void setPlannedAndMeasured(const Joints& planned, const Joints& measured)
  {
    std::lock_guard<std::mutex> l(m_);
    position_ = planned;
    reference_ = planned;
    for (int i = 0; i < 6; ++i)
    {
      sag_[i] = measured[i] - planned[i];
    }
  }
  // One EgmRobot datagram with the given sequence number and joints, with the
  // robot's next time stamp, optionally with external joints (malformed for
  // a 6-axis robot).
  void inject(uint32_t seqno, const Joints& planned, const Joints& measured, int external_joints = 0)
  {
    std::string out;
    {
      std::lock_guard<std::mutex> l(m_);
      const auto keep_seq = seqno_;
      const auto keep_pos = position_;
      const auto keep_ref = reference_;
      const auto keep_sag = sag_;
      const auto keep_tm = tm_ms_;
      seqno_ = seqno;
      reference_ = planned;
      position_ = measured;
      sag_ = Joints{};
      auto msg = buildMessage(std::chrono::seconds(1));
      for (int i = 0; i < external_joints; ++i)
      {
        msg.mutable_feedback()->mutable_externaljoints()->add_joints(0.0);
        msg.mutable_planned()->mutable_externaljoints()->add_joints(0.0);
      }
      msg.SerializeToString(&out);
      seqno_ = keep_seq;
      position_ = keep_pos;
      reference_ = keep_ref;
      sag_ = keep_sag;
      tm_ms_ = keep_tm;
    }
    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    dst.sin_port = htons(port_);
    ::sendto(other_, out.data(), out.size(), 0, reinterpret_cast<sockaddr*>(&dst), sizeof(dst));
  }

private:
  uint16_t port_;
  int other_{ -1 };
};

class Robustness : public HwTest
{
protected:
  void startInjecting(const Joints& start)
  {
    port_ = nextPort() + 3000;
    robot_ = std::make_unique<InjectingRobot>(port_, start);
  }
  InjectingRobot& robot()
  {
    return static_cast<InjectingRobot&>(*robot_);
  }
  void restart(const Joints& start)
  {
    hw_.reset();
    if (robot_)
    {
      robot_->stop();
    }
    startInjecting(start);
  }
  static double maxDevJ1(const std::vector<EgmReply>& r, double ref)
  {
    double m = 0.0;
    for (const auto& x : r)
    {
      m = std::max(m, std::abs(x.position[0] - ref));
    }
    return m;
  }
  // Largest joint_1 reference speed [deg/s] over any window of at least
  // window_ms of replies, as the robot received them.
  static double maxRate(const std::vector<EgmReply>& r, double window_ms)
  {
    double best = 0.0;
    size_t j = 0;
    for (size_t i = 1; i < r.size(); ++i)
    {
      while (j + 1 < i && std::chrono::duration<double, std::milli>(r[i].stamp - r[j + 1].stamp).count() >= window_ms)
      {
        ++j;
      }
      const double dt = std::chrono::duration<double>(r[i].stamp - r[j].stamp).count();
      if (dt * 1000.0 >= window_ms)
      {
        best = std::max(best, std::abs(r[i].position[0] - r[j].position[0]) / dt);
      }
    }
    return best;
  }
  // read()/write() with the MEASURED period, as ros2_control_node passes it.
  void measuredLoop(int n, const std::function<void()>& controller)
  {
    auto next = std::chrono::steady_clock::now();
    for (int i = 0; i < n && active_; ++i)
    {
      const auto now = std::chrono::steady_clock::now();
      const rclcpp::Duration period(now - last_cycle_);
      last_cycle_ = now;
      hw_->read(clock_.now(), period);
      controller();
      if (hw_->write(clock_.now(), period) == return_type::DEACTIVATE)
      {
        hw_->on_deactivate(rclcpp_lifecycle::State());
        active_ = false;
      }
      next += cm_period_;
      std::this_thread::sleep_until(next);
    }
  }
  std::chrono::steady_clock::time_point last_cycle_{ std::chrono::steady_clock::now() };
};
}  // namespace

// ------------------------------------------------- sequence numbers
// A low sequence number while the session runs is a new session at once (as
// upstream): the hardware deactivates in that cycle and holds what was sent.
// Here the datagram carries the robot's own position.
TEST_F(Robustness, LowSequenceNumberIsANewSessionAtOnce)
{
  startInjecting(START);
  robot_->setFollow(true, 100.0);
  robot_->start();
  init({ { "egm_max_step_scale", "1.0" }, { "egm_loss_grace_ms", "500" } }, VMAX);
  ASSERT_TRUE(activate());
  run(250);
  robot_->setSending(false);  // the injected datagram is then the newest message
  run(5);
  robot_->clearReplies();
  robot().inject(3, START, START);
  int cycles = 0;
  for (; cycles < 10 && active_; ++cycles)
  {
    cycle();
    std::this_thread::sleep_for(2ms);
  }
  EXPECT_FALSE(active_);
  RecordProperty("cycles_to_deactivate", std::to_string(cycles));
  EXPECT_LE(cycles, 3);
  robot_->setSending(true);
  run(250);
  EXPECT_LT(maxDevJ1(robot_->replies(), START[0]), 1e-6);
}

// A single datagram with a higher sequence number than the robot's while
// the robot pauses (shorter than the grace): the robot's own messages are
// then stale (lower numbers). Fail safe: no reply jumps (unclaimed: none
// moves), and the hardware deactivates (lag trip when claimed and moving,
// else the grace).
TEST_F(Robustness, HighSequenceNumberDatagramFailsSafe)
{
  for (const bool claimed : { false, true })
  {
    restart(START);
    robot_->setFollow(true, 200.0);
    robot_->start();
    init({ { "egm_max_step_scale", "1.0" }, { "egm_loss_grace_ms", "500" } }, VMAX);
    ASSERT_TRUE(activate());
    if (claimed)
    {
      claim(true);
    }
    double q = START[0] * DEG;
    auto controller = [&] {
      if (claimed)
      {
        q += 0.5 * 0.002;
        command("joint_1", q);
      }
    };
    run(250, controller);
    robot_->setSending(false);
    run(10, controller);
    const double last_sent = robot_->replies().back().position[0];
    robot_->clearReplies();
    Joints other = START;
    other[0] = last_sent + 30.0;
    robot().inject(5000000u, other, other);
    run(10, controller);
    robot_->setSending(true);
    run(400, controller);
    const auto r = robot_->replies();
    ASSERT_GT(r.size(), 20u);
    const double step = maxStep(r);
    RecordProperty(std::string("max_step_deg_") + (claimed ? "claimed" : "idle"), std::to_string(step));
    EXPECT_LE(step, (claimed ? VMAX * 0.004 : 1e-9) / DEG + 1e-6) << (claimed ? "claimed" : "idle");
    if (!claimed)
    {
      EXPECT_LT(maxDevJ1(r, last_sent), 1e-6);
    }
    EXPECT_FALSE(active_) << (claimed ? "claimed" : "idle");
  }
}

// A real new session from the same robot (sequence number back to 0, the
// arm moved in between) is still a new session. As on a virtual controller:
// the old session ends with MCI_STOPPED messages, the new one starts with a
// few. Hardware inactive (read() answers EGM): the new position is held.
TEST_F(Robustness, NewSessionIsStillDetected)
{
  startInjecting(START);
  robot_->start();
  init({ { "egm_loss_grace_ms", "500" } }, VMAX);
  run(250);
  robot_->setStates(true, false, true);
  run(25);
  robot_->newSession();
  run(10);
  const Joints moved{ 5.0, 25.0, -20.0, 10.0, 40.0, -10.0 };
  robot_->setPosition(moved);  // only the new session's messages report it
  run(10);
  robot_->setStates(true, true, true);
  run(10);
  robot_->clearReplies();
  run(200);
  const auto r = robot_->replies();
  ASSERT_GT(r.size(), 50u);
  EXPECT_LT(maxDeviation(r, moved), 1e-6);
  EXPECT_TRUE(activate()) << "the new session is the running one";
}

// ------------------------------------------------- stalled controller manager
// The controller manager stalls (no read()/write()) for 300 ms while the
// robot keeps sending; afterwards abb_libegm answers the queued messages at
// the controller rate (~500/s). read()/write() get the measured period.
// Moving slowly (the lag the stall leaves stays below the lag trip): no reply
// steps more than the step limit, and the reference catches up. (The
// replies come twice as fast as the robot's own rate, so the catch-up moves
// faster than scale x max_velocity in wall time, for at most the lag trip's
// worth: a known limit.)
TEST_F(Robustness, BacklogAfterAStallStaysWithinTheStepLimit)
{
  for (const char* scale : { "1.0", "1.5" })
  {
    restart(START);
    robot_->setFollow(true);
    robot_->start();
    init({ { "egm_max_step_scale", scale }, { "egm_loss_grace_ms", "500" } }, VMAX);
    ASSERT_TRUE(activate());
    claim(true);
    const auto t0 = std::chrono::steady_clock::now();
    const double q0 = START[0] * DEG;
    double q = q0;
    auto controller = [&] {
      const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      q = q0 + 0.1 * VMAX * t;
      command("joint_1", q);
    };
    last_cycle_ = std::chrono::steady_clock::now();
    measuredLoop(250, controller);
    robot_->clearReplies();
    std::this_thread::sleep_for(300ms);
    measuredLoop(400, controller);
    ASSERT_TRUE(active_);
    const double limit = std::stod(scale) * VMAX * 0.004 / DEG;
    const double step = maxStep(robot_->replies());
    RecordProperty(std::string("max_step_x_limit_") + scale, std::to_string(step / limit));
    EXPECT_LE(step, limit + 1e-6) << "scale " << scale;
    EXPECT_NEAR(robot_->replies().back().position[0], q / DEG, 1.0) << "scale " << scale;
  }
}

// Moving fast, the same stall leaves a lag beyond the lag trip: the hardware
// deactivates instead of catching up. If the controller brakes after the
// stall instead (a watchdog's braking goal where the arm was when the stall
// began), nothing lags and it may stay active. Either way the robot never
// moves faster than the limit, and not on by itself.
TEST_F(Robustness, FastMotionStallDeactivatesInsteadOfCatchingUp)
{
  for (const bool braking_after : { false, true })
  {
    restart(START);
    robot_->setFollow(true);
    robot_->start();
    init({ { "egm_max_step_scale", "1.0" }, { "egm_loss_grace_ms", "500" } }, VMAX);
    ASSERT_TRUE(activate());
    claim(true);
    const auto t0 = std::chrono::steady_clock::now();
    const double q0 = START[0] * DEG;
    bool braking = false;
    const double brake_at = q0 + 0.6 * VMAX * 0.5;
    auto controller = [&] {
      const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      command("joint_1", braking ? brake_at : q0 + 0.6 * VMAX * t);
    };
    last_cycle_ = std::chrono::steady_clock::now();
    measuredLoop(250, controller);
    robot_->clearReplies();
    std::this_thread::sleep_for(300ms);
    braking = braking_after;
    const double at_stall = robot_->position()[0];
    measuredLoop(400, controller);
    if (!braking_after)
    {
      EXPECT_FALSE(active_);
    }
    run(100, controller);
    const double rate = maxRate(robot_->replies(), 40.0);
    RecordProperty(std::string("rate_x_limit_") + (braking_after ? "braking" : "moving"),
                   std::to_string(rate / (VMAX / DEG)));
    EXPECT_LE(rate, 1.15 * VMAX / DEG);
    RecordProperty(std::string("travel_after_stall_deg_") + (braking_after ? "braking" : "moving"),
                   std::to_string(robot_->position()[0] - at_stall));
    EXPECT_LT(std::abs(robot_->position()[0] - at_stall), 6.0);
  }
}

// The lag trip (defaults: step scale 1.5, 10 deg): a link gap at speed
// (shorter than the grace) leaves the position sent behind the command, by
// more than the trip; the controller stops right after the gap. The hardware deactivates and holds what was
// sent, so nothing runs on after the stop (without the trip the reference
// would catch up the lag after the controller stopped).
TEST_F(Robustness, LagBeyondTheTripDeactivatesNoRunOn)
{
  startInjecting(START);
  robot_->setFollow(true);
  robot_->start();
  init({ { "egm_loss_grace_ms", "500" } }, VMAX);
  ASSERT_TRUE(activate());
  claim(true);
  double q = START[0] * DEG;
  double v = 0.75 * VMAX;
  auto controller = [&] {
    q += v * 0.002;
    command("joint_1", q);
  };
  run(100, controller, false);
  robot_->setSending(false);
  run(100, controller, false);  // 200 ms gap: ~17 deg of lag
  v = 0.0;                     // the controller stops
  robot_->setSending(true);
  const double at_stop = robot_->position()[0];
  run(250, controller, false);
  EXPECT_FALSE(active_);
  RecordProperty("travel_after_stop_deg", std::to_string(robot_->position()[0] - at_stop));
  // At most what was already forwarded: one reply's step plus one controller
  // cycle (a message arriving between read() and write()).
  EXPECT_LE(std::abs(robot_->position()[0] - at_stop), (1.5 * VMAX * 0.004 + VMAX * 0.002) / DEG + 1e-6)
      << "the reference ran on after the controller stopped";
}

// A stall longer than the grace is a silence: the hardware deactivates
// instead of catching up (here with the step limit off, so the lag trip does
// not see it: the catch-up would go out in one reply).
TEST_F(Robustness, StallLongerThanTheGraceDeactivates)
{
  startInjecting(START);
  robot_->setFollow(true);
  robot_->start();
  init({ { "egm_max_step_scale", "0" }, { "egm_loss_grace_ms", "500" } }, VMAX);
  ASSERT_TRUE(activate());
  claim(true);
  const auto t0 = std::chrono::steady_clock::now();
  const double q0 = START[0] * DEG;
  auto controller = [&] {
    const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    command("joint_1", q0 + 0.3 * VMAX * t);
  };
  run(250, controller);
  std::this_thread::sleep_for(800ms);
  const double after_stall = robot_->position()[0];
  run(500, controller);
  EXPECT_FALSE(active_);
  RecordProperty("travel_after_stall_deg", std::to_string(robot_->position()[0] - after_stall));
  EXPECT_LT(std::abs(robot_->position()[0] - after_stall), 1.0) << "the motion resumed by itself after the stall";
}

// A datagram the managers cannot take (an external joint on a 6-axis robot)
// never throws out of read(); the session goes on, the hold stays put.
TEST_F(Robustness, MalformedDatagramDoesNotThrow)
{
  startInjecting(START);
  robot_->setFollow(true);
  robot_->start();
  init({ { "egm_loss_grace_ms", "500" } }, VMAX);
  ASSERT_TRUE(activate());
  claim(true);
  double q = START[0] * DEG;
  auto controller = [&] {
    q += 0.5 * 0.002;
    command("joint_1", q);
    command("joint_1", 0.5, "velocity");
  };
  run(250, controller);
  for (int i = 0; i < 20; ++i)
  {
    if (i < 5)
    {
      Joints bad = START;
      bad[0] += 30.0;
      robot().inject(robot().seqno() + 1, bad, bad, 1);
      std::this_thread::sleep_for(1300us);
    }
    EXPECT_NO_THROW(hw_->read(clock_.now(), rclcpp::Duration(cm_period_)));
    controller();
    EXPECT_NO_THROW(hw_->write(clock_.now(), rclcpp::Duration(cm_period_)));
    std::this_thread::sleep_for(2ms);
  }
  EXPECT_NEAR(state("joint_1") / DEG, robot_->position()[0], 1.0);
  claim(false);
  run(10);
  robot_->clearReplies();
  run(100);
  const auto r = robot_->replies();
  ASSERT_GT(r.size(), 20u);
  EXPECT_EQ(maxStep(r), 0.0);
  EXPECT_EQ(r.back().speed[0], 0.0);
}

// ------------------------------------------------- parameters, data, claims
// A step scale below 1 lags a command within max_velocity and runs on after
// the controller stopped: refused at configuration.
TEST_F(Robustness, StepScaleBelowOneIsRefused)
{
  startInjecting(START);
  for (const char* bad : { "0.25", "0.99", "-1" })
  {
    abb_hardware_interface::ABBSystemHardware hw;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    EXPECT_EQ(hw.on_init(makeInfo(port_, { { "egm_max_step_scale", bad } }, VMAX)), CallbackReturn::ERROR) << bad;
#pragma GCC diagnostic pop
  }
  for (const char* good : { "0", "1", "1.5" })
  {
    abb_hardware_interface::ABBSystemHardware hw;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    EXPECT_EQ(hw.on_init(makeInfo(port_ + 500, { { "egm_max_step_scale", good } }, VMAX)), CallbackReturn::SUCCESS)
        << good;
#pragma GCC diagnostic pop
  }
}

// A controller claiming only the velocity: the position is held, so no speed
// reference goes out.
TEST_F(Robustness, VelocityOnlyClaimSendsNoSpeedRef)
{
  startInjecting(START);
  robot_->start();
  init({ { "velocity_command_mode", "scaled" }, { "velocity_feedforward_scale", "0.25" } }, VMAX);
  ASSERT_TRUE(activate());
  const std::vector<std::string> names{ "joint_1/velocity" };
  ASSERT_EQ(hw_->prepare_command_mode_switch(names, {}), return_type::OK);
  ASSERT_EQ(hw_->perform_command_mode_switch(names, {}), return_type::OK);
  run(50, [&] { command("joint_1", 1.0, "velocity"); });
  robot_->clearReplies();
  run(100, [&] { command("joint_1", 1.0, "velocity"); });
  const auto r = robot_->replies();
  ASSERT_FALSE(r.empty());
  for (const auto& x : r)
  {
    ASSERT_EQ(x.speed[0], 0.0);
  }
}

// Normal motion never trips: a command at max_velocity (defaults) for 2 s,
// accelerating and braking at 10 rad/s^2, on a steady link.
TEST_F(Robustness, MotionAtMaxVelocityNeverTrips)
{
  Joints low = START;
  low[0] = -165.0;  // ~165 deg of travel ahead (soft limit 171.4 deg)
  startInjecting(low);
  robot_->setFollow(true);
  robot_->start();
  init({ { "egm_loss_grace_ms", "500" } }, VMAX);
  ASSERT_TRUE(activate());
  claim(true);
  double q = low[0] * DEG;
  double v = 0.0;
  int i = 0;
  auto controller = [&] {
    const double target = i++ < 750 ? VMAX : 0.0;
    v = target > v ? std::min(target, v + 10.0 * 0.002) : std::max(target, v - 10.0 * 0.002);
    q += v * 0.002;
    command("joint_1", q);
    command("joint_1", v, "velocity");
  };
  run(1000, controller);
  EXPECT_TRUE(active_);
  EXPECT_NEAR(robot_->replies().back().position[0], q / DEG, 1e-6);
}

// The threshold is a parameter: 3 deg trips on a 100 ms gap at 0.75 x
// max_velocity (~8.6 deg of lag) that the default 10 deg rides through;
// 0 is refused.
TEST_F(Robustness, LagTripThresholdIsAParameter)
{
  for (const char* lag : { "3", "10" })
  {
    restart(START);
    robot_->setFollow(true);
    robot_->start();
    init({ { "egm_loss_grace_ms", "500" }, { "egm_max_lag_deg", lag } }, VMAX);
    ASSERT_TRUE(activate());
    claim(true);
    double q = START[0] * DEG;
    auto controller = [&] {
      q += 0.75 * VMAX * 0.002;
      command("joint_1", q);
    };
    run(100, controller, false);
    robot_->setSending(false);
    run(50, controller, false);
    robot_->setSending(true);
    run(100, controller, false);
    EXPECT_EQ(active_, std::string(lag) == "10") << "egm_max_lag_deg " << lag;
  }
  abb_hardware_interface::ABBSystemHardware hw;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  EXPECT_EQ(hw.on_init(makeInfo(port_ + 500, { { "egm_max_lag_deg", "0" } }, VMAX)), CallbackReturn::ERROR);
#pragma GCC diagnostic pop
}

// Activation latches the measured position: with the robot's planned joints
// all zero (or wrong), and in a normal activation at rest, the first and
// every reply equal where the arm is: a 0 deg step.
TEST_F(Robustness, ActivationLatchesTheMeasuredPosition)
{
  for (const bool planned_zero : { true, false })
  {
    restart(START);
    if (planned_zero)
    {
      robot().setPlannedAndMeasured(Joints{}, START);
    }
    robot_->start();
    init();
    ASSERT_TRUE(activate());
    robot_->clearReplies();
    run(100);
    const auto r = robot_->replies();
    ASSERT_FALSE(r.empty());
    RecordProperty(std::string("max_dev_deg_") + (planned_zero ? "planned_zero" : "at_rest"),
                   std::to_string(maxDeviation(r, START)));
    EXPECT_LT(maxDeviation(r, START), 1e-6) << (planned_zero ? "planned all zero" : "at rest");
    EXPECT_EQ(maxStep(r), 0.0);
  }
}
