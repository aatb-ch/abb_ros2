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

// Robustness against what the link and the host can do: datagrams that are
// not from the running session, a stalled controller manager (backlog drain,
// a stall past the grace), malformed datagrams, implausible robot
// references, unsafe parameters and partial claims. Each test asserts the
// safe outcome; numbers are recorded as test properties.

#include "hw_test_fixture.hpp"

#include <limits>

using namespace abb_test;
using namespace std::chrono_literals;

namespace
{
const Joints START{ 0.0, 20.0, -30.0, 0.0, 45.0, 0.0 };
constexpr double VMAX = 2.0;  // rad/s

// The fake robot plus datagrams sent from ANOTHER socket (another EGM sender
// on the port, a replayed or forged datagram), and a chosen sequence number.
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

// ------------------------------------------------- not from the session
// Datagrams with a low sequence number and their own position, sent from
// another socket while the session runs. Hardware active, nothing claims:
// the robot keeps its position.
TEST_F(Robustness, ForeignDatagramIsIgnoredWhileActive)
{
  startInjecting(START);
  robot_->setFollow(true, 100.0);
  robot_->start();
  init({ { "egm_max_step_scale", "1.0" }, { "egm_loss_grace_ms", "500" } }, VMAX);
  ASSERT_TRUE(activate());
  run(250);
  robot_->clearReplies();
  Joints foreign = START;
  foreign[0] += 30.0;
  for (uint32_t k = 0; k < 5 && active_; ++k)
  {
    robot().inject(3 + k, foreign, foreign);
    std::this_thread::sleep_for(1300us);
    cycle();
  }
  run(500, nullptr, false);
  const double dev = maxDevJ1(robot_->replies(), START[0]);
  RecordProperty("max_dev_deg", std::to_string(dev));
  EXPECT_LT(dev, 1e-6) << "the robot was sent the foreign datagram's position";
  EXPECT_TRUE(active_);
}

// The same with the hardware inactive (read() answers EGM).
TEST_F(Robustness, ForeignDatagramIsIgnoredWhileInactive)
{
  startInjecting(START);
  robot_->setFollow(true, 100.0);
  robot_->start();
  init({ { "egm_max_step_scale", "1.0" }, { "egm_loss_grace_ms", "500" } }, VMAX);
  run(250);
  robot_->clearReplies();
  Joints foreign = START;
  foreign[0] += 30.0;
  for (uint32_t k = 0; k < 5; ++k)
  {
    robot().inject(3 + k, foreign, foreign);
    std::this_thread::sleep_for(1300us);
    cycle();
  }
  run(500);
  const double dev = maxDevJ1(robot_->replies(), START[0]);
  RecordProperty("max_dev_deg", std::to_string(dev));
  EXPECT_LT(dev, 1e-6) << "the robot was sent the foreign datagram's position";
}

// The robot pauses (shorter than the grace), so the foreign datagram is the
// newest message for sure; also with a high sequence number (a sender with a
// longer session). Active and unclaimed, and claimed and moving.
TEST_F(Robustness, ForeignDatagramIsIgnoredWhenItIsTheNewestMessage)
{
  for (const uint32_t foreign_seqno : { 3u, 5000000u })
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
      const auto before = robot_->replies();
      const double last_sent = before.back().position[0];
      robot_->clearReplies();
      Joints foreign = START;
      foreign[0] = last_sent + 30.0;
      robot().inject(foreign_seqno, foreign, foreign);
      run(10, controller);
      robot_->setSending(true);
      run(200, controller);
      const auto r = robot_->replies();
      ASSERT_GT(r.size(), 20u);
      // No reply jumps; unclaimed: no reply moves at all.
      const double step = maxStep(r);
      RecordProperty("max_step_deg_" + std::to_string(foreign_seqno) + (claimed ? "_claimed" : "_idle"),
                     std::to_string(step));
      // claimed: the catch-up of the pause, at most one step limit per reply
      EXPECT_LE(step, (claimed ? VMAX * 0.004 : 1e-9) / DEG + 1e-6)
          << "seqno " << foreign_seqno << (claimed ? " claimed" : " idle");
      if (!claimed)
      {
        EXPECT_LT(maxDevJ1(r, last_sent), 1e-6);
      }
      EXPECT_TRUE(active_) << "the foreign datagram was taken for the session";
      EXPECT_NEAR(state("joint_1") / DEG, robot_->position()[0], 1.0) << "the state is the foreign datagram's";
    }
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
// the controller rate (~500/s). read()/write() get the measured period. The
// reference speed seen by the robot stays within scale x max_velocity (15 %
// tolerance for the measurement over >= 40 ms).
TEST_F(Robustness, BacklogAfterAStallStaysWithinTheSpeedLimit)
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
    auto controller = [&] {
      const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      command("joint_1", q0 + 0.6 * VMAX * t);
    };
    last_cycle_ = std::chrono::steady_clock::now();
    measuredLoop(250, controller);
    robot_->clearReplies();
    std::this_thread::sleep_for(300ms);
    measuredLoop(400, controller);
    ASSERT_TRUE(active_);
    const double limit = std::stod(scale) * VMAX / DEG;
    const double rate = maxRate(robot_->replies(), 40.0);
    RecordProperty(std::string("rate_x_limit_") + scale, std::to_string(rate / limit));
    EXPECT_LE(rate, 1.15 * limit) << "scale " << scale;
  }
}

// The same while the controller brakes after the stall (a watchdog's braking
// goal back towards where the arm was): the reversal stays within the limit.
TEST_F(Robustness, BrakingGoalAfterAStallStaysWithinTheSpeedLimit)
{
  startInjecting(START);
  robot_->setFollow(true);
  robot_->start();
  init({ { "egm_max_step_scale", "1.0" }, { "egm_loss_grace_ms", "500" } }, VMAX);
  ASSERT_TRUE(activate());
  claim(true);
  const auto t0 = std::chrono::steady_clock::now();
  const double q0 = START[0] * DEG;
  bool braking = false;
  double brake_at = 0.0;
  auto controller = [&] {
    const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    command("joint_1", braking ? brake_at : q0 + 0.6 * VMAX * t);
  };
  last_cycle_ = std::chrono::steady_clock::now();
  measuredLoop(250, controller);
  robot_->clearReplies();
  std::this_thread::sleep_for(300ms);
  braking = true;  // stop where the arm was when the stall began
  brake_at = q0 + 0.6 * VMAX * 0.5;
  measuredLoop(400, controller);
  ASSERT_TRUE(active_);
  const double rate = maxRate(robot_->replies(), 40.0);
  RecordProperty("rate_x_limit", std::to_string(rate / (VMAX / DEG)));
  EXPECT_LE(rate, 1.15 * VMAX / DEG);
}

// A stall longer than the grace is a silence: the hardware deactivates
// instead of catching up.
TEST_F(Robustness, StallLongerThanTheGraceDeactivates)
{
  startInjecting(START);
  robot_->setFollow(true);
  robot_->start();
  init({ { "egm_max_step_scale", "1.0" }, { "egm_loss_grace_ms", "500" } }, VMAX);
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

// The robot's planned joints disagree with the measured position (all zero):
// the measured position is latched.
TEST_F(Robustness, ImplausiblePlannedPositionIsNotLatched)
{
  startInjecting(START);
  robot().setPlannedAndMeasured(Joints{}, START);
  robot_->start();
  init({ { "egm_max_step_scale", "1.0" } }, VMAX);
  ASSERT_TRUE(activate());
  robot_->clearReplies();
  run(100);
  const auto r = robot_->replies();
  ASSERT_FALSE(r.empty());
  EXPECT_LT(maxDeviation(r, START), 1e-6);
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
