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

// Idle hold: with no controller claiming the command interfaces the robot is
// sent one target: the last command it got, or latched once from its own
// reference when a session (re)starts; never a stale command, never a
// re-sampled (drifting) one, never a queued old state.

#include "hw_test_fixture.hpp"

using namespace abb_test;
using namespace std::chrono_literals;

namespace
{
const Joints START{ 10.0, 20.0, -30.0, 40.0, 30.0, -60.0 };  // deg
const Joints SAG{ 0.0, -0.4, 0.3, 0.0, -0.2, 0.0 };          // measured - reference

// Every reply equals the first one, bit for bit, with no speed reference.
void expectConstantHold(const std::vector<EgmReply>& r)
{
  ASSERT_FALSE(r.empty());
  for (const auto& x : r)
  {
    for (int i = 0; i < 6; ++i)
    {
      ASSERT_EQ(x.position[i], r.front().position[i]) << "hold target changed while idle";
      ASSERT_EQ(x.speed[i], 0.0);
    }
  }
}
}  // namespace

// Idle: the target is the robot's reference (not the sagging, noisy
// measurement), sampled once, and stays bit-identical - no creep, however long.
TEST_F(HwTest, IdleHoldIsTheReferenceAndBitIdentical)
{
  startRobot(START);
  robot_->setSag(SAG);
  robot_->setNoise(0.05);
  robot_->start();
  init();
  ASSERT_TRUE(activate());
  robot_->clearReplies();
  run(2500);  // 5 s idle
  const auto r = robot_->replies();
  ASSERT_GT(r.size(), 1000u);
  expectConstantHold(r);
  EXPECT_LT(maxDeviation(r, START), 1e-6) << "hold is not the robot's reference";
}

// A controller drives joint_1 faster than the arm follows, then is stopped
// mid-move (the JTC keeps its last position command, velocity 0): the robot
// keeps the last position it was sent - the reference never steps back
// towards the lagging arm - with no speed reference, bit-identical for 2 s of
// idle. A stray write while unclaimed is ignored.
TEST_F(HwTest, MidMoveReleaseKeepsTheLastCommandNeverReverses)
{
  startRobot(START);
  robot_->setFollow(true, 20.0);  // the arm follows at most 20 deg/s
  robot_->start();
  init();
  ASSERT_TRUE(activate());
  claim(true);
  double q = START[0] * DEG;
  run(500, [&] {
    q += 0.5 * 0.002;  // 0.5 rad/s (28.6 deg/s) on joint_1
    command("joint_1", q);
    command("joint_1", 0.5, "velocity");
  });
  ASSERT_GT(robot_->replies().back().speed[0], 1.0);
  const size_t n_before = robot_->replies().size();
  const double at_release = robot_->position()[0];
  ASSERT_GT(q / DEG - at_release, 3.0) << "the command should run ahead of the arm";
  claim(false);  // the JTC's on_deactivate keeps q, sets velocity 0
  run(250);
  const auto all = robot_->replies();
  double max_reverse = 0.0;
  for (size_t k = n_before; k < all.size(); ++k)
  {
    max_reverse = std::max(max_reverse, all[k - 1].position[0] - all[k].position[0]);
  }
  RecordProperty("max_reverse_deg", std::to_string(max_reverse));
  RecordProperty("run_on_deg", std::to_string(robot_->position()[0] - at_release));
  EXPECT_EQ(max_reverse, 0.0) << "the reference stepped back after the release";
  robot_->clearReplies();
  run(1000, [&] { command("joint_1", q + 1.0); });  // 2 s idle; a stray write, unclaimed
  const auto r = robot_->replies();
  ASSERT_GT(r.size(), 400u);
  expectConstantHold(r);
  // The controller's last command (written in the cycle before the release).
  EXPECT_NEAR(r.front().position[0], q / DEG, 1e-6);
  EXPECT_NEAR(robot_->position()[0], q / DEG, 1e-6) << "the arm did not come to rest at its last command";
}

// The release of one joint only: that joint keeps its last command, the
// others stay with the controller.
TEST_F(HwTest, PartialReleaseKeepsThatJointsLastCommand)
{
  startRobot(START);
  robot_->setFollow(true);
  robot_->start();
  init();
  ASSERT_TRUE(activate());
  claim(true);
  double q1 = START[0] * DEG;
  double q2 = START[1] * DEG;
  auto both = [&] {
    q1 += 0.5 * 0.002;
    q2 += 0.5 * 0.002;
    command("joint_1", q1);
    command("joint_2", q2);
  };
  run(250, both);
  ASSERT_EQ(hw_->perform_command_mode_switch({}, { "joint_1/position", "joint_1/velocity" }), return_type::OK);
  const double held = q1 / DEG;
  run(250, both);  // joint_1's writes are ignored now
  const auto r = robot_->replies();
  ASSERT_GT(r.size(), 100u);
  EXPECT_NEAR(r.back().position[0], held, 1e-6) << "the released joint did not keep its last command";
  EXPECT_NEAR(r.back().position[1], q2 / DEG, 0.5 * 0.006 / DEG) << "the claimed joint stopped following";
}

// A link gap, then the hardware deactivates on silence while the controller
// had kept advancing; the arm lags its command (20 deg/s vs 28.6 deg/s).
// When the link is back the robot must never get the catch-up that was
// written but not sent, and never a reference behind what it was already
// sent (the arm's position, ~4 deg behind here, would be).
TEST_F(HwTest, DeactivationAfterGapHoldsWhatWasSent)
{
  startRobot(START);
  robot_->setFollow(true, 20.0);
  robot_->start();
  init({ { "egm_loss_grace_ms", "100" } });
  ASSERT_TRUE(activate());
  claim(true);
  double q = START[0] * DEG;
  auto controller = [&] {
    q += 0.5 * 0.002;
    command("joint_1", q);
  };
  run(250, controller);
  const double before_gap = robot_->replies().back().position[0];
  ASSERT_GT(before_gap - robot_->position()[0], 3.0) << "the arm should lag its command";
  robot_->setSending(false);
  run(250, controller);  // 0.5 s gap: the controller runs ahead by ~14 deg
  ASSERT_FALSE(active_);
  robot_->clearReplies();
  robot_->setSending(true);
  run(250);
  const auto r = robot_->replies();
  ASSERT_GT(r.size(), 50u);
  // The first reply may still carry a write from the gap's first 10 ms:
  // abb_egm_rws_managers forwards writes until 5 reads saw no new message
  // (10 ms at 500 Hz), then drops them, so the hold cannot replace it in
  // abb_libegm before the next message. Bounded by 5 cycles of motion (the
  // per-packet step limit bounds it to one step). Everything after: the hold.
  EXPECT_NEAR(r.front().position[0], before_gap, 0.5);
  std::vector<EgmReply> rest(r.begin() + 1, r.end());
  expectConstantHold(rest);
  double lowest = 1e9;
  for (const auto& x : r)
  {
    lowest = std::min(lowest, x.position[0]);
  }
  RecordProperty("backward_step_deg", std::to_string(before_gap - lowest));
  EXPECT_GE(lowest, before_gap - 1e-6) << "the reference stepped back behind what the robot was already sent";
  EXPECT_LE(rest.front().position[0], r.front().position[0] + 1e-6)
      << "the robot got a command that was never sent before";
}

// A new EGM session (sequence number restart) while a controller claims the
// interfaces, the arm moved in between: the hardware deactivates and holds
// the new session's position, never the old session's last command. As on
// a virtual controller (RW 6.16), the old session ends with MCI_STOPPED
// messages and the new one starts with a few before MCI_RUNNING.
TEST_F(HwTest, RestartWhileClaimedHoldsTheNewSessionPosition)
{
  startRobot(START);
  robot_->setFollow(true);
  robot_->start();
  init();
  ASSERT_TRUE(activate());
  claim(true);
  double q = START[0] * DEG;
  auto controller = [&] {
    q += 0.5 * 0.002;
    command("joint_1", q);
  };
  run(250, controller);
  robot_->setFollow(false);
  const Joints moved{ -5.0, 10.0, -20.0, 30.0, 45.0, -50.0 };
  robot_->setStates(true, false, true);  // the old session's stop tail
  run(25, controller);
  ASSERT_FALSE(active_);
  robot_->setPosition(moved);  // e.g. RAPID moved the arm between sessions
  robot_->newSession();
  run(10);  // the new session's first messages: MCI_STOPPED
  robot_->setStates(true, true, true);
  run(10);  // inactive: read() answers EGM
  robot_->clearReplies();
  run(500);
  const auto r = robot_->replies();
  ASSERT_GT(r.size(), 100u);
  expectConstantHold(r);
  EXPECT_LT(maxDeviation(r, moved), 1e-6) << "held the old session's command";
}

// The resume snap: a controller drove the arm, the session stopped (RAPID
// stop -> the hardware deactivates), the arm was moved by RAPID, RAPID
// resumes the same session. The robot must get its new position as the
// target, never the old command.
TEST_F(HwTest, NoStaleTargetAfterResumeWhileInactive)
{
  startRobot(START);
  robot_->setFollow(true);
  robot_->start();
  init();
  ASSERT_TRUE(activate());
  claim(true);
  double q = START[0] * DEG;
  run(500, [&] {
    q = std::min(q + 0.5 * 0.002, (START[0] + 20.0) * DEG);
    command("joint_1", q);
  });
  robot_->setStates(true, true, false);  // RAPID stops
  run(500);
  ASSERT_FALSE(active_);
  const Joints moved{ -5.0, 10.0, -20.0, 30.0, 45.0, -50.0 };
  robot_->setPosition(moved);  // RAPID moved the arm
  run(250);
  robot_->setStates(true, true, true);  // RAPID resumes the session
  robot_->clearReplies();
  run(500);  // the hardware stays inactive; only read() runs
  const auto r = robot_->replies();
  ASSERT_GT(r.size(), 100u);
  EXPECT_LT(maxDeviation(r, moved), 1e-6) << "the robot was sent an old target";
  const auto p = robot_->position();
  for (int i = 0; i < 6; ++i)
  {
    EXPECT_NEAR(p[i], moved[i], 1e-6);
  }
}

// Nothing answered EGM for a while (e.g. between start-up and activation):
// activation seeds from the newest message, not from a queue of old ones.
TEST_F(HwTest, ActivationAfterUnansweredPeriodUsesNewestState)
{
  startRobot(START);
  robot_->start();
  init();
  Joints p = START;
  for (int k = 0; k < 100; ++k)  // 1 s, joint_1 moves at 10 deg/s, unanswered
  {
    p[0] += 0.1;
    robot_->setPosition(p);
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_TRUE(activate());
  EXPECT_NEAR(state("joint_1") / DEG, robot_->position()[0], 0.2);
  robot_->clearReplies();
  run(100);
  EXPECT_EQ(maxStep(robot_->replies()), 0.0);
  EXPECT_LT(maxDeviation(robot_->replies(), robot_->reference()), 1e-6);
}

// Silence only (no robot-reported change seen), the hardware deactivates
// after the grace; the arm is moved while silent and the SAME session
// resumes (the sequence number continues) while nothing claims: the robot
// must get its new position, not the hold from before the silence.
TEST_F(HwTest, SilenceThenSameSessionResumesHoldsTheNewPosition)
{
  startRobot(START);
  robot_->setFollow(true);
  robot_->start();
  init({ { "egm_loss_grace_ms", "100" } });
  ASSERT_TRUE(activate());
  claim(true);
  double q = START[0] * DEG;
  run(250, [&] {
    q += 0.5 * 0.002;
    command("joint_1", q);
  });
  robot_->setFollow(false);
  robot_->setSending(false);
  run(150);  // 300 ms silence > 100 ms grace
  ASSERT_FALSE(active_);
  const Joints moved{ -5.0, 10.0, -20.0, 30.0, 45.0, -50.0 };
  robot_->setPosition(moved);
  robot_->clearReplies();
  robot_->setSending(true);
  run(500);
  const auto r = robot_->replies();
  ASSERT_GT(r.size(), 100u);
  // The first reply is abb_libegm's last output from before the silence (a
  // write forwarded in its first 10 ms, see DeactivationAfterGapHoldsWhatWasSent);
  // the hold cannot replace it before the next message.
  std::vector<EgmReply> rest(r.begin() + 1, r.end());
  expectConstantHold(rest);
  RecordProperty("max_dev_deg", std::to_string(maxDeviation(rest, moved)));
  EXPECT_LT(maxDeviation(rest, moved), 1e-6) << "resumed with the target from before the silence";
}
