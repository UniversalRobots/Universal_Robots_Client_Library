// -- BEGIN LICENSE BLOCK ----------------------------------------------
// Copyright 2026 Universal Robots A/S
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the {copyright_holder} nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
// -- END LICENSE BLOCK ------------------------------------------------

// Regression tests for the timeouts of waitFor() and PrimaryClient::sendScriptBlocking().
//
// They used to subtract std::chrono::system_clock times, which jump when NTP, a user or a resumed VM sets the
// clock: a forward jump ended a timeout early, a backward jump stretched it.
//
// Changing the real clock needs root and would disturb everything else on the machine, so this executable
// provides its own clock_gettime(). It adds an offset to CLOCK_REALTIME (system_clock) and leaves every
// other clock (steady_clock) alone. That works by symbol interposition, hence Linux only. The tests live in
// their own executable so that no other test runs with it.

#include <gtest/gtest.h>

#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <thread>

#include <ur_client_library/exceptions.h>
#include <ur_client_library/helpers.h>
#include <ur_client_library/primary/primary_client.h>

#include "fake_primary_server.h"

using namespace urcl;
using namespace std::chrono_literals;

namespace
{
std::atomic<time_t> g_system_clock_offset_s{ 0 };

void stepSystemClock(const std::chrono::seconds step)
{
  g_system_clock_offset_s += static_cast<time_t>(step.count());
}
}  // namespace

extern "C" int clock_gettime(clockid_t clock_id, struct timespec* tp) noexcept
{
  const int ret = static_cast<int>(syscall(SYS_clock_gettime, clock_id, tp));
  if (ret == 0 && clock_id == CLOCK_REALTIME)
  {
    tp->tv_sec += g_system_clock_offset_s;
  }
  return ret;
}

class ClockStepTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    // Make sure that stepping the clock has an effect on the library's side of things. Otherwise, the tests
    // below would pass without testing anything.
    const auto system_start = std::chrono::system_clock::now();
    const auto steady_start = std::chrono::steady_clock::now();
    stepSystemClock(1h);
    ASSERT_GT(std::chrono::system_clock::now() - system_start, 59min);
    ASSERT_LT(std::chrono::steady_clock::now() - steady_start, 1min);
    stepSystemClock(-1h);
  }

  void TearDown() override
  {
    g_system_clock_offset_s = 0;
  }
};

class PrimaryClientClockStepTest : public ClockStepTest
{
protected:
  void SetUp() override
  {
    ClockStepTest::SetUp();
    server_ = std::make_unique<FakePrimaryServer>(0);
    server_->setScriptCallback([this](const std::string&) {
      if (!script_received_.exchange(true))
      {
        script_received_promise_.set_value();
      }
    });
    client_ = std::make_unique<primary_interface::PrimaryClient>("127.0.0.1", notifier_, server_->getPort());
    client_->start();
    ASSERT_TRUE(server_->waitForClient());
  }

  void TearDown() override
  {
    ClockStepTest::TearDown();
    if (client_ == nullptr || server_->getClientCount() == 0)
    {
      return;
    }
    // The client's package queue hands the kernel an absolute system_clock deadline. The kernel doesn't know about
    // the offset used here, so a wait that began while the offset was positive would last that much longer, and
    // stopping the client along with it. A message that gets consumed ends such a wait.
    server_->sendRobotModeData(RobotMode::IDLE);
    EXPECT_NO_THROW(waitFor([this]() { return client_->getRobotMode() == RobotMode::IDLE; }, 5s, 10ms));
  }

  void sendRunningMode()
  {
    server_->sendRobotModeData(RobotMode::RUNNING);
    waitFor([this]() { return client_->getRobotMode() == RobotMode::RUNNING; }, 5s, 10ms);
  }

  // Run sendScriptBlocking() in a separate thread, so that the test body can play the robot's part.
  std::future<void> sendScript(const std::chrono::milliseconds start_timeout)
  {
    return std::async(std::launch::async, [this, start_timeout]() {
      client_->sendScriptBlocking("def foo():\n  textmsg(\"hello\")\nend\n", "foo", start_timeout);
    });
  }

  // Wait until the script arrived at the robot and give sendScriptBlocking() time to enter its waiting loop.
  void waitForScript()
  {
    ASSERT_EQ(script_received_promise_.get_future().wait_for(5s), std::future_status::ready);
    std::this_thread::sleep_for(100ms);
  }

  std::unique_ptr<FakePrimaryServer> server_;
  comm::INotifier notifier_;
  std::unique_ptr<primary_interface::PrimaryClient> client_;
  std::atomic<bool> script_received_{ false };
  std::promise<void> script_received_promise_;
};

TEST_F(ClockStepTest, wait_for_does_not_time_out_early_on_forward_step)
{
  int num_calls = 0;
  EXPECT_NO_THROW(waitFor(
      [&num_calls]() {
        if (num_calls == 0)
        {
          stepSystemClock(1h);
        }
        return ++num_calls == 3;
      },
      30s, 10ms));
}

TEST_F(ClockStepTest, wait_for_does_not_time_out_late_on_backward_step)
{
  bool stepped = false;
  const auto start = std::chrono::steady_clock::now();
  EXPECT_THROW(waitFor(
                   [&stepped]() {
                     if (!stepped)
                     {
                       stepSystemClock(-5s);
                       stepped = true;
                     }
                     return false;
                   },
                   100ms, 10ms),
               TimeoutException);
  EXPECT_LT(std::chrono::steady_clock::now() - start, 3s);
}

TEST_F(PrimaryClientClockStepTest, robot_mode_wait_does_not_time_out_early_on_forward_step)
{
  // The robot mode is unknown at first, sendScriptBlocking() waits up to 1 s for it.
  auto script = sendScript(30s);
  std::this_thread::sleep_for(150ms);
  stepSystemClock(1min);
  std::this_thread::sleep_for(250ms);
  server_->sendRobotModeData(RobotMode::RUNNING);
  ASSERT_NO_FATAL_FAILURE(waitForScript());
  server_->sendKeyMessage("PROGRAM_XXX_STARTED", "foo");
  server_->sendKeyMessage("PROGRAM_XXX_STOPPED", "foo");
  EXPECT_NO_THROW(script.get());
}

TEST_F(PrimaryClientClockStepTest, script_start_does_not_time_out_early_on_forward_step)
{
  sendRunningMode();
  auto script = sendScript(30s);
  ASSERT_NO_FATAL_FAILURE(waitForScript());
  stepSystemClock(1min);
  // Before the fix, sendScriptBlocking() reported the script as not started here ...
  std::this_thread::sleep_for(100ms);
  // ... although the robot did start it.
  server_->sendKeyMessage("PROGRAM_XXX_STARTED", "foo");
  server_->sendKeyMessage("PROGRAM_XXX_STOPPED", "foo");
  EXPECT_NO_THROW(script.get());
}

TEST_F(PrimaryClientClockStepTest, script_start_does_not_time_out_late_on_backward_step)
{
  sendRunningMode();
  const auto start = std::chrono::steady_clock::now();
  auto script = sendScript(500ms);
  ASSERT_NO_FATAL_FAILURE(waitForScript());
  stepSystemClock(-5s);
  EXPECT_THROW(script.get(), TimeoutException);
  EXPECT_LT(std::chrono::steady_clock::now() - start, 3s);
}

TEST_F(PrimaryClientClockStepTest, finished_script_is_not_reported_late_on_backward_step)
{
  sendRunningMode();
  auto script = sendScript(30s);
  ASSERT_NO_FATAL_FAILURE(waitForScript());
  server_->sendKeyMessage("PROGRAM_XXX_STARTED", "foo");
  server_->sendKeyMessage("PROGRAM_XXX_STOPPED", "foo");
  // Step into the 100 ms during which remaining error messages are collected.
  std::this_thread::sleep_for(50ms);
  const auto start = std::chrono::steady_clock::now();
  stepSystemClock(-5s);
  EXPECT_NO_THROW(script.get());
  EXPECT_LT(std::chrono::steady_clock::now() - start, 3s);
}
