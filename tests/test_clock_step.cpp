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
//
// No test relies on a sleep to place a clock step inside a wait. The waiting thread steps the clock itself,
// between the times it reads it, so the outcome does not depend on how the threads are scheduled.

#include <gtest/gtest.h>

#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <functional>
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

// A thread that sets g_thread_steps_clock moves the system clock by g_step_per_read_s each time it reads a
// clock, so there is a clock step between any two of its reads. g_stepped_reads counts those reads.
thread_local bool g_thread_steps_clock = false;
std::atomic<time_t> g_step_per_read_s{ 0 };
std::atomic<int> g_stepped_reads{ 0 };

void stepSystemClock(const std::chrono::seconds step)
{
  g_system_clock_offset_s += static_cast<time_t>(step.count());
}

// Poll until the condition holds. Returns false if it doesn't within the limit. Unlike waitFor(), this has to
// work while the system clock is being stepped, with or without the fix.
bool waitUntil(const std::function<bool()>& condition, const std::chrono::milliseconds limit)
{
  const auto deadline = std::chrono::steady_clock::now() + limit;
  while (!condition())
  {
    if (std::chrono::steady_clock::now() >= deadline)
    {
      return false;
    }
    std::this_thread::sleep_for(1ms);
  }
  return true;
}
}  // namespace

extern "C" int clock_gettime(clockid_t clock_id, struct timespec* tp) noexcept
{
  if (g_thread_steps_clock)
  {
    g_system_clock_offset_s += g_step_per_read_s;
    ++g_stepped_reads;
  }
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
    resetSystemClock();
  }

  static void resetSystemClock()
  {
    g_step_per_read_s = 0;
    g_stepped_reads = 0;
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
    server_->setScriptCallback([this](const std::string&) { script_received_ = true; });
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

  // Run sendScriptBlocking() in a separate thread, so that the test body can play the robot's part. That thread
  // moves the system clock by clock_step each time it reads a clock.
  std::future<void> sendScript(const std::chrono::milliseconds start_timeout, const std::chrono::seconds clock_step)
  {
    g_step_per_read_s = static_cast<time_t>(clock_step.count());
    return std::async(std::launch::async, [this, start_timeout]() {
      g_thread_steps_clock = true;
      try
      {
        client_->sendScriptBlocking("def foo():\n  textmsg(\"hello\")\nend\n", "foo", start_timeout);
      }
      catch (...)
      {
        script_returned_ = true;
        throw;
      }
      script_returned_ = true;
    });
  }

  // Wait until sendScriptBlocking() has read a clock that many times, with a clock step before each read. Returns
  // false if it returned or threw before that.
  bool waitForClockReads(const int reads)
  {
    waitUntil([this, reads]() { return g_stepped_reads >= reads || script_returned_; }, 5s);
    return g_stepped_reads >= reads;
  }

  // Wait until the script arrived at the robot.
  void waitForScript()
  {
    waitUntil([this]() { return script_received_ || script_returned_; }, 5s);
    ASSERT_TRUE(script_received_);
  }

  // Whether sendScriptBlocking() returns or throws within the limit. Afterwards the clock stands still again, at
  // the real time. That ends a wait that follows the stepped clock, so the test fails instead of hanging.
  bool returnsWithin(const std::chrono::milliseconds limit)
  {
    const bool returned = waitUntil([this]() { return script_returned_.load(); }, limit);
    resetSystemClock();
    return returned;
  }

  // The server's thread writes script_received_, so it is declared before the server and outlives it.
  std::atomic<bool> script_received_{ false };
  std::atomic<bool> script_returned_{ false };
  std::unique_ptr<FakePrimaryServer> server_;
  comm::INotifier notifier_;
  std::unique_ptr<primary_interface::PrimaryClient> client_;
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
  auto script = sendScript(30s, 1min);
  // By its third clock read it has found the mode unknown and compared two times. Before the fix, it gave up here.
  EXPECT_TRUE(waitForClockReads(3));
  server_->sendRobotModeData(RobotMode::RUNNING);
  ASSERT_NO_FATAL_FAILURE(waitForScript());
  server_->sendKeyMessage("PROGRAM_XXX_STARTED", "foo");
  server_->sendKeyMessage("PROGRAM_XXX_STOPPED", "foo");
  EXPECT_NO_THROW(script.get());
}

TEST_F(PrimaryClientClockStepTest, script_start_does_not_time_out_early_on_forward_step)
{
  sendRunningMode();
  auto script = sendScript(30s, 1min);
  ASSERT_NO_FATAL_FAILURE(waitForScript());
  // Three clock reads come before the wait for the start, the rest are that wait checking its timeout. Before the
  // fix, sendScriptBlocking() reported the script as not started here ...
  EXPECT_TRUE(waitForClockReads(10));
  // ... although the robot did start it.
  server_->sendKeyMessage("PROGRAM_XXX_STARTED", "foo");
  server_->sendKeyMessage("PROGRAM_XXX_STOPPED", "foo");
  EXPECT_NO_THROW(script.get());
}

TEST_F(PrimaryClientClockStepTest, script_start_does_not_time_out_late_on_backward_step)
{
  sendRunningMode();
  auto script = sendScript(500ms, -5s);
  EXPECT_TRUE(returnsWithin(3s));
  EXPECT_THROW(script.get(), TimeoutException);
}

TEST_F(PrimaryClientClockStepTest, finished_script_is_not_reported_late_on_backward_step)
{
  sendRunningMode();
  auto script = sendScript(30s, -5s);
  ASSERT_NO_FATAL_FAILURE(waitForScript());
  server_->sendKeyMessage("PROGRAM_XXX_STARTED", "foo");
  server_->sendKeyMessage("PROGRAM_XXX_STOPPED", "foo");
  // The clock steps back all through the 100 ms in which remaining error messages are collected.
  EXPECT_TRUE(returnsWithin(3s));
  EXPECT_NO_THROW(script.get());
}
