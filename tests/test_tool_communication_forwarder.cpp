// this is for emacs file handling -*- mode: c++; indent-tabs-mode: nil -*-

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
//    * Neither the name of the copyright holder nor the names of its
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

#include <gtest/gtest.h>

#include <fcntl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "tool_communication_forwarder_test_utils.h"
#include "ur_client_library/ur/tool_communication_forwarder.h"

using urcl::ToolCommForwarder;
using namespace std::chrono_literals;
using namespace tool_comm_test;

TEST_F(ToolCommForwarderTest, CreatesAndRemovesDeviceLink)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  ASSERT_TRUE(isSymlink(device_));
  EXPECT_EQ(readLink(device_), forwarder.slaveName());
  forwarder.stop();
  EXPECT_FALSE(isSymlink(device_));
  // No temporary entries are left behind.
  EXPECT_EQ(dirEntries(), std::vector<std::string>{ "ttyUR.lock" });
}

TEST_F(ToolCommForwarderTest, KeepsFileThatReplacedTheDeviceLink)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  ASSERT_EQ(::unlink(device_.c_str()), 0);
  std::ofstream(device_) << "do not touch";
  forwarder.stop();

  std::string content;
  std::getline(std::ifstream(device_), content);
  EXPECT_EQ(content, "do not touch");
  EXPECT_EQ(dirEntries(), (std::vector<std::string>{ "ttyUR", "ttyUR.lock" }));
}

TEST_F(ToolCommForwarderTest, RefusesToReplaceRegularFile)
{
  std::ofstream(device_) << "do not touch";
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  EXPECT_THROW(forwarder.start(), std::runtime_error);
  std::string content;
  std::getline(std::ifstream(device_), content);
  EXPECT_EQ(content, "do not touch");
}

TEST_F(ToolCommForwarderTest, ReplacesStaleLink)
{
  ASSERT_EQ(::symlink("/dev/pts/does_not_exist", device_.c_str()), 0);
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  EXPECT_EQ(readLink(device_), forwarder.slaveName());
}

TEST_F(ToolCommForwarderTest, KeepsExistingFileAtTemporaryName)
{
  // Replacing a stale link goes through a temporary link next to the device. An unrelated file at
  // that temporary name must neither be removed nor replaced.
  ASSERT_EQ(::symlink("/dev/pts/does_not_exist", device_.c_str()), 0);
  const std::string unrelated = device_ + ".tmp." + std::to_string(::getpid()) + ".0";
  std::ofstream(unrelated) << "do not touch";

  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  EXPECT_EQ(readLink(device_), forwarder.slaveName());
  // Removing the link on stop also moves it to a temporary name first.
  forwarder.stop();
  EXPECT_FALSE(isSymlink(device_));
  std::string content;
  std::getline(std::ifstream(unrelated), content);
  EXPECT_EQ(content, "do not touch");
  ::unlink(unrelated.c_str());
}

TEST_F(ToolCommForwarderTest, RefusesNonRegularLockFile)
{
  // Opening a FIFO for reading blocks until a writer appears, so this must fail right away instead.
  ASSERT_EQ(::mkfifo((device_ + ".lock").c_str(), 0600), 0);
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  EXPECT_THROW(forwarder.start(), std::runtime_error);
  EXPECT_FALSE(isSymlink(device_));
}

TEST_F(ToolCommForwarderTest, SecondRelayOnSameDeviceFails)
{
  FakeUrcap urcap;
  ToolCommForwarder first("127.0.0.1", urcap.port(), device_);
  first.start();
  {
    ToolCommForwarder second("127.0.0.1", urcap.port(), device_);
    EXPECT_THROW(second.start(), std::runtime_error);
  }
  // The failed relay must neither have replaced nor removed the link of the running one.
  EXPECT_EQ(readLink(device_), first.slaveName());
  first.stop();
  EXPECT_FALSE(isSymlink(device_));

  // Once the first relay stopped, the device can be used again.
  ToolCommForwarder third("127.0.0.1", urcap.port(), device_);
  EXPECT_NO_THROW(third.start());
}

TEST_F(ToolCommForwarderTest, UnresolvableAddressFailsStart)
{
  ToolCommForwarder forwarder("host.invalid", 54321, device_);
  EXPECT_THROW(forwarder.start(), std::runtime_error);
  EXPECT_FALSE(isSymlink(device_));
}

TEST_F(ToolCommForwarderTest, RelaysInBothDirections)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  ASSERT_TRUE(urcap.accept(5s));
  ASSERT_TRUE(forwarder.waitForConnection(5s));

  const int dev = openDevice();
  ASSERT_GE(dev, 0);
  ASSERT_EQ(::write(dev, "ping", 4), 4);
  EXPECT_EQ(readFor(urcap.client(), 4, 2s), "ping");
  ASSERT_EQ(::write(urcap.client(), "pong", 4), 4);
  EXPECT_EQ(readFor(dev, 4, 2s), "pong");

  // Clients may close and reopen the device without tearing down the relay.
  ::close(dev);
  const int dev2 = openDevice();
  ASSERT_GE(dev2, 0);
  ASSERT_EQ(::write(dev2, "again", 5), 5);
  EXPECT_EQ(readFor(urcap.client(), 5, 2s), "again");
  ::close(dev2);
}

TEST_F(ToolCommForwarderTest, ReconnectsAfterConnectionLoss)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  ASSERT_TRUE(urcap.accept(5s));
  ASSERT_TRUE(forwarder.waitForConnection(5s));

  const int dev = openDevice();
  ASSERT_GE(dev, 0);
  ASSERT_EQ(::write(dev, "ping", 4), 4);
  EXPECT_EQ(readFor(urcap.client(), 4, 2s), "ping");
  ASSERT_EQ(::write(urcap.client(), "pong", 4), 4);
  EXPECT_EQ(readFor(dev, 4, 2s), "pong");

  urcap.dropClient();
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (forwarder.isConnected() && std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_FALSE(forwarder.isConnected());
  // Written while disconnected, so it must not reach the robot after reconnecting.
  ASSERT_EQ(::write(dev, "stale", 5), 5);

  // The client keeps using the device it opened before the connection was lost.
  ASSERT_TRUE(urcap.accept(10s));
  ASSERT_TRUE(forwarder.waitForConnection(5s));
  ASSERT_EQ(::write(dev, "fresh", 5), 5);
  EXPECT_EQ(readFor(urcap.client(), 5, 2s), "fresh");
  EXPECT_EQ(readFor(urcap.client(), 1, 200ms), "");
  ASSERT_EQ(::write(urcap.client(), "reply", 5), 5);
  EXPECT_EQ(readFor(dev, 5, 2s), "reply");
  ::close(dev);
}

TEST_F(ToolCommForwarderTest, DiscardsDataWrittenWhileDisconnected)
{
  // Bound but not yet listening, so the relay's connection attempts are refused.
  FakeUrcap urcap(false);
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();

  const int dev = openDevice();
  ASSERT_GE(dev, 0);
  // More than one relay buffer, written right before the robot becomes reachable.
  const std::string stale(3 * 4096 + 123, 'x');
  size_t written = 0;
  while (written < stale.size())
  {
    const ssize_t w = ::write(dev, stale.data() + written, stale.size() - written);
    if (w <= 0)
    {
      break;
    }
    written += static_cast<size_t>(w);
  }
  urcap.listen();
  ASSERT_TRUE(urcap.accept(10s));
  ASSERT_TRUE(forwarder.waitForConnection(5s));

  ASSERT_EQ(::write(dev, "fresh", 5), 5);
  // Only the data written after the connection was established reaches the robot.
  EXPECT_EQ(readFor(urcap.client(), 5, 2s), "fresh");
  EXPECT_EQ(readFor(urcap.client(), 1, 200ms), "");
  ::close(dev);
}

TEST_F(ToolCommForwarderTest, DetectsCloseWhileDeviceIsNotRead)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  ASSERT_TRUE(urcap.accept(5s));
  ASSERT_TRUE(forwarder.waitForConnection(5s));

  // Nobody reads the device, so the relay stops reading from the robot once the PTY is full. The
  // amount fits into the socket buffers, so the close is sent right away and not queued behind data.
  const std::string data(64 * 1024, 'x');
  size_t written = 0;
  while (written < data.size())
  {
    const ssize_t w = ::write(urcap.client(), data.data() + written, data.size() - written);
    ASSERT_GT(w, 0);
    written += static_cast<size_t>(w);
  }
  std::this_thread::sleep_for(200ms);
  ASSERT_TRUE(forwarder.isConnected());

  urcap.close();
  const auto close_deadline = std::chrono::steady_clock::now() + 5s;
  while (forwarder.isConnected() && std::chrono::steady_clock::now() < close_deadline)
  {
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_FALSE(forwarder.isConnected());

  // Everything the robot sent before closing the connection is still delivered.
  const int dev = openDevice();
  ASSERT_GE(dev, 0);
  EXPECT_EQ(readFor(dev, data.size(), 5s).size(), data.size());
  ::close(dev);
}

TEST_F(ToolCommForwarderTest, DeliversDataIfClientWritesWhileRobotCloses)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  ASSERT_TRUE(urcap.accept(5s));
  ASSERT_TRUE(forwarder.waitForConnection(5s));

  const std::string data(64 * 1024, 'x');
  size_t written = 0;
  while (written < data.size())
  {
    const ssize_t w = ::write(urcap.client(), data.data() + written, data.size() - written);
    ASSERT_GT(w, 0);
    written += static_cast<size_t>(w);
  }
  std::this_thread::sleep_for(200ms);

  // A command written while the robot closes the connection must not be sent to the closed
  // connection, as the resulting reset would drop the data that is still to be delivered.
  const int dev = openDevice();
  ASSERT_GE(dev, 0);
  urcap.close();
  ASSERT_EQ(::write(dev, "cmd", 3), 3);

  EXPECT_EQ(readFor(dev, data.size(), 5s).size(), data.size());
  ::close(dev);
}

TEST_F(ToolCommForwarderTest, ReconnectsIfDataAfterCloseIsNotRead)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  ASSERT_TRUE(urcap.accept(5s));
  ASSERT_TRUE(forwarder.waitForConnection(5s));

  const std::string data(64 * 1024, 'x');
  size_t written = 0;
  while (written < data.size())
  {
    const ssize_t w = ::write(urcap.client(), data.data() + written, data.size() - written);
    ASSERT_GT(w, 0);
    written += static_cast<size_t>(w);
  }
  std::this_thread::sleep_for(200ms);

  // Nobody reads the remaining data from the device, so the relay gives up delivering it and
  // reconnects after a while.
  urcap.dropClient();
  ASSERT_TRUE(urcap.accept(10s));
  EXPECT_TRUE(forwarder.waitForConnection(5s));
}

TEST_F(ToolCommForwarderTest, ConnectsViaHostname)
{
  // The fake URCap only listens on 127.0.0.1. If "localhost" also resolves to ::1 (and that comes
  // first), the relay has to fall back to the next address instead of retrying the first one forever.
  FakeUrcap urcap;
  ToolCommForwarder forwarder("localhost", urcap.port(), device_);
  forwarder.start();
  ASSERT_TRUE(urcap.accept(5s));
  EXPECT_TRUE(forwarder.waitForConnection(5s));
}

TEST_F(ToolCommForwarderTest, HasNoDeviceBeforeStart)
{
  ToolCommForwarder forwarder("127.0.0.1", 54321, device_);
  EXPECT_EQ(forwarder.slaveName(), "");
  EXPECT_FALSE(forwarder.isConnected());
  EXPECT_FALSE(forwarder.waitForConnection(10ms));
  EXPECT_FALSE(isSymlink(device_));
  // Stopping a relay that never started does nothing.
  EXPECT_NO_THROW(forwarder.stop());
}

TEST_F(ToolCommForwarderTest, StartAndStopAreIdempotent)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  const std::string slave_name = forwarder.slaveName();
  forwarder.start();
  EXPECT_EQ(forwarder.slaveName(), slave_name);
  EXPECT_EQ(readLink(device_), slave_name);

  forwarder.stop();
  EXPECT_NO_THROW(forwarder.stop());
  EXPECT_FALSE(isSymlink(device_));
  EXPECT_FALSE(forwarder.isConnected());
}

TEST_F(ToolCommForwarderTest, CanBeRestartedAfterStop)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  ASSERT_TRUE(urcap.accept(5s));
  ASSERT_TRUE(forwarder.waitForConnection(5s));
  forwarder.stop();
  urcap.dropClient();

  forwarder.start();
  EXPECT_EQ(readLink(device_), forwarder.slaveName());
  ASSERT_TRUE(urcap.accept(5s));
  ASSERT_TRUE(forwarder.waitForConnection(5s));
  const int dev = openDevice();
  ASSERT_GE(dev, 0);
  ASSERT_EQ(::write(dev, "again", 5), 5);
  EXPECT_EQ(readFor(urcap.client(), 5, 2s), "again");
  ::close(dev);
}

TEST_F(ToolCommForwarderTest, DestructorRemovesDeviceLink)
{
  FakeUrcap urcap;
  {
    ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
    forwarder.start();
    ASSERT_TRUE(urcap.accept(5s));
    ASSERT_TRUE(forwarder.waitForConnection(5s));
  }
  EXPECT_FALSE(isSymlink(device_));
}

TEST_F(ToolCommForwarderTest, FailsIfParentDirectoryDoesNotExist)
{
  const std::string device = dir_ + "/missing/ttyUR";
  ToolCommForwarder forwarder("127.0.0.1", 54321, device);
  try
  {
    forwarder.start();
    FAIL() << "start() did not throw";
  }
  catch (const std::runtime_error& e)
  {
    EXPECT_NE(std::string(e.what()).find("does the parent directory exist"), std::string::npos) << e.what();
  }
  EXPECT_EQ(forwarder.slaveName(), "");
}

TEST_F(ToolCommForwarderTest, FailsIfLockFileCannotBeOpened)
{
  if (runsAsRoot())
  {
    GTEST_SKIP() << "File permissions do not apply to root";
  }
  std::ofstream(device_ + ".lock").close();
  ASSERT_EQ(::chmod((device_ + ".lock").c_str(), 0), 0);
  ToolCommForwarder forwarder("127.0.0.1", 54321, device_);
  EXPECT_THROW(forwarder.start(), std::runtime_error);
  EXPECT_FALSE(isSymlink(device_));
}

TEST_F(ToolCommForwarderTest, WarnsWhenReplacingLinkToExistingPty)
{
  // A link to a PTY that still exists may belong to another relay that does not use the lock.
  const int other_pty = ::posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC);
  ASSERT_GE(other_pty, 0);
  std::array<char, 128> other_name{};
  ASSERT_EQ(::ptsname_r(other_pty, other_name.data(), other_name.size()), 0);
  ASSERT_EQ(::symlink(other_name.data(), device_.c_str()), 0);

  LogCapture logs;
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  EXPECT_EQ(readLink(device_), forwarder.slaveName());
  EXPECT_TRUE(logs.waitFor("still points to an existing PTY"));
  forwarder.stop();
  ::close(other_pty);
}

TEST_F(ToolCommForwarderTest, FailsIfAllTemporaryNamesAreInUse)
{
  ASSERT_EQ(::symlink("/dev/pts/does_not_exist", device_.c_str()), 0);
  occupyTemporaryNames();
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  try
  {
    forwarder.start();
    FAIL() << "start() did not throw";
  }
  catch (const std::runtime_error& e)
  {
    EXPECT_NE(std::string(e.what()).find("all names are in use"), std::string::npos) << e.what();
  }
  // Neither the stale link nor the entries at the temporary names were touched.
  EXPECT_EQ(readLink(device_), "/dev/pts/does_not_exist");
  std::string content;
  std::getline(std::ifstream(temporaryName(0)), content);
  EXPECT_EQ(content, "do not touch");
}

TEST_F(ToolCommForwarderTest, KeepsLinkIfAllTemporaryNamesAreInUseOnStop)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  occupyTemporaryNames();
  LogCapture logs;
  forwarder.stop();
  EXPECT_TRUE(logs.waitFor("all temporary names are in use"));
  // Without a free temporary name, the link cannot be checked and removed atomically, so it stays.
  EXPECT_TRUE(isSymlink(device_));
}

TEST_F(ToolCommForwarderTest, KeepsLinkIfDirectoryIsNotWritableOnStop)
{
  if (runsAsRoot())
  {
    GTEST_SKIP() << "File permissions do not apply to root";
  }
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  ASSERT_EQ(::chmod(dir_.c_str(), 0500), 0);
  LogCapture logs;
  forwarder.stop();
  EXPECT_TRUE(logs.waitFor("Could not remove the link"));
  EXPECT_TRUE(isSymlink(device_));
}

TEST_F(ToolCommForwarderTest, StopsPromptlyWhileConnectionIsRefused)
{
  // Bound but not listening, so connection attempts are refused and retried after a pause.
  FakeUrcap urcap(false);
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  std::this_thread::sleep_for(300ms);
  const auto start = std::chrono::steady_clock::now();
  forwarder.stop();
  EXPECT_LT(std::chrono::steady_clock::now() - start, 1s);
  EXPECT_FALSE(isSymlink(device_));
}

TEST_F(ToolCommForwarderTest, StopsPromptlyWhileConnectAttemptHangs)
{
  // A listener whose accept queue is full drops further connection requests, so a connection attempt
  // hangs until its timeout, like with a robot that is switched off.
  FakeUrcap urcap(false);
  urcap.listen();
  std::vector<int> fillers;
  bool queue_full = false;
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = htons(urcap.port());
  for (int i = 0; i < 8 && !queue_full; ++i)
  {
    const int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    ASSERT_GE(fd, 0);
    fillers.push_back(fd);
    if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 && errno == EINPROGRESS)
    {
      pollfd pfd{ fd, POLLOUT, 0 };
      queue_full = ::poll(&pfd, 1, 200) == 0;
    }
  }
  if (!queue_full)
  {
    for (const int fd : fillers)
    {
      ::close(fd);
    }
    GTEST_SKIP() << "Could not fill the accept queue";
  }

  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  std::this_thread::sleep_for(300ms);
  const auto start = std::chrono::steady_clock::now();
  forwarder.stop();
  EXPECT_LT(std::chrono::steady_clock::now() - start, 1s);
  EXPECT_FALSE(forwarder.isConnected());
  for (const int fd : fillers)
  {
    ::close(fd);
  }
}

TEST_F(ToolCommForwarderTest, ReconnectsAfterConnectionReset)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  ASSERT_TRUE(urcap.accept(5s));
  ASSERT_TRUE(forwarder.waitForConnection(5s));

  LogCapture logs;
  urcap.resetClient();
  EXPECT_TRUE(logs.waitFor("Lost tool communication connection", 2s));
  ASSERT_TRUE(urcap.accept(5s));
  ASSERT_TRUE(forwarder.waitForConnection(5s));

  const int dev = openDevice();
  ASSERT_GE(dev, 0);
  ASSERT_EQ(::write(dev, "after", 5), 5);
  EXPECT_EQ(readFor(urcap.client(), 5, 2s), "after");
  ::close(dev);
}

TEST_F(ToolCommForwarderTest, RelaysLargeAmountsOfDataWithoutLoss)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  ASSERT_TRUE(urcap.accept(5s));
  ASSERT_TRUE(forwarder.waitForConnection(5s));
  const int dev = openDevice();
  ASSERT_GE(dev, 0);

  // Much more than fits into the PTY, so the relay has to wait for the device to be read.
  std::string to_tool(256 * 1024, '\0');
  for (size_t i = 0; i < to_tool.size(); ++i)
  {
    to_tool[i] = static_cast<char>('a' + i % 26);
  }
  std::thread robot([&]() {
    size_t sent = 0;
    while (sent < to_tool.size())
    {
      const ssize_t w = ::send(urcap.client(), to_tool.data() + sent, to_tool.size() - sent, MSG_NOSIGNAL);
      if (w <= 0)
      {
        break;
      }
      sent += static_cast<size_t>(w);
    }
  });
  EXPECT_EQ(readFor(dev, to_tool.size(), 10s), to_tool);
  robot.join();

  // And the other way round.
  std::string to_robot(64 * 1024, '\0');
  for (size_t i = 0; i < to_robot.size(); ++i)
  {
    to_robot[i] = static_cast<char>('A' + i % 26);
  }
  std::thread tool([&]() {
    size_t written = 0;
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (written < to_robot.size() && std::chrono::steady_clock::now() < deadline)
    {
      const ssize_t w = ::write(dev, to_robot.data() + written, to_robot.size() - written);
      if (w > 0)
      {
        written += static_cast<size_t>(w);
      }
      else
      {
        std::this_thread::sleep_for(1ms);
      }
    }
  });
  EXPECT_EQ(readFor(urcap.client(), to_robot.size(), 10s), to_robot);
  tool.join();
  ::close(dev);
}

TEST_F(ToolCommForwarderTest, ReconnectsAfterConnectionResetWhileDeviceIsNotRead)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  ASSERT_TRUE(urcap.accept(5s));
  ASSERT_TRUE(forwarder.waitForConnection(5s));

  // Nobody reads the device, so the relay stops reading from the robot once the PTY is full.
  const std::string data(64 * 1024, 'x');
  size_t written = 0;
  while (written < data.size())
  {
    const ssize_t w = ::write(urcap.client(), data.data() + written, data.size() - written);
    ASSERT_GT(w, 0);
    written += static_cast<size_t>(w);
  }
  std::this_thread::sleep_for(200ms);
  ASSERT_TRUE(forwarder.isConnected());

  // A reset discards the data that has not been received yet, so the relay reconnects right away
  // instead of waiting for the device to be read.
  urcap.resetClient();
  ASSERT_TRUE(urcap.accept(5s));
  EXPECT_TRUE(forwarder.waitForConnection(5s));
}
