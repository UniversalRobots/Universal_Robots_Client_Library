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

#include <arpa/inet.h>
#include <dirent.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "ur_client_library/ur/tool_communication_forwarder.h"

using urcl::ToolCommForwarder;
using namespace std::chrono_literals;

namespace
{
std::string readLink(const std::string& path)
{
  std::array<char, 256> target{};
  const ssize_t len = ::readlink(path.c_str(), target.data(), target.size() - 1);
  return len > 0 ? std::string(target.data(), static_cast<size_t>(len)) : std::string();
}

bool isSymlink(const std::string& path)
{
  struct stat st{};
  return ::lstat(path.c_str(), &st) == 0 && S_ISLNK(st.st_mode);
}

/// Reads until \p expected_size bytes were received or the timeout expired.
std::string readFor(int fd, size_t expected_size, std::chrono::milliseconds timeout)
{
  std::string result;
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (result.size() < expected_size)
  {
    const auto remaining =
        std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count();
    if (remaining <= 0)
    {
      break;
    }
    pollfd pfd{ fd, POLLIN, 0 };
    if (::poll(&pfd, 1, static_cast<int>(remaining)) <= 0)
    {
      break;
    }
    std::array<char, 4096> buf;
    const ssize_t r = ::read(fd, buf.data(), buf.size());
    if (r <= 0)
    {
      break;
    }
    result.append(buf.data(), static_cast<size_t>(r));
  }
  return result;
}

/// TCP server on 127.0.0.1 standing in for the ToolComm Forwarder URCap.
class FakeUrcap
{
public:
  explicit FakeUrcap(bool listening = true)
  {
    fd_ = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    const int one = 1;
    ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0)
    {
      throw std::runtime_error("bind() failed");
    }
    socklen_t len = sizeof(addr);
    ::getsockname(fd_, reinterpret_cast<sockaddr*>(&addr), &len);
    port_ = ntohs(addr.sin_port);
    if (listening)
    {
      listen();
    }
  }
  ~FakeUrcap()
  {
    if (client_ >= 0)
    {
      ::close(client_);
    }
    if (fd_ >= 0)
    {
      ::close(fd_);
    }
  }

  void listen()
  {
    ::listen(fd_, 1);
  }

  /// Accepts the relay's connection. Returns false on timeout.
  bool accept(std::chrono::milliseconds timeout)
  {
    pollfd pfd{ fd_, POLLIN, 0 };
    if (::poll(&pfd, 1, static_cast<int>(timeout.count())) <= 0)
    {
      return false;
    }
    client_ = ::accept4(fd_, nullptr, nullptr, SOCK_CLOEXEC);
    return client_ >= 0;
  }

  /// Closes the relay's connection, but keeps listening, so the relay can reconnect.
  void dropClient()
  {
    if (client_ >= 0)
    {
      ::close(client_);
      client_ = -1;
    }
  }

  /// Closes the relay's connection and stops listening, so the relay cannot reconnect.
  void close()
  {
    if (client_ >= 0)
    {
      ::close(client_);
      client_ = -1;
    }
    ::close(fd_);
    fd_ = -1;
  }

  uint16_t port() const
  {
    return port_;
  }
  int client() const
  {
    return client_;
  }

private:
  int fd_ = -1;
  int client_ = -1;
  uint16_t port_ = 0;
};

class ToolCommForwarderTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const char* tmp = std::getenv("TMPDIR");
    std::string tmpl = std::string(tmp != nullptr ? tmp : "/tmp") + "/ur_tool_comm_test_XXXXXX";
    ASSERT_NE(::mkdtemp(tmpl.data()), nullptr);
    dir_ = tmpl;
    device_ = dir_ + "/ttyUR";
  }

  void TearDown() override
  {
    for (const std::string& file : { device_, device_ + ".lock" })
    {
      ::unlink(file.c_str());
    }
    ::rmdir(dir_.c_str());
  }

  /// Names of all entries in the test directory.
  std::vector<std::string> dirEntries() const
  {
    std::vector<std::string> entries;
    DIR* dir = ::opendir(dir_.c_str());
    if (dir == nullptr)
    {
      return entries;
    }
    while (const dirent* entry = ::readdir(dir))
    {
      const std::string name = entry->d_name;
      if (name != "." && name != "..")
      {
        entries.push_back(name);
      }
    }
    ::closedir(dir);
    std::sort(entries.begin(), entries.end());
    return entries;
  }

  int openDevice()
  {
    return ::open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  }

  std::string dir_;
  std::string device_;
};
}  // namespace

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
