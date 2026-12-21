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

#ifndef UR_CLIENT_LIBRARY_TESTS_TOOL_COMMUNICATION_FORWARDER_TEST_UTILS_H_INCLUDED
#define UR_CLIENT_LIBRARY_TESTS_TOOL_COMMUNICATION_FORWARDER_TEST_UTILS_H_INCLUDED

// Helpers shared by the ToolCommForwarder tests.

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
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "ur_client_library/log.h"
#include "ur_client_library/ur/tool_communication_forwarder.h"

namespace tool_comm_test
{
using namespace std::chrono_literals;

inline std::string readLink(const std::string& path)
{
  std::array<char, 256> target{};
  const ssize_t len = ::readlink(path.c_str(), target.data(), target.size() - 1);
  return len > 0 ? std::string(target.data(), static_cast<size_t>(len)) : std::string();
}

inline bool isSymlink(const std::string& path)
{
  struct stat st{};
  return ::lstat(path.c_str(), &st) == 0 && S_ISLNK(st.st_mode);
}

/// Permission checks do not apply to root, e.g. in CI containers.
inline bool runsAsRoot()
{
  return ::geteuid() == 0;
}

/// Collects the library's log messages while it exists.
class LogCapture
{
public:
  LogCapture()
  {
    auto handler = std::make_unique<Handler>();
    handler_ = handler.get();
    urcl::registerLogHandler(std::move(handler));
  }
  ~LogCapture()
  {
    urcl::unregisterLogHandler();
  }

  /// True if a message containing \p text was logged within \p timeout.
  bool waitFor(const std::string& text, std::chrono::milliseconds timeout = 0ms) const
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    do
    {
      {
        std::lock_guard<std::mutex> lock(handler_->mutex);
        for (const std::string& message : handler_->messages)
        {
          if (message.find(text) != std::string::npos)
          {
            return true;
          }
        }
      }
      std::this_thread::sleep_for(5ms);
    } while (std::chrono::steady_clock::now() < deadline);
    return false;
  }

private:
  struct Handler : public urcl::LogHandler
  {
    void log(const char* /*file*/, int /*line*/, urcl::LogLevel /*loglevel*/, const char* log) override
    {
      std::lock_guard<std::mutex> lock(mutex);
      messages.emplace_back(log);
    }
    std::mutex mutex;
    std::vector<std::string> messages;
  };
  Handler* handler_;
};

/// Reads until \p expected_size bytes were received or the timeout expired.
inline std::string readFor(int fd, size_t expected_size, std::chrono::milliseconds timeout)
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
/// Stand-in for the ToolComm Forwarder URCap: a TCP server on the loopback interface.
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

  /// Aborts the relay's connection with a reset instead of an orderly close, but keeps listening.
  void resetClient()
  {
    const linger reset{ 1, 0 };
    ::setsockopt(client_, SOL_SOCKET, SO_LINGER, &reset, sizeof(reset));
    dropClient();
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

/// Provides a fresh directory for the device of each test.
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
    ::chmod(dir_.c_str(), 0700);
    for (const std::string& entry : dirEntries())
    {
      ::unlink((dir_ + "/" + entry).c_str());
    }
    ::rmdir(dir_.c_str());
  }

  /// Name of the n-th temporary entry that a relay in this process uses next to the device.
  std::string temporaryName(int index) const
  {
    return device_ + ".tmp." + std::to_string(::getpid()) + "." + std::to_string(index);
  }

  /// Occupies all temporary names a relay in this process may use next to the device.
  void occupyTemporaryNames()
  {
    for (int i = 0; i < 100; ++i)
    {
      std::ofstream(temporaryName(i)) << "do not touch";
    }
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

}  // namespace tool_comm_test

#endif  // UR_CLIENT_LIBRARY_TESTS_TOOL_COMMUNICATION_FORWARDER_TEST_UTILS_H_INCLUDED
