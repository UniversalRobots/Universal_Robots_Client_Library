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

// Tests how the ToolCommForwarder handles failing system calls. This test executable provides its own
// versions of the system calls below. As the library calls them through the dynamic linker, these
// replace the ones of the C library for the whole process. They behave like the original, unless a
// test arms a failure, which then happens once.

#include <gtest/gtest.h>

#include <dirent.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <termios.h>
#include <unistd.h>

#include <cstdarg>

#include <atomic>
#include <cerrno>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tool_communication_forwarder_test_utils.h"
#include "ur_client_library/ur/tool_communication_forwarder.h"

using urcl::ToolCommForwarder;
using namespace std::chrono_literals;
using namespace tool_comm_test;

namespace
{
/// A failure of one system call that a test armed.
struct Fault
{
  std::atomic<int> error{ 0 };  // errno to fail with, 0 if not armed
  std::atomic<int> skip{ 0 };   // number of calls that still succeed before the failure

  void arm(int err, int calls_to_skip = 0)
  {
    skip = calls_to_skip;
    error = err;
  }

  /// True (with errno set) if this call has to fail.
  bool trigger()
  {
    int err = error.load();
    if (err == 0)
    {
      return false;
    }
    if (skip.load() > 0)
    {
      --skip;
      return false;
    }
    if (!error.compare_exchange_strong(err, 0))
    {
      return false;
    }
    errno = err;
    return true;
  }
};

Fault g_posix_openpt;
Fault g_grantpt;
Fault g_unlockpt;
Fault g_ptsname_r;
Fault g_tcgetattr;
Fault g_tcsetattr;
Fault g_eventfd;
Fault g_flock;
Fault g_symlink;
Fault g_send;
Fault g_getaddrinfo;
// Only symlink() calls whose link path contains this text fail.
std::string g_symlink_filter;

// Called before / after the real symlink(), e.g. to change the file system at exactly that moment.
std::function<void(const std::string& linkpath)> g_before_symlink;
std::function<void(const std::string& linkpath)> g_after_symlink;

// Called instead of renameat2(), which the library calls via syscall(). Returns the result.
using Rename = std::function<int(const std::string& from, const std::string& to, unsigned int flags)>;
Rename g_renameat2;
// The real renameat2() and symlink(), for hooks that change the file system.
int realRenameAt2(const std::string& from, const std::string& to, unsigned int flags);
void realSymlink(const std::string& target, const std::string& linkpath);

constexpr unsigned int NOREPLACE = 1 << 0;
constexpr unsigned int EXCHANGE = 1 << 1;

// What the next poll() call of the relay thread, the only one polling 4 descriptors, returns.
enum class PollFault
{
  NONE,
  FAIL,          // poll() fails
  DEVICE_ERROR,  // the PTY reports an error
};
std::atomic<PollFault> g_poll_fault{ PollFault::NONE };

/// Looks up the C library's version of a function that this executable replaces.
template <typename F>
F real(const char* name)
{
  void* function = ::dlsym(RTLD_NEXT, name);
  if (function == nullptr)
  {
    std::abort();
  }
  return reinterpret_cast<F>(function);
}

/// Counts the open file descriptors of this process.
size_t countOpenFds()
{
  size_t count = 0;
  DIR* dir = ::opendir("/proc/self/fd");
  while (dir != nullptr && ::readdir(dir) != nullptr)
  {
    ++count;
  }
  if (dir != nullptr)
  {
    ::closedir(dir);
  }
  return count;
}
}  // namespace

extern "C" {
int posix_openpt(int flags)
{
  static const auto real_function = real<int (*)(int)>("posix_openpt");
  return g_posix_openpt.trigger() ? -1 : real_function(flags);
}

int grantpt(int fd) noexcept
{
  static const auto real_function = real<int (*)(int)>("grantpt");
  return g_grantpt.trigger() ? -1 : real_function(fd);
}

int unlockpt(int fd) noexcept
{
  static const auto real_function = real<int (*)(int)>("unlockpt");
  return g_unlockpt.trigger() ? -1 : real_function(fd);
}

int ptsname_r(int fd, char* buf, size_t buflen) noexcept
{
  static const auto real_function = real<int (*)(int, char*, size_t)>("ptsname_r");
  return g_ptsname_r.trigger() ? errno : real_function(fd, buf, buflen);
}

int tcgetattr(int fd, struct termios* termios_p) noexcept
{
  static const auto real_function = real<int (*)(int, struct termios*)>("tcgetattr");
  return g_tcgetattr.trigger() ? -1 : real_function(fd, termios_p);
}

int tcsetattr(int fd, int optional_actions, const struct termios* termios_p) noexcept
{
  static const auto real_function = real<int (*)(int, int, const struct termios*)>("tcsetattr");
  return g_tcsetattr.trigger() ? -1 : real_function(fd, optional_actions, termios_p);
}

int eventfd(unsigned int initval, int flags) noexcept
{
  static const auto real_function = real<int (*)(unsigned int, int)>("eventfd");
  return g_eventfd.trigger() ? -1 : real_function(initval, flags);
}

int flock(int fd, int operation) noexcept
{
  static const auto real_function = real<int (*)(int, int)>("flock");
  return g_flock.trigger() ? -1 : real_function(fd, operation);
}

int symlink(const char* target, const char* linkpath) noexcept
{
  static const auto real_function = real<int (*)(const char*, const char*)>("symlink");
  if (std::string(linkpath).find(g_symlink_filter) != std::string::npos && g_symlink.trigger())
  {
    return -1;
  }
  if (g_before_symlink)
  {
    g_before_symlink(linkpath);
  }
  const int result = real_function(target, linkpath);
  const int err = errno;
  if (g_after_symlink)
  {
    g_after_symlink(linkpath);
  }
  errno = err;
  return result;
}

long syscall(long number, ...) noexcept
{
  static const auto real_function = real<long (*)(long, ...)>("syscall");
  // Like the C library's syscall(), read the maximum number of arguments a system call takes.
  va_list args;
  va_start(args, number);
  long a[6];
  for (long& arg : a)
  {
    arg = va_arg(args, long);
  }
  va_end(args);
  if (number == SYS_renameat2 && g_renameat2)
  {
    // renameat2(AT_FDCWD, from, AT_FDCWD, to, flags)
    return g_renameat2(reinterpret_cast<const char*>(a[1]), reinterpret_cast<const char*>(a[3]),
                       static_cast<unsigned int>(a[4]));
  }
  return real_function(number, a[0], a[1], a[2], a[3], a[4], a[5]);
}

ssize_t send(int fd, const void* buf, size_t len, int flags)
{
  static const auto real_function = real<ssize_t (*)(int, const void*, size_t, int)>("send");
  return g_send.trigger() ? -1 : real_function(fd, buf, len, flags);
}

int getaddrinfo(const char* node, const char* service, const struct addrinfo* hints, struct addrinfo** res)
{
  static const auto real_function =
      real<int (*)(const char*, const char*, const struct addrinfo*, struct addrinfo**)>("getaddrinfo");
  return g_getaddrinfo.trigger() ? EAI_AGAIN : real_function(node, service, hints, res);
}

int poll(struct pollfd* fds, nfds_t nfds, int timeout)
{
  static const auto real_function = real<int (*)(struct pollfd*, nfds_t, int)>("poll");
  if (nfds == 4)
  {
    switch (g_poll_fault.exchange(PollFault::NONE))
    {
      case PollFault::FAIL:
        errno = EIO;
        return -1;
      case PollFault::DEVICE_ERROR:
        for (nfds_t i = 0; i < nfds; ++i)
        {
          fds[i].revents = 0;
        }
        fds[1].revents = POLLERR;
        return 1;
      case PollFault::NONE:
        break;
    }
  }
  return real_function(fds, nfds, timeout);
}
}  // extern "C"

namespace
{
int realRenameAt2(const std::string& from, const std::string& to, unsigned int flags)
{
  static const auto real_function = real<long (*)(long, ...)>("syscall");
  return static_cast<int>(real_function(SYS_renameat2, AT_FDCWD, from.c_str(), AT_FDCWD, to.c_str(), flags));
}

void realSymlink(const std::string& target, const std::string& linkpath)
{
  static const auto real_function = real<int (*)(const char*, const char*)>("symlink");
  ASSERT_EQ(real_function(target.c_str(), linkpath.c_str()), 0) << linkpath;
}

/// Resets all hooks after each test.
class ToolCommForwarderRaceTest : public ToolCommForwarderTest
{
protected:
  void TearDown() override
  {
    g_before_symlink = nullptr;
    g_after_symlink = nullptr;
    g_renameat2 = nullptr;
    ToolCommForwarderTest::TearDown();
  }

  std::string fileContent(const std::string& path) const
  {
    std::string content;
    std::getline(std::ifstream(path), content);
    return content;
  }
};
}  // namespace

/// A system call that start() makes, armed to fail.
struct StartFault
{
  const char* name;
  std::function<void()> arm;
  const char* expected_error;  // part of the exception message
};

class ToolCommForwarderStartFailureTest : public ToolCommForwarderTest, public ::testing::WithParamInterface<StartFault>
{
};

TEST_P(ToolCommForwarderStartFailureTest, CleansUpAndCanBeStartedAgain)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  const size_t open_fds = countOpenFds();

  GetParam().arm();
  try
  {
    forwarder.start();
    FAIL() << "start() did not throw";
  }
  catch (const std::runtime_error& e)
  {
    EXPECT_NE(std::string(e.what()).find(GetParam().expected_error), std::string::npos) << e.what();
  }
  // Nothing is left behind: neither the device, nor a temporary entry, nor an open descriptor.
  EXPECT_FALSE(isSymlink(device_));
  for (const std::string& entry : dirEntries())
  {
    EXPECT_EQ(entry, "ttyUR.lock");
  }
  EXPECT_EQ(countOpenFds(), open_fds);

  // In particular, the lock has been released.
  forwarder.start();
  EXPECT_EQ(readLink(device_), forwarder.slaveName());
  ASSERT_TRUE(urcap.accept(5s));
  EXPECT_TRUE(forwarder.waitForConnection(5s));
}

INSTANTIATE_TEST_SUITE_P(
    SystemCalls, ToolCommForwarderStartFailureTest,
    ::testing::Values(StartFault{ "posix_openpt", [] { g_posix_openpt.arm(EMFILE); }, "posix_openpt() failed" },
                      StartFault{ "grantpt", [] { g_grantpt.arm(EACCES); }, "grantpt()/unlockpt() failed" },
                      StartFault{ "unlockpt", [] { g_unlockpt.arm(EINVAL); }, "grantpt()/unlockpt() failed" },
                      StartFault{ "ptsname_r", [] { g_ptsname_r.arm(ENOTTY); }, "ptsname_r() failed" },
                      StartFault{ "tcgetattr", [] { g_tcgetattr.arm(EIO); }, "tcgetattr() failed" },
                      StartFault{ "tcsetattr", [] { g_tcsetattr.arm(EIO); }, "tcsetattr() failed" },
                      StartFault{ "eventfd", [] { g_eventfd.arm(EMFILE); }, "eventfd() failed" },
                      StartFault{ "second_eventfd", [] { g_eventfd.arm(EMFILE, 1); }, "eventfd() failed" },
                      StartFault{ "flock", [] { g_flock.arm(ENOLCK); }, "Locking" },
                      StartFault{ "symlink",
                                  [] {
                                    g_symlink_filter = "ttyUR";
                                    g_symlink.arm(EACCES);
                                  },
                                  "Creating symlink" }),
    [](const ::testing::TestParamInfo<StartFault>& info) { return std::string(info.param.name); });

TEST_F(ToolCommForwarderTest, KeepsStaleLinkIfTemporaryLinkCannotBeCreated)
{
  // Replacing a stale link goes through a temporary link next to the device.
  ASSERT_EQ(::symlink("/dev/pts/does_not_exist", device_.c_str()), 0);
  g_symlink_filter = ".tmp.";
  g_symlink.arm(EACCES);
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  EXPECT_THROW(forwarder.start(), std::runtime_error);
  EXPECT_EQ(readLink(device_), "/dev/pts/does_not_exist");
}

TEST_F(ToolCommForwarderTest, StopsRelayingIfPollFails)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  LogCapture logs;
  forwarder.start();
  ASSERT_TRUE(urcap.accept(5s));
  ASSERT_TRUE(forwarder.waitForConnection(5s));

  g_poll_fault = PollFault::FAIL;
  // Wake up the relay thread, so that it polls again.
  ASSERT_EQ(::write(urcap.client(), "x", 1), 1);
  EXPECT_TRUE(logs.waitFor("poll() failed", 2s));
  EXPECT_FALSE(forwarder.isConnected());
  // The device stays in place until the relay is stopped.
  EXPECT_EQ(readLink(device_), forwarder.slaveName());
  forwarder.stop();
  EXPECT_FALSE(isSymlink(device_));
}

TEST_F(ToolCommForwarderTest, StopsRelayingIfDeviceReportsError)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  LogCapture logs;
  forwarder.start();
  ASSERT_TRUE(urcap.accept(5s));
  ASSERT_TRUE(forwarder.waitForConnection(5s));

  g_poll_fault = PollFault::DEVICE_ERROR;
  ASSERT_EQ(::write(urcap.client(), "x", 1), 1);
  EXPECT_TRUE(logs.waitFor("reported an error", 2s));
  forwarder.stop();
  EXPECT_FALSE(isSymlink(device_));
}

TEST_F(ToolCommForwarderTest, ReconnectsIfSendingToRobotFails)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  ASSERT_TRUE(urcap.accept(5s));
  ASSERT_TRUE(forwarder.waitForConnection(5s));
  const int dev = openDevice();
  ASSERT_GE(dev, 0);

  LogCapture logs;
  g_send.arm(EPIPE);
  ASSERT_EQ(::write(dev, "lost", 4), 4);
  EXPECT_TRUE(logs.waitFor("Lost tool communication connection", 2s));
  urcap.dropClient();
  ASSERT_TRUE(urcap.accept(5s));
  ASSERT_TRUE(forwarder.waitForConnection(5s));
  ASSERT_EQ(::write(dev, "fresh", 5), 5);
  EXPECT_EQ(readFor(urcap.client(), 5, 2s), "fresh");
  ::close(dev);
}

TEST_F(ToolCommForwarderTest, RetriesIfAddressCannotBeResolvedWhenConnecting)
{
  // start() resolves the address once to check it, the connection attempt resolves it again, e.g.
  // when the network is not up yet.
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  g_getaddrinfo.arm(EAI_AGAIN, 1);
  forwarder.start();
  EXPECT_TRUE(urcap.accept(10s));
  EXPECT_TRUE(forwarder.waitForConnection(5s));
}

TEST_F(ToolCommForwarderRaceTest, RetriesIfStaleLinkIsRemovedBeforeItIsChecked)
{
  ASSERT_EQ(::symlink("/dev/pts/does_not_exist", device_.c_str()), 0);
  // The first attempt finds the stale link, which is removed right afterwards.
  bool removed = false;
  g_after_symlink = [this, &removed](const std::string& linkpath) {
    if (linkpath == device_ && !removed)
    {
      removed = true;
      ::unlink(device_.c_str());
    }
  };
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  EXPECT_EQ(readLink(device_), forwarder.slaveName());
}

TEST_F(ToolCommForwarderRaceTest, RetriesIfStaleLinkIsRemovedBeforeItIsReplaced)
{
  ASSERT_EQ(::symlink("/dev/pts/does_not_exist", device_.c_str()), 0);
  bool removed = false;
  g_renameat2 = [this, &removed](const std::string& from, const std::string& to, unsigned int flags) {
    if (flags == EXCHANGE && !removed)
    {
      removed = true;
      ::unlink(device_.c_str());
    }
    return realRenameAt2(from, to, flags);
  };
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  EXPECT_EQ(readLink(device_), forwarder.slaveName());
  EXPECT_EQ(dirEntries(), (std::vector<std::string>{ "ttyUR", "ttyUR.lock" }));
}

TEST_F(ToolCommForwarderRaceTest, GivesUpIfDevicePathKeepsChanging)
{
  // Every attempt finds a stale link, which is gone when it is about to be replaced.
  g_before_symlink = [this](const std::string& linkpath) {
    if (linkpath == device_)
    {
      realSymlink("/dev/pts/does_not_exist", device_);
    }
  };
  g_renameat2 = [this](const std::string& from, const std::string& to, unsigned int flags) {
    ::unlink(device_.c_str());
    return realRenameAt2(from, to, flags);
  };
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  try
  {
    forwarder.start();
    FAIL() << "start() did not throw";
  }
  catch (const std::runtime_error& e)
  {
    EXPECT_NE(std::string(e.what()).find("keeps changing"), std::string::npos) << e.what();
  }
  g_before_symlink = nullptr;
  EXPECT_EQ(dirEntries(), std::vector<std::string>{ "ttyUR.lock" });
}

TEST_F(ToolCommForwarderRaceTest, FailsIfStaleLinkCannotBeReplaced)
{
  ASSERT_EQ(::symlink("/dev/pts/does_not_exist", device_.c_str()), 0);
  g_renameat2 = [](const std::string&, const std::string&, unsigned int) {
    errno = EIO;
    return -1;
  };
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  EXPECT_THROW(forwarder.start(), std::runtime_error);
  EXPECT_EQ(readLink(device_), "/dev/pts/does_not_exist");
  EXPECT_EQ(dirEntries(), (std::vector<std::string>{ "ttyUR", "ttyUR.lock" }));
}

TEST_F(ToolCommForwarderRaceTest, RestoresFileThatReplacedStaleLink)
{
  // The stale link is replaced by a regular file after it was checked. It must be put back.
  ASSERT_EQ(::symlink("/dev/pts/does_not_exist", device_.c_str()), 0);
  bool replaced = false;
  g_renameat2 = [this, &replaced](const std::string& from, const std::string& to, unsigned int flags) {
    if (!replaced)
    {
      replaced = true;
      ::unlink(device_.c_str());
      std::ofstream(device_) << "do not touch";
    }
    return realRenameAt2(from, to, flags);
  };
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  try
  {
    forwarder.start();
    FAIL() << "start() did not throw";
  }
  catch (const std::runtime_error& e)
  {
    EXPECT_NE(std::string(e.what()).find("Refusing to replace it"), std::string::npos) << e.what();
  }
  EXPECT_EQ(fileContent(device_), "do not touch");
  EXPECT_EQ(dirEntries(), (std::vector<std::string>{ "ttyUR", "ttyUR.lock" }));
}

TEST_F(ToolCommForwarderRaceTest, PreservesFileThatReplacedStaleLinkIfRestoringFails)
{
  ASSERT_EQ(::symlink("/dev/pts/does_not_exist", device_.c_str()), 0);
  int exchanges = 0;
  g_renameat2 = [this, &exchanges](const std::string& from, const std::string& to, unsigned int flags) {
    if (++exchanges == 1)
    {
      ::unlink(device_.c_str());
      std::ofstream(device_) << "do not touch";
      return realRenameAt2(from, to, flags);
    }
    errno = EIO;  // restoring fails
    return -1;
  };
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  std::string message;
  try
  {
    forwarder.start();
  }
  catch (const std::runtime_error& e)
  {
    message = e.what();
  }
  ASSERT_NE(message.find("It has been preserved at '"), std::string::npos) << message;
  // The file is kept at the temporary name that the message reports.
  const std::string preserved = message.substr(message.find("preserved at '") + 14);
  EXPECT_EQ(fileContent(preserved.substr(0, preserved.find('\''))), "do not touch");
}

TEST_F(ToolCommForwarderRaceTest, StopToleratesLinkRemovedConcurrently)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  g_renameat2 = [this](const std::string& from, const std::string& to, unsigned int flags) {
    ::unlink(device_.c_str());
    return realRenameAt2(from, to, flags);
  };
  LogCapture logs;
  forwarder.stop();
  EXPECT_FALSE(logs.waitFor("Could not remove"));
  EXPECT_EQ(dirEntries(), std::vector<std::string>{ "ttyUR.lock" });
}

TEST_F(ToolCommForwarderRaceTest, StopRemovesLinkOnFileSystemsWithoutAtomicRename)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  g_renameat2 = [](const std::string&, const std::string&, unsigned int) {
    errno = EINVAL;  // renameat2() flags are not supported
    return -1;
  };
  forwarder.stop();
  EXPECT_EQ(dirEntries(), std::vector<std::string>{ "ttyUR.lock" });
}

TEST_F(ToolCommForwarderRaceTest, StopPutsBackLinkThatReplacedTheDeviceLink)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  // Right after the relay checked that the link is its own, someone else replaces it.
  bool replaced = false;
  g_renameat2 = [this, &replaced](const std::string& from, const std::string& to, unsigned int flags) {
    if (!replaced)
    {
      replaced = true;
      ::unlink(device_.c_str());
      realSymlink("/somewhere/else", device_);
    }
    return realRenameAt2(from, to, flags);
  };
  forwarder.stop();
  EXPECT_EQ(readLink(device_), "/somewhere/else");
  EXPECT_EQ(dirEntries(), (std::vector<std::string>{ "ttyUR", "ttyUR.lock" }));
}

TEST_F(ToolCommForwarderRaceTest, StopPreservesLinkThatReplacedTheDeviceLinkIfPathIsTakenAgain)
{
  FakeUrcap urcap;
  ToolCommForwarder forwarder("127.0.0.1", urcap.port(), device_);
  forwarder.start();
  int renames = 0;
  g_renameat2 = [this, &renames](const std::string& from, const std::string& to, unsigned int flags) {
    if (++renames == 1)
    {
      // Replaced right after the relay checked the link ...
      ::unlink(device_.c_str());
      realSymlink("/somewhere/else", device_);
    }
    else
    {
      // ... and taken again before it could be put back.
      std::ofstream(device_) << "do not touch";
    }
    return realRenameAt2(from, to, flags);
  };
  LogCapture logs;
  forwarder.stop();
  EXPECT_TRUE(logs.waitFor("has been preserved at"));
  EXPECT_EQ(fileContent(device_), "do not touch");
  // The replaced link is kept at a temporary name.
  const auto entries = dirEntries();
  EXPECT_EQ(entries.size(), 3u);
  for (const std::string& entry : entries)
  {
    if (entry != "ttyUR" && entry != "ttyUR.lock")
    {
      EXPECT_EQ(readLink(dir_ + "/" + entry), "/somewhere/else");
    }
  }
}
