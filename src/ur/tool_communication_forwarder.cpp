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

#include "ur_client_library/ur/tool_communication_forwarder.h"

#ifdef __linux__

#  include <fcntl.h>
#  include <netdb.h>
#  include <netinet/in.h>
#  include <netinet/tcp.h>
#  include <poll.h>
#  include <sys/eventfd.h>
#  include <sys/file.h>
#  include <sys/socket.h>
#  include <sys/stat.h>
#  include <sys/syscall.h>
#  include <termios.h>
#  include <unistd.h>

#  include <algorithm>
#  include <array>
#  include <atomic>
#  include <cerrno>
#  include <condition_variable>
#  include <cstring>
#  include <mutex>
#  include <thread>
#  include <vector>

#  include "ur_client_library/log.h"
#endif  // __linux__

#include <stdexcept>
#include <string>
#include <utility>

namespace urcl
{
#ifdef __linux__
namespace
{
using Clock = std::chrono::steady_clock;

constexpr std::chrono::milliseconds CONNECT_TIMEOUT{ 2000 };
constexpr std::chrono::milliseconds INITIAL_BACKOFF{ 250 };
constexpr std::chrono::milliseconds MAX_BACKOFF{ 2000 };
// How long data that the robot sent before closing the connection is still delivered to the device.
constexpr std::chrono::milliseconds DRAIN_TIMEOUT{ 2000 };
constexpr size_t BUFFER_SIZE = 4096;
// Upper bound for discarding stale PTY input, so a client writing continuously cannot stall the relay.
constexpr size_t MAX_FLUSH_BYTES = 1 << 20;
// Number of temporary names next to the device that are tried before giving up.
constexpr int MAX_TEMPORARY_NAMES = 100;

[[noreturn]] void throwErrno(const std::string& what)
{
  throw std::runtime_error(what + ": " + std::strerror(errno));
}

/// Simple single-chunk buffer. Data is only read into it when it is empty, which gives natural
/// back-pressure in both directions.
struct ChunkBuffer
{
  std::array<char, BUFFER_SIZE> data;
  size_t begin = 0;
  size_t end = 0;

  bool empty() const
  {
    return begin == end;
  }
  void clear()
  {
    begin = end = 0;
  }
};

/// Reads from fd into an empty buffer. Returns the result of read().
ssize_t fill(int fd, ChunkBuffer& buf)
{
  const ssize_t r = ::read(fd, buf.data.data(), buf.data.size());
  if (r > 0)
  {
    buf.begin = 0;
    buf.end = static_cast<size_t>(r);
  }
  return r;
}

/// Writes as much of the buffer as possible to fd. Returns false on a hard error.
bool drain(int fd, ChunkBuffer& buf, bool is_socket)
{
  while (!buf.empty())
  {
    const size_t len = buf.end - buf.begin;
    const ssize_t w = is_socket ? ::send(fd, buf.data.data() + buf.begin, len, MSG_NOSIGNAL) :
                                  ::write(fd, buf.data.data() + buf.begin, len);
    if (w < 0)
    {
      if (errno == EINTR)
      {
        continue;
      }
      return errno == EAGAIN || errno == EWOULDBLOCK;
    }
    buf.begin += static_cast<size_t>(w);
  }
  buf.clear();
  return true;
}

/// Reads and drops everything that is currently queued on the non-blocking fd, but at most
/// MAX_FLUSH_BYTES. Adds the number of discarded bytes to \p discarded and returns false if data is
/// still queued after that.
bool discardPending(int fd, size_t& discarded)
{
  std::array<char, BUFFER_SIZE> scratch;
  for (size_t total = 0; total < MAX_FLUSH_BYTES;)
  {
    const ssize_t r = ::read(fd, scratch.data(), scratch.size());
    if (r > 0)
    {
      total += static_cast<size_t>(r);
      discarded += static_cast<size_t>(r);
    }
    else if (r < 0 && errno == EINTR)
    {
      continue;
    }
    else
    {
      return true;  // EAGAIN (queue empty), EOF or error
    }
  }
  return false;
}

std::string readLink(const std::string& path)
{
  std::array<char, 256> target{};
  const ssize_t len = ::readlink(path.c_str(), target.data(), target.size() - 1);
  return len > 0 ? std::string(target.data(), static_cast<size_t>(len)) : std::string();
}

/// renameat2() via syscall(), as not every libc provides a wrapper for it.
int renameAt2(const std::string& from, const std::string& to, unsigned int flags)
{
  return static_cast<int>(::syscall(SYS_renameat2, AT_FDCWD, from.c_str(), AT_FDCWD, to.c_str(), flags));
}

/// Atomically exchanges two entries.
int renameExchange(const std::string& from, const std::string& to)
{
#  ifndef RENAME_EXCHANGE
  constexpr unsigned int RENAME_EXCHANGE = 1 << 1;
#  endif
  return renameAt2(from, to, static_cast<unsigned int>(RENAME_EXCHANGE));
}

/// Renames an entry, but fails with EEXIST instead of replacing an existing one.
int renameNoReplace(const std::string& from, const std::string& to)
{
#  ifndef RENAME_NOREPLACE
  constexpr unsigned int RENAME_NOREPLACE = 1 << 0;
#  endif
  return renameAt2(from, to, static_cast<unsigned int>(RENAME_NOREPLACE));
}

int msUntil(Clock::time_point t)
{
  const auto ms = std::chrono::ceil<std::chrono::milliseconds>(t - Clock::now()).count();
  return static_cast<int>(std::clamp<int64_t>(ms, 0, 60000));
}
}  // namespace

class ToolCommForwarder::Impl
{
public:
  Impl(std::string robot_ip, uint16_t tcp_port, std::string device_name);
  ~Impl();

  void start();
  void stop();
  bool waitForConnection(std::chrono::milliseconds timeout);

  bool isConnected() const
  {
    return connected_;
  }

  const std::string& slaveName() const
  {
    return slave_name_;
  }

private:
  struct Address
  {
    sockaddr_storage addr;
    socklen_t len;
  };

  void run();
  void resolveAddresses();
  int startConnect(const Address& address);
  void configureSocket(int fd);
  void setConnected(bool connected);
  void acquireLock();
  std::string temporaryName(int index) const;
  std::string createTemporarySymlink() const;
  void createSymlink();
  void removeSymlink();
  void closeAll();

  const std::string robot_ip_;
  const uint16_t tcp_port_;
  const std::string device_name_;
  const std::string lock_name_;

  std::vector<Address> addresses_;
  std::string slave_name_;
  int lock_fd_ = -1;
  int master_fd_ = -1;
  int slave_fd_ = -1;
  int wakeup_fd_ = -1;

  std::thread thread_;
  std::atomic_bool connected_{ false };
  std::mutex connected_mutex_;
  std::condition_variable connected_cv_;
};

ToolCommForwarder::Impl::Impl(std::string robot_ip, uint16_t tcp_port, std::string device_name)
  : robot_ip_(std::move(robot_ip))
  , tcp_port_(tcp_port)
  , device_name_(std::move(device_name))
  , lock_name_(device_name_ + ".lock")
{
}

ToolCommForwarder::Impl::~Impl()
{
  stop();
}

void ToolCommForwarder::Impl::start()
{
  if (master_fd_ >= 0)
  {
    return;
  }

  try
  {
    resolveAddresses();
    acquireLock();

    master_fd_ = ::posix_openpt(O_RDWR | O_NOCTTY);
    if (master_fd_ < 0)
    {
      throwErrno("posix_openpt() failed");
    }
    if (::fcntl(master_fd_, F_SETFD, FD_CLOEXEC) != 0)
    {
      throwErrno("Setting FD_CLOEXEC on PTY master failed");
    }
    if (::grantpt(master_fd_) != 0 || ::unlockpt(master_fd_) != 0)
    {
      throwErrno("grantpt()/unlockpt() failed");
    }
    std::array<char, 128> name{};
    if (::ptsname_r(master_fd_, name.data(), name.size()) != 0)
    {
      throwErrno("ptsname_r() failed");
    }
    slave_name_ = name.data();

    // Keep the slave side open ourselves. This way the master never sees a hangup when a client
    // closes the device, and the line settings persist.
    slave_fd_ = ::open(slave_name_.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
    if (slave_fd_ < 0)
    {
      throwErrno("Opening PTY slave '" + slave_name_ + "' failed");
    }
    termios tio{};
    if (::tcgetattr(slave_fd_, &tio) != 0)
    {
      throwErrno("tcgetattr() failed");
    }
    ::cfmakeraw(&tio);
    if (::tcsetattr(slave_fd_, TCSANOW, &tio) != 0)
    {
      throwErrno("tcsetattr() failed");
    }

    const int flags = ::fcntl(master_fd_, F_GETFL);
    if (flags < 0 || ::fcntl(master_fd_, F_SETFL, flags | O_NONBLOCK) != 0)
    {
      throwErrno("Setting PTY master non-blocking failed");
    }

    wakeup_fd_ = ::eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
    if (wakeup_fd_ < 0)
    {
      throwErrno("eventfd() failed");
    }

    createSymlink();
  }
  catch (...)
  {
    closeAll();
    throw;
  }

  try
  {
    thread_ = std::thread(&ToolCommForwarder::Impl::run, this);
  }
  catch (...)
  {
    removeSymlink();
    closeAll();
    throw;
  }
}

void ToolCommForwarder::Impl::stop()
{
  if (thread_.joinable())
  {
    const uint64_t one = 1;
    if (::write(wakeup_fd_, &one, sizeof(one)) != sizeof(one))
    {
      URCL_LOG_ERROR("Failed to signal relay thread: %s", std::strerror(errno));
    }
    thread_.join();
  }
  if (master_fd_ >= 0)
  {
    // Must happen before closing the master, as the PTY number may be reused afterwards.
    removeSymlink();
  }
  closeAll();
  setConnected(false);
}

bool ToolCommForwarder::Impl::waitForConnection(std::chrono::milliseconds timeout)
{
  std::unique_lock<std::mutex> lock(connected_mutex_);
  return connected_cv_.wait_for(lock, timeout, [this] { return connected_.load(); });
}

void ToolCommForwarder::Impl::setConnected(bool connected)
{
  {
    std::lock_guard<std::mutex> lock(connected_mutex_);
    connected_ = connected;
  }
  connected_cv_.notify_all();
}

void ToolCommForwarder::Impl::resolveAddresses()
{
  // Resolve once here (i.e. during on_configure(), like the driver does for its own connections)
  // instead of in the relay thread, where a blocking DNS lookup could neither be interrupted by
  // stop() nor would it allow draining the PTY in the meantime.
  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  hints.ai_flags = AI_NUMERICSERV;
  addrinfo* res = nullptr;
  const std::string port = std::to_string(tcp_port_);
  const int gai = ::getaddrinfo(robot_ip_.c_str(), port.c_str(), &hints, &res);
  if (gai != 0)
  {
    throw std::runtime_error("Cannot resolve robot address '" + robot_ip_ + "': " + ::gai_strerror(gai));
  }
  addresses_.clear();
  for (const addrinfo* ai = res; ai != nullptr; ai = ai->ai_next)
  {
    if (ai->ai_addrlen > sizeof(sockaddr_storage))
    {
      continue;
    }
    Address address{};
    std::memcpy(&address.addr, ai->ai_addr, ai->ai_addrlen);
    address.len = ai->ai_addrlen;
    addresses_.push_back(address);
  }
  ::freeaddrinfo(res);
  if (addresses_.empty())
  {
    throw std::runtime_error("Cannot resolve robot address '" + robot_ip_ + "': no usable address");
  }
}

void ToolCommForwarder::Impl::acquireLock()
{
  // The lock serialises publishing and removing the device link between relays. It is held until
  // stop(), so a relay can only remove the link while no other relay can have replaced it. The lock
  // file is intentionally left in place, removing it would race with relays that already opened it.
  // Opening an existing file without O_CREAT also works if it was created by another user in a
  // sticky directory such as /tmp (fs.protected_regular). O_NONBLOCK keeps open() from blocking if
  // the path is e.g. a FIFO, which is rejected below.
  for (int attempt = 0; lock_fd_ < 0 && attempt < 3; ++attempt)
  {
    lock_fd_ = ::open(lock_name_.c_str(), O_RDONLY | O_NONBLOCK | O_NOFOLLOW | O_CLOEXEC);
    if (lock_fd_ < 0 && errno == ENOENT)
    {
      lock_fd_ = ::open(lock_name_.c_str(), O_RDONLY | O_NONBLOCK | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0644);
      if (lock_fd_ < 0 && errno == EEXIST)
      {
        continue;  // created concurrently, open it in the next attempt
      }
    }
    if (lock_fd_ < 0)
    {
      throwErrno("Opening lock file '" + lock_name_ + "' failed (does the parent directory exist and is it writable?)");
    }
  }
  if (lock_fd_ < 0)
  {
    throwErrno("Opening lock file '" + lock_name_ + "' failed");
  }
  struct stat st{};
  if (::fstat(lock_fd_, &st) != 0)
  {
    throwErrno("Cannot stat lock file '" + lock_name_ + "'");
  }
  if (!S_ISREG(st.st_mode))
  {
    throw std::runtime_error("Lock file '" + lock_name_ + "' exists and is not a regular file. Remove it or choose a " +
                             "different device name.");
  }
  if (::flock(lock_fd_, LOCK_EX | LOCK_NB) != 0)
  {
    if (errno == EWOULDBLOCK)
    {
      throw std::runtime_error("'" + device_name_ + "' is already in use by another tool communication relay (lock '" +
                               lock_name_ + "' is held)");
    }
    throwErrno("Locking '" + lock_name_ + "' failed");
  }
}

std::string ToolCommForwarder::Impl::temporaryName(int index) const
{
  return device_name_ + ".tmp." + std::to_string(::getpid()) + "." + std::to_string(index);
}

std::string ToolCommForwarder::Impl::createTemporarySymlink() const
{
  // symlink() never replaces an existing entry. On a name collision, try the next name instead of
  // removing whatever is there.
  for (int i = 0; i < MAX_TEMPORARY_NAMES; ++i)
  {
    const std::string tmp_name = temporaryName(i);
    if (::symlink(slave_name_.c_str(), tmp_name.c_str()) == 0)
    {
      return tmp_name;
    }
    if (errno != EEXIST)
    {
      throwErrno("Creating symlink '" + tmp_name + "' -> '" + slave_name_ + "' failed");
    }
  }
  throw std::runtime_error("Creating a temporary symlink '" + temporaryName(0) + "' failed: all names are in use");
}

void ToolCommForwarder::Impl::createSymlink()
{
  for (int attempt = 0; attempt < 3; ++attempt)
  {
    // symlink() never replaces an existing entry, so this cannot clobber anything.
    if (::symlink(slave_name_.c_str(), device_name_.c_str()) == 0)
    {
      return;
    }
    if (errno != EEXIST)
    {
      throwErrno("Creating symlink '" + device_name_ + "' -> '" + slave_name_ +
                 "' failed (does the parent directory exist and is it writable?)");
    }

    // Something already exists at the device path. Only ever replace symbolic links, e.g. a stale
    // one left behind by a relay that did not shut down cleanly.
    struct stat st{};
    if (::lstat(device_name_.c_str(), &st) != 0)
    {
      if (errno == ENOENT)
      {
        continue;  // removed in the meantime
      }
      throwErrno("Cannot stat '" + device_name_ + "'");
    }
    if (!S_ISLNK(st.st_mode))
    {
      throw std::runtime_error("'" + device_name_ +
                               "' exists and is not a symbolic link. Refusing to replace it. Remove it or choose "
                               "a different device name.");
    }
    // A stale link may point to the PTY number that has just been assigned to this relay again.
    const std::string old_target = readLink(device_name_);
    if (!old_target.empty() && old_target != slave_name_ && ::access(old_target.c_str(), F_OK) == 0)
    {
      URCL_LOG_WARN("Replacing existing link '%s' -> '%s', which still points to an existing PTY. Is another tool "
                    "communication relay running?",
                    device_name_.c_str(), old_target.c_str());
    }

    // Atomically exchange the existing entry with a new link. Unlike rename(), this never destroys
    // the entry at the device path, so if it was replaced by something other than a symbolic link
    // after the check above, we can still put it back.
    const std::string tmp_name = createTemporarySymlink();
    if (renameExchange(tmp_name, device_name_) != 0)
    {
      const int err = errno;
      ::unlink(tmp_name.c_str());
      if (err == ENOENT)
      {
        continue;  // removed in the meantime
      }
      errno = err;
      throwErrno("Replacing '" + device_name_ + "' failed. Remove it manually");
    }
    // tmp_name now holds the previous entry of the device path.
    if (::lstat(tmp_name.c_str(), &st) == 0 && !S_ISLNK(st.st_mode))
    {
      if (renameExchange(tmp_name, device_name_) != 0)
      {
        // Keep the previous entry where it is instead of losing it.
        const int err = errno;
        const std::string what = "'" + device_name_ +
                                 "' was replaced by something that is not a symbolic link, and restoring it failed. "
                                 "It has been preserved at '" +
                                 tmp_name + "'";
        errno = err;
        throwErrno(what);
      }
      ::unlink(tmp_name.c_str());  // our own link
      throw std::runtime_error("'" + device_name_ +
                               "' was replaced by something that is not a symbolic link. "
                               "Refusing to replace it.");
    }
    ::unlink(tmp_name.c_str());
    return;
  }
  throw std::runtime_error("Creating symlink '" + device_name_ + "' failed: the path keeps changing");
}

void ToolCommForwarder::Impl::removeSymlink()
{
  if (readLink(device_name_) != slave_name_)
  {
    return;  // not ours (any more)
  }

  // The device lock only keeps other relays away. To not remove an entry that some other process put
  // at the device path after the check above, first move the entry away atomically, then check it.
  std::string tmp_name;
  for (int i = 0; i < MAX_TEMPORARY_NAMES && tmp_name.empty(); ++i)
  {
    const std::string candidate = temporaryName(i);
    if (renameNoReplace(device_name_, candidate) == 0)
    {
      tmp_name = candidate;
    }
    else if (errno == ENOENT)
    {
      return;  // removed in the meantime
    }
    else if (errno == EINVAL || errno == ENOSYS)
    {
      // The file system does not support renameat2() flags. Fall back to a plain unlink.
      ::unlink(device_name_.c_str());
      return;
    }
    else if (errno != EEXIST)
    {
      URCL_LOG_WARN("Could not remove the link '%s': %s", device_name_.c_str(), std::strerror(errno));
      return;
    }
  }
  if (tmp_name.empty())
  {
    URCL_LOG_WARN("Could not remove the link '%s': all temporary names are in use", device_name_.c_str());
    return;
  }

  if (readLink(tmp_name) == slave_name_)
  {
    ::unlink(tmp_name.c_str());
    return;
  }
  // Not our link. Put it back, unless the device path has been taken again in the meantime.
  if (renameNoReplace(tmp_name, device_name_) != 0)
  {
    URCL_LOG_WARN("'%s' was replaced while removing the link. The replaced entry has been preserved at '%s'.",
                  device_name_.c_str(), tmp_name.c_str());
  }
}

void ToolCommForwarder::Impl::closeAll()
{
  for (int* fd : { &master_fd_, &slave_fd_, &wakeup_fd_, &lock_fd_ })
  {
    if (*fd >= 0)
    {
      ::close(*fd);
      *fd = -1;
    }
  }
}

void ToolCommForwarder::Impl::configureSocket(int fd)
{
  const int one = 1;
  ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  // Detect a dead robot / network quickly, so we reconnect instead of hanging forever.
  ::setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
  const int keep_idle = 1;
  const int keep_intvl = 1;
  const int keep_cnt = 3;
  ::setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &keep_idle, sizeof(keep_idle));
  ::setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &keep_intvl, sizeof(keep_intvl));
  ::setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &keep_cnt, sizeof(keep_cnt));
  const unsigned int user_timeout_ms = 3000;
  ::setsockopt(fd, IPPROTO_TCP, TCP_USER_TIMEOUT, &user_timeout_ms, sizeof(user_timeout_ms));
}

int ToolCommForwarder::Impl::startConnect(const Address& address)
{
  const int fd = ::socket(address.addr.ss_family, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd < 0)
  {
    return -1;
  }
  configureSocket(fd);
  const int rc = ::connect(fd, reinterpret_cast<const sockaddr*>(&address.addr), address.len);
  const int err = errno;
  if (rc != 0 && err != EINPROGRESS)
  {
    ::close(fd);
    errno = err;
    return -1;
  }
  return fd;
}

void ToolCommForwarder::Impl::run()
{
  enum class State
  {
    WAITING,
    CONNECTING,
    CONNECTED,
    DRAINING  // The robot closed the connection. Deliver what it sent before, then reconnect.
  };

  State state = State::WAITING;
  int sock = -1;
  Clock::time_point next_attempt = Clock::now();
  Clock::time_point connect_deadline;
  Clock::time_point drain_deadline;
  std::chrono::milliseconds backoff = INITIAL_BACKOFF;
  bool failure_reported = false;
  bool discard_reported = false;
  size_t address_index = 0;

  ChunkBuffer to_robot;  // PTY -> TCP
  ChunkBuffer to_tool;   // TCP -> PTY

  auto disconnect = [&](const std::string& reason) {
    if (sock >= 0)
    {
      ::close(sock);
      sock = -1;
    }
    const bool was_connected = state == State::CONNECTED;
    const bool was_draining = state == State::DRAINING;
    address_index = 0;
    to_robot.clear();
    to_tool.clear();
    state = State::WAITING;
    next_attempt = Clock::now() + backoff;
    backoff = std::min(backoff * 2, MAX_BACKOFF);
    setConnected(false);
    if (was_draining)
    {
      URCL_LOG_DEBUG("Finished delivering data received before the connection was closed (%s).", reason.c_str());
    }
    else if (was_connected)
    {
      URCL_LOG_WARN("Lost tool communication connection to %s:%u (%s). Reconnecting...", robot_ip_.c_str(), tcp_port_,
                    reason.c_str());
    }
    else if (!failure_reported)
    {
      URCL_LOG_WARN("Cannot connect to tool communication port %s:%u (%s). Make sure the robot is reachable and the "
                    "ToolComm Forwarder URCap is running. Will keep retrying.",
                    robot_ip_.c_str(), tcp_port_, reason.c_str());
    }
    else
    {
      URCL_LOG_DEBUG("Connecting to %s:%u failed: %s", robot_ip_.c_str(), tcp_port_, reason.c_str());
    }
    failure_reported = true;
  };

  // A connection attempt to one of the resolved addresses failed. Try the next one right away and
  // only back off once all of them failed.
  auto attempt_failed = [&](const std::string& reason) {
    if (address_index + 1 >= addresses_.size())
    {
      disconnect(reason);
      return;
    }
    URCL_LOG_DEBUG("Connecting to address %zu of %s:%u failed: %s. Trying next address.", address_index + 1,
                   robot_ip_.c_str(), tcp_port_, reason.c_str());
    if (sock >= 0)
    {
      ::close(sock);
      sock = -1;
    }
    ++address_index;
    state = State::WAITING;
    next_attempt = Clock::now();
  };

  // The robot closed the connection while data it sent has not been delivered to the device yet.
  // Report the disconnect right away, but keep delivering that data for a limited time.
  auto start_draining = [&]() {
    to_robot.clear();
    state = State::DRAINING;
    drain_deadline = Clock::now() + DRAIN_TIMEOUT;
    setConnected(false);
    URCL_LOG_WARN("Lost tool communication connection to %s:%u (connection closed by robot). Reconnecting...",
                  robot_ip_.c_str(), tcp_port_);
  };

  while (true)
  {
    if (state == State::WAITING && Clock::now() >= next_attempt)
    {
      sock = startConnect(addresses_[address_index]);
      if (sock < 0)
      {
        attempt_failed(std::strerror(errno));
        continue;
      }
      else
      {
        state = State::CONNECTING;
        connect_deadline = Clock::now() + CONNECT_TIMEOUT;
      }
    }

    pollfd fds[3];
    fds[0] = { wakeup_fd_, POLLIN, 0 };

    short master_events = 0;
    if (state != State::CONNECTED || to_robot.empty())
    {
      master_events |= POLLIN;
    }
    if (!to_tool.empty())
    {
      master_events |= POLLOUT;
    }
    fds[1] = { master_fd_, master_events, 0 };

    short sock_events = 0;
    if (state == State::CONNECTING)
    {
      sock_events = POLLOUT;
    }
    else if (state == State::CONNECTED)
    {
      // A graceful close is only reported as POLLIN / POLLRDHUP. Request the latter as well, so it is
      // noticed while reading from the robot is paused because the device is not being read.
      sock_events = POLLRDHUP;
      if (to_tool.empty())
      {
        sock_events |= POLLIN;
      }
      if (!to_robot.empty())
      {
        sock_events |= POLLOUT;
      }
    }
    else if (state == State::DRAINING && to_tool.empty())
    {
      sock_events = POLLIN;
    }
    fds[2] = { sock, sock_events, 0 };  // negative fd is ignored by poll()

    int timeout = -1;
    if (state == State::WAITING)
    {
      timeout = msUntil(next_attempt);
    }
    else if (state == State::CONNECTING)
    {
      timeout = msUntil(connect_deadline);
    }
    else if (state == State::DRAINING)
    {
      timeout = msUntil(drain_deadline);
    }

    const int n = ::poll(fds, 3, timeout);
    if (n < 0)
    {
      if (errno == EINTR)
      {
        continue;
      }
      URCL_LOG_ERROR("poll() failed: %s. Tool communication relay stopped.", std::strerror(errno));
      break;
    }
    if (fds[0].revents != 0)
    {
      break;  // shutdown requested
    }

    // --- PTY side ---
    if (fds[1].revents & POLLIN)
    {
      if (state == State::CONNECTED)
      {
        fill(master_fd_, to_robot);
      }
      else
      {
        // Not connected: discard, so that clients do not block on a full PTY buffer.
        ChunkBuffer scratch;
        if (fill(master_fd_, scratch) > 0 && !discard_reported)
        {
          URCL_LOG_WARN("Discarding data written to '%s' while not connected to the robot.", device_name_.c_str());
          discard_reported = true;
        }
      }
    }
    if ((fds[1].revents & POLLOUT) && !drain(master_fd_, to_tool, false))
    {
      URCL_LOG_ERROR("Writing to PTY failed: %s", std::strerror(errno));
      to_tool.clear();
    }
    if (fds[1].revents & (POLLERR | POLLNVAL))
    {
      URCL_LOG_ERROR("PTY master reported an error. Tool communication relay stopped.");
      break;
    }

    // --- TCP side ---
    if (state == State::CONNECTING)
    {
      if (fds[2].revents != 0)
      {
        int err = 0;
        socklen_t len = sizeof(err);
        if (::getsockopt(sock, SOL_SOCKET, SO_ERROR, &err, &len) != 0)
        {
          err = errno;
        }
        if (err == 0)
        {
          // Data that clients wrote while we were not connected is still queued in the PTY if it
          // could not be discarded yet. Drop it, so that stale commands never reach the robot.
          size_t discarded = 0;
          const bool drained = discardPending(master_fd_, discarded);
          if (discarded > 0 && !discard_reported)
          {
            URCL_LOG_WARN("Discarding data written to '%s' while not connected to the robot.", device_name_.c_str());
            discard_reported = true;
          }
          if (!drained)
          {
            // A client keeps writing faster than the data can be discarded. Relaying the rest would
            // forward data written before the connection was established, so retry later instead.
            URCL_LOG_DEBUG("Data is still being written to '%s'. Postponing the connection.", device_name_.c_str());
            ::close(sock);
            sock = -1;
            state = State::WAITING;
            next_attempt = Clock::now() + INITIAL_BACKOFF;
            continue;
          }
          state = State::CONNECTED;
          backoff = INITIAL_BACKOFF;
          failure_reported = false;
          discard_reported = false;
          setConnected(true);
          URCL_LOG_INFO("Tool communication connected: '%s' (%s) <-> %s:%u", device_name_.c_str(), slave_name_.c_str(),
                        robot_ip_.c_str(), tcp_port_);
        }
        else
        {
          attempt_failed(std::strerror(err));
        }
      }
      else if (Clock::now() >= connect_deadline)
      {
        attempt_failed("connection timed out");
      }
    }
    else if (state == State::CONNECTED)
    {
      const short rev = fds[2].revents;
      if (rev & POLLIN)
      {
        const ssize_t r = fill(sock, to_tool);
        if (r == 0)
        {
          disconnect("connection closed by robot");
          continue;
        }
        if (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
        {
          disconnect(std::strerror(errno));
          continue;
        }
        // Forward right away instead of waiting for the next poll() round.
        if (!to_tool.empty() && !drain(master_fd_, to_tool, false))
        {
          to_tool.clear();
        }
      }
      if (rev & POLLRDHUP)
      {
        start_draining();
        continue;
      }
      if ((rev & POLLOUT) || !to_robot.empty())
      {
        if (!drain(sock, to_robot, true))
        {
          disconnect(std::strerror(errno));
          continue;
        }
      }
      if ((rev & (POLLERR | POLLHUP)) && !(rev & POLLIN))
      {
        int err = 0;
        socklen_t len = sizeof(err);
        ::getsockopt(sock, SOL_SOCKET, SO_ERROR, &err, &len);
        disconnect(err != 0 ? std::strerror(err) : "connection hung up");
      }
    }
    else if (state == State::DRAINING)
    {
      const short rev = fds[2].revents;
      if (Clock::now() >= drain_deadline)
      {
        URCL_LOG_WARN("Dropping data that the robot sent before closing the connection, as '%s' is not read fast "
                      "enough.",
                      device_name_.c_str());
        disconnect("time limit reached");
      }
      else if (rev & POLLIN)
      {
        const ssize_t r = fill(sock, to_tool);
        if (r == 0)
        {
          disconnect("all data delivered");
          continue;
        }
        if (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
        {
          disconnect(std::strerror(errno));
          continue;
        }
        if (!to_tool.empty() && !drain(master_fd_, to_tool, false))
        {
          to_tool.clear();
        }
      }
      else if (rev & (POLLERR | POLLHUP))
      {
        disconnect("connection error");
      }
    }
  }

  if (sock >= 0)
  {
    ::close(sock);
  }
  setConnected(false);
}

#else  // __linux__

// The relay is built on Linux PTYs. On other platforms, the class exists, but cannot be started.
class ToolCommForwarder::Impl
{
public:
  Impl(std::string /*robot_ip*/, uint16_t /*tcp_port*/, std::string /*device_name*/)
  {
  }
  void start()
  {
    throw std::runtime_error("ToolCommForwarder is only supported on Linux");
  }
  void stop()
  {
  }
  bool waitForConnection(std::chrono::milliseconds /*timeout*/)
  {
    return false;
  }
  bool isConnected() const
  {
    return false;
  }
  const std::string& slaveName() const
  {
    return slave_name_;
  }

private:
  std::string slave_name_;
};

#endif  // __linux__

ToolCommForwarder::ToolCommForwarder(std::string robot_ip, uint16_t tcp_port, std::string device_name)
  : impl_(std::make_unique<Impl>(std::move(robot_ip), tcp_port, std::move(device_name)))
{
}

ToolCommForwarder::~ToolCommForwarder() = default;

void ToolCommForwarder::start()
{
  impl_->start();
}

void ToolCommForwarder::stop()
{
  impl_->stop();
}

bool ToolCommForwarder::waitForConnection(std::chrono::milliseconds timeout)
{
  return impl_->waitForConnection(timeout);
}

bool ToolCommForwarder::isConnected() const
{
  return impl_->isConnected();
}

const std::string& ToolCommForwarder::slaveName() const
{
  return impl_->slaveName();
}

}  // namespace urcl
