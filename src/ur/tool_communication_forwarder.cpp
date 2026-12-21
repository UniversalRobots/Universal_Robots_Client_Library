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

#  include "ur_client_library/comm/tcp_socket.h"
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

// Timeout of a single connection attempt, e.g. if the robot is switched off.
constexpr std::chrono::milliseconds CONNECT_TIMEOUT{ 2000 };
// Pause between connection attempts.
constexpr std::chrono::milliseconds RECONNECTION_TIME{ 2000 };
// Pause before reconnecting after a connection was lost, so that a robot that closes every connection
// right away does not make the relay reconnect in a tight loop.
constexpr std::chrono::milliseconds RECONNECT_DELAY{ 250 };
// Detect a dead robot or network within a few seconds, so that the relay reconnects instead of hanging.
constexpr comm::KeepaliveSettings KEEPALIVE{ std::chrono::seconds(1), std::chrono::seconds(1), 3 };
// Also bounds how long a write to a robot that does not read blocks the relay.
constexpr std::chrono::milliseconds USER_TIMEOUT{ 3000 };
// How long data that the robot sent before closing the connection is still delivered to the device.
constexpr std::chrono::milliseconds DRAIN_TIMEOUT{ 2000 };
constexpr size_t BUFFER_SIZE = 4096;
// Number of temporary names next to the device that are tried before giving up.
constexpr int MAX_TEMPORARY_NAMES = 100;

[[noreturn]] void throwErrno(const std::string& what)
{
  throw std::runtime_error(what + ": " + std::strerror(errno));
}

/// Throws a std::runtime_error describing errno if \p failed is true.
void throwErrnoIf(bool failed, const char* what)
{
  if (failed)
  {
    throwErrno(what);
  }
}

/// Throws a std::runtime_error "<prefix>'<path>'<suffix>: <description of errno>" if \p failed is
/// true. The message is only assembled if needed.
void throwErrnoIf(bool failed, const char* prefix, const std::string& path, const char* suffix = "")
{
  if (failed)
  {
    throwErrno(prefix + ("'" + path + "'") + suffix);
  }
}

/// Wakes up a thread polling the eventfd. This only fails if the counter overflows, which a single
/// notification per wakeup cannot cause.
void notify(int event_fd)
{
  const uint64_t one = 1;
  (void)!::write(event_fd, &one, sizeof(one));
}

/// Resets a notified eventfd.
void consume(int event_fd)
{
  uint64_t value = 0;
  (void)!::read(event_fd, &value, sizeof(value));
}

/// Data received from the robot, which could not be written to the device completely yet.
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

/// Writes as much of the buffer as possible to the non-blocking PTY master. The remainder is written
/// once the device is read. As the relay keeps the slave side open, this cannot fail otherwise.
void writeTo(int fd, ChunkBuffer& buf)
{
  while (!buf.empty())
  {
    const ssize_t w = ::write(fd, buf.data.data() + buf.begin, buf.end - buf.begin);
    if (w <= 0)
    {
      return;
    }
    buf.begin += static_cast<size_t>(w);
  }
  buf.clear();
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

/// Returns a description of the pending error on the socket.
std::string socketError(int fd)
{
  int err = 0;
  socklen_t len = sizeof(err);
  ::getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len);
  return err != 0 ? std::strerror(err) : "connection hung up";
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
  void run();
  void startConnector(std::chrono::milliseconds delay);
  void connectLoop(std::chrono::milliseconds delay);
  bool waitUnlessStopped(std::chrono::milliseconds duration);
  bool readFromRobot(ChunkBuffer& to_tool);
  void discardQueuedInput();
  void checkAddress() const;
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

  std::string slave_name_;
  int lock_fd_ = -1;
  int master_fd_ = -1;
  int slave_fd_ = -1;
  int wakeup_fd_ = -1;     // stop() -> relay thread
  int connected_fd_ = -1;  // connector thread -> relay thread

  comm::TCPSocket socket_;

  // The relay thread forwards the data. The connector thread (re-)establishes the connection, so that
  // the relay thread can keep discarding data written to the device in the meantime.
  std::thread thread_;
  std::thread connector_;
  std::atomic_bool connector_finished_{ true };
  std::atomic_bool stop_requested_{ false };
  std::mutex stop_mutex_;
  std::condition_variable stop_cv_;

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
  socket_.setConnectTimeout(CONNECT_TIMEOUT);
  socket_.setKeepalive(KEEPALIVE);
  socket_.setUserTimeout(USER_TIMEOUT);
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

  checkAddress();
  stop_requested_ = false;
  // A name left over from a previous run must not make removeSymlink() remove someone else's link.
  slave_name_.clear();
  try
  {
    acquireLock();

    master_fd_ = ::posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
    throwErrnoIf(master_fd_ < 0, "posix_openpt() failed");
    throwErrnoIf(::grantpt(master_fd_) != 0 || ::unlockpt(master_fd_) != 0, "grantpt()/unlockpt() failed");
    std::array<char, 128> name{};
    throwErrnoIf(::ptsname_r(master_fd_, name.data(), name.size()) != 0, "ptsname_r() failed");
    slave_name_ = name.data();

    // Keep the slave side open ourselves. This way the master never sees a hangup when a client
    // closes the device, and the line settings persist.
    slave_fd_ = ::open(slave_name_.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
    throwErrnoIf(slave_fd_ < 0, "Opening PTY slave ", slave_name_, " failed");
    termios tio{};
    throwErrnoIf(::tcgetattr(slave_fd_, &tio) != 0, "tcgetattr() failed");
    ::cfmakeraw(&tio);
    throwErrnoIf(::tcsetattr(slave_fd_, TCSANOW, &tio) != 0, "tcsetattr() failed");

    wakeup_fd_ = ::eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
    connected_fd_ = ::eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
    throwErrnoIf(wakeup_fd_ < 0 || connected_fd_ < 0, "eventfd() failed");

    createSymlink();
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
  {
    std::lock_guard<std::mutex> lock(stop_mutex_);
    stop_requested_ = true;
  }
  stop_cv_.notify_all();

  if (thread_.joinable())
  {
    notify(wakeup_fd_);
    thread_.join();
  }
  // The relay thread has finished, so only the connector thread can still use the socket. close()
  // interrupts a connection attempt. A close() that happens right before connect() starts is undone
  // by connect(), so repeat it until the connector thread has finished.
  while (!connector_finished_)
  {
    socket_.close();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  if (connector_.joinable())
  {
    connector_.join();
  }
  socket_.close();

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

void ToolCommForwarder::Impl::checkAddress() const
{
  // Fail right away for a mistyped address instead of retrying forever in the background.
  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  addrinfo* res = nullptr;
  const int gai = ::getaddrinfo(robot_ip_.c_str(), nullptr, &hints, &res);
  if (gai != 0)
  {
    throw std::runtime_error("Cannot resolve robot address '" + robot_ip_ + "': " + ::gai_strerror(gai));
  }
  ::freeaddrinfo(res);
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
    throwErrnoIf(lock_fd_ < 0, "Opening lock file ", lock_name_,
                 " failed (does the parent directory exist and is it writable?)");
  }
  throwErrnoIf(lock_fd_ < 0, "Opening lock file ", lock_name_, " failed");
  struct stat st{};
  throwErrnoIf(::fstat(lock_fd_, &st) != 0, "Cannot stat lock file ", lock_name_);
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
    throwErrnoIf(errno != EEXIST, "Creating symlink ", tmp_name, " failed");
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
    throwErrnoIf(errno != EEXIST, "Creating symlink ", device_name_,
                 " failed (does the parent directory exist and is it writable?)");

    // Something already exists at the device path. Only ever replace symbolic links, e.g. a stale
    // one left behind by a relay that did not shut down cleanly.
    struct stat st{};
    if (::lstat(device_name_.c_str(), &st) != 0)
    {
      throwErrnoIf(errno != ENOENT, "Cannot stat ", device_name_);
      continue;  // removed in the meantime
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
      errno = err;
      throwErrnoIf(err != ENOENT, "Replacing ", device_name_, " failed. Remove it manually");
      continue;  // removed in the meantime
    }
    // tmp_name now holds the previous entry of the device path.
    if (::lstat(tmp_name.c_str(), &st) == 0 && !S_ISLNK(st.st_mode))
    {
      // Keep the previous entry at the temporary name instead of losing it, if restoring it fails.
      if (renameExchange(tmp_name, device_name_) != 0)
      {
        throwErrno("'" + device_name_ +
                   "' was replaced by something that is not a symbolic link, and restoring it failed. It has been "
                   "preserved at '" +
                   tmp_name + "'");
      }
      ::unlink(tmp_name.c_str());  // our own link
      throw std::runtime_error("'" + device_name_ +
                               "' was replaced by something that is not a symbolic link. Refusing to replace it.");
    }
    ::unlink(tmp_name.c_str());
    return;
  }
  throw std::runtime_error("Creating symlink '" + device_name_ + "' failed: the path keeps changing");
}

void ToolCommForwarder::Impl::removeSymlink()
{
  if (slave_name_.empty() || readLink(device_name_) != slave_name_)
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
  for (int* fd : { &master_fd_, &slave_fd_, &wakeup_fd_, &connected_fd_, &lock_fd_ })
  {
    if (*fd >= 0)
    {
      ::close(*fd);
      *fd = -1;
    }
  }
}

void ToolCommForwarder::Impl::startConnector(std::chrono::milliseconds delay)
{
  // The previous connector thread has been joined once it connected, or by stop().
  connector_finished_ = false;
  connector_ = std::thread(&ToolCommForwarder::Impl::connectLoop, this, delay);
}

bool ToolCommForwarder::Impl::waitUnlessStopped(std::chrono::milliseconds duration)
{
  std::unique_lock<std::mutex> lock(stop_mutex_);
  return !stop_cv_.wait_for(lock, duration, [this] { return stop_requested_.load(); });
}

void ToolCommForwarder::Impl::connectLoop(std::chrono::milliseconds delay)
{
  // connect() retries until connected, or until stop() closes the socket. It only gives up by itself
  // if the address cannot be resolved, e.g. while the network is not up yet.
  for (bool waited = waitUnlessStopped(delay); waited; waited = waitUnlessStopped(RECONNECTION_TIME))
  {
    if (socket_.connect(robot_ip_, tcp_port_, 0, RECONNECTION_TIME))
    {
      notify(connected_fd_);
      break;
    }
  }
  connector_finished_ = true;
}

bool ToolCommForwarder::Impl::readFromRobot(ChunkBuffer& to_tool)
{
  size_t received = 0;
  if (socket_.read(reinterpret_cast<uint8_t*>(to_tool.data.data()), to_tool.data.size(), received))
  {
    to_tool.begin = 0;
    to_tool.end = received;
    writeTo(master_fd_, to_tool);
    return true;
  }
  // read() keeps the state if there was just nothing to read.
  return socket_.getState() == comm::SocketState::Connected;
}

void ToolCommForwarder::Impl::discardQueuedInput()
{
  // Drop everything that has been written to the device until now, i.e. before the connection was
  // established. Data written from now on is forwarded. A client's write() hands the data to the PTY
  // synchronously, and TCIFLUSH also drops data that the PTY has not passed on to the read queue
  // yet.
  ::tcflush(master_fd_, TCIFLUSH);
}

void ToolCommForwarder::Impl::run()
{
  enum class State
  {
    CONNECTING,
    CONNECTED,
    DRAINING  // The robot closed the connection. Deliver what it sent before, then reconnect.
  };

  State state = State::CONNECTING;
  Clock::time_point drain_deadline;
  bool discard_reported = false;
  ChunkBuffer to_tool;  // TCP -> PTY
  std::array<char, BUFFER_SIZE> from_tool;

  URCL_LOG_INFO("Connecting to the tool communication port %s:%u", robot_ip_.c_str(), tcp_port_);
  startConnector(std::chrono::milliseconds::zero());

  auto reconnect = [&](const std::string& reason) {
    if (state == State::CONNECTED)
    {
      URCL_LOG_WARN("Lost tool communication connection to %s:%u (%s). Reconnecting...", robot_ip_.c_str(), tcp_port_,
                    reason.c_str());
    }
    else
    {
      URCL_LOG_DEBUG("Finished delivering data received before the connection was closed (%s).", reason.c_str());
    }
    socket_.close();
    to_tool.clear();
    state = State::CONNECTING;
    setConnected(false);
    startConnector(RECONNECT_DELAY);
  };

  while (true)
  {
    const int sock = state == State::CONNECTING ? -1 : socket_.getSocketFD();
    short sock_events = 0;
    if (state == State::CONNECTED)
    {
      // A graceful close is only reported as POLLIN / POLLRDHUP. Request the latter as well, so it is
      // noticed while reading from the robot is paused because the device is not being read.
      sock_events = POLLRDHUP;
    }
    if (state != State::CONNECTING && to_tool.empty())
    {
      sock_events |= POLLIN;
    }

    pollfd fds[4];
    fds[0] = { wakeup_fd_, POLLIN, 0 };
    fds[1] = { master_fd_, static_cast<short>(POLLIN | (to_tool.empty() ? 0 : POLLOUT)), 0 };
    fds[2] = { state == State::CONNECTING ? connected_fd_ : -1, POLLIN, 0 };  // negative fds are ignored
    fds[3] = { sock, sock_events, 0 };

    const int timeout = state == State::DRAINING ? msUntil(drain_deadline) : -1;
    if (::poll(fds, 4, timeout) < 0)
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
      break;  // stop requested
    }
    if (fds[1].revents & (POLLERR | POLLHUP | POLLNVAL))
    {
      // Cannot happen while the slave side is held open, but would otherwise make poll() spin.
      URCL_LOG_ERROR("The tool communication device reported an error. Tool communication relay stopped.");
      break;
    }

    // --- TCP side, first, so that a close by the robot is handled before data is sent to it ---
    if (state == State::CONNECTING && fds[2].revents != 0)
    {
      consume(connected_fd_);
      connector_.join();
      // Data that clients wrote while not connected must never reach the robot.
      discardQueuedInput();
      state = State::CONNECTED;
      discard_reported = false;
      setConnected(true);
      URCL_LOG_INFO("Tool communication connected: '%s' (%s) <-> %s:%u", device_name_.c_str(), slave_name_.c_str(),
                    robot_ip_.c_str(), tcp_port_);
      continue;
    }
    const short rev = fds[3].revents;
    if (state == State::CONNECTED)
    {
      if ((rev & POLLIN) && !readFromRobot(to_tool))
      {
        reconnect("connection closed by robot");
        continue;
      }
      if (rev & (POLLRDHUP | POLLERR | POLLHUP))
      {
        // The robot closed the connection, but data it sent may not have been delivered to the
        // device yet. Report the disconnect right away, but keep delivering that data for a while.
        // After an error, the next round finds out that there is nothing left to deliver.
        state = State::DRAINING;
        drain_deadline = Clock::now() + DRAIN_TIMEOUT;
        setConnected(false);
        URCL_LOG_WARN("Lost tool communication connection to %s:%u (connection closed by robot). Reconnecting...",
                      robot_ip_.c_str(), tcp_port_);
      }
    }
    else if (state == State::DRAINING)
    {
      if (rev & POLLIN)
      {
        if (!readFromRobot(to_tool))
        {
          reconnect("all data delivered");
          continue;
        }
      }
      else if (rev & (POLLERR | POLLHUP))
      {
        reconnect(socketError(sock));
        continue;
      }
      if (Clock::now() >= drain_deadline)
      {
        URCL_LOG_WARN("Dropping data that the robot sent before closing the connection, as '%s' is not read fast "
                      "enough.",
                      device_name_.c_str());
        reconnect("time limit reached");
        continue;
      }
    }

    // --- PTY side ---
    if (fds[1].revents & POLLIN)
    {
      const ssize_t r = ::read(master_fd_, from_tool.data(), from_tool.size());
      if (r > 0 && state == State::CONNECTED)
      {
        size_t written = 0;
        if (!socket_.write(reinterpret_cast<const uint8_t*>(from_tool.data()), static_cast<size_t>(r), written))
        {
          reconnect(socketError(sock));
          continue;
        }
      }
      else if (r > 0 && !discard_reported)
      {
        // Not connected: discard, so that clients do not block on a full PTY buffer. Tell them once
        // per disconnection.
        URCL_LOG_WARN("Discarding data written to '%s' while not connected to the robot.", device_name_.c_str());
        discard_reported = true;
      }
    }
    writeTo(master_fd_, to_tool);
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
