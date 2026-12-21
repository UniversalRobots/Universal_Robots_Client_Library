/*
 * Copyright 2019, FZI Forschungszentrum Informatik (refactor)
 *
 * Copyright 2017, 2018 Jarek Potiuk (low bandwidth trajectory follower)
 *
 * Copyright 2017, 2018 Simon Rasmussen (refactor)
 *
 * Copyright 2015, 2016 Thomas Timm Andersen (original version)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <algorithm>
#include <climits>
#include <chrono>
#include <cstring>
#include <sstream>
#include <stdexcept>
#include <thread>
#include "ur_client_library/comm/socket_t.h"

#ifndef _WIN32
#  include <arpa/inet.h>
#  include <fcntl.h>
#  include <netinet/tcp.h>
#  include <poll.h>
#endif

#include "ur_client_library/log.h"
#include "ur_client_library/comm/tcp_socket.h"

namespace urcl
{
namespace comm
{

const std::string& socketStateToString(SocketState state)
{
  switch (state)
  {
    case SocketState::Invalid:
    {
      static const std::string invalid_state = "Invalid";
      return invalid_state;
    }
    case SocketState::Connecting:
    {
      static const std::string connecting_state = "Connecting";
      return connecting_state;
    }
    case SocketState::Connected:
    {
      static const std::string connected_state = "Connected";
      return connected_state;
    }
    case SocketState::LostConnection:
    {
      static const std::string lost_connection_state = "LostConnection";
      return lost_connection_state;
    }
    case SocketState::Disconnecting:
    {
      static const std::string disconnecting_state = "Disconnecting";
      return disconnecting_state;
    }
    case SocketState::Closed:
    {
      static const std::string closed_state = "Closed";
      return closed_state;
    }
  }
  throw std::invalid_argument("Unknown socket state");
}

namespace
{
// Time slice used while waiting for a non-blocking connect to resolve. Kept short so a
// concurrent disconnect() aborts the wait promptly even if closing the socket does not
// itself wake the wait (as is the case on Windows).
constexpr int CONNECT_POLL_SLICE_MS = 100;

// Toggle the blocking mode of a socket. Returns true on success.
bool setSocketBlocking(socket_t socket_fd, bool blocking)
{
#ifdef _WIN32
  u_long mode = blocking ? 0 : 1;
  return ::ioctlsocket(socket_fd, FIONBIO, &mode) == 0;
#else
  int flags = ::fcntl(socket_fd, F_GETFL, 0);
  if (flags < 0)
  {
    return false;
  }
  flags = blocking ? (flags & ~O_NONBLOCK) : (flags | O_NONBLOCK);
  return ::fcntl(socket_fd, F_SETFL, flags) == 0;
#endif
}

// True if the last connect() call indicated that the connection is being established
// asynchronously (the expected result for a non-blocking socket).
bool connectInProgress()
{
#ifdef _WIN32
  return ::WSAGetLastError() == WSAEWOULDBLOCK;
#else
  return errno == EINPROGRESS;
#endif
}

// A timeout of 0 or one too large to represent means no deadline.
std::chrono::steady_clock::time_point connectDeadline(const std::chrono::milliseconds connect_timeout)
{
  const auto now = std::chrono::steady_clock::now();
  const auto max_timeout =
      std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::time_point::max() - now);
  if (connect_timeout <= std::chrono::milliseconds::zero() || connect_timeout >= max_timeout)
  {
    return std::chrono::steady_clock::time_point::max();
  }
  return now + connect_timeout;
}

// Waits up to timeout_ms for the socket to become writable (connect resolved).
// Returns >0 if the socket is ready/has an event, 0 on timeout, <0 on error.
//
// poll() is used on both platforms (WSAPoll() on Windows). It avoids select()'s FD_SETSIZE
// limitation entirely and keeps a single mental model. On Windows this relies on the WSAPoll
// connect-failure fix introduced in Windows 10 version 2004 / Windows Server 2019: a failed
// non-blocking connect is reported as (POLLHUP | POLLERR | POLLWRNORM). The caller treats any
// returned event as "connect resolved" and consults SO_ERROR for the actual outcome, so it does
// not depend on which particular revents flag is set.
int waitForSocketWritable(socket_t socket_fd, int timeout_ms)
{
#ifdef _WIN32
  WSAPOLLFD pfd;
  pfd.fd = socket_fd;
  pfd.events = POLLWRNORM;  // == POLLOUT
  pfd.revents = 0;
  return ::WSAPoll(&pfd, 1, timeout_ms);
#else
  struct pollfd pfd;
  pfd.fd = socket_fd;
  pfd.events = POLLOUT;
  pfd.revents = 0;
  return ::poll(&pfd, 1, timeout_ms);
#endif
}
}  // namespace
TCPSocket::TCPSocket()
  : state_generation_(makeStateGeneration(SocketState::Invalid))
  , target_state_(SocketState::Invalid)
  , reconnection_time_(std::chrono::seconds(10))
  , connect_timeout_(std::chrono::milliseconds::zero())
{
#ifdef _WIN32
  WSAData data;
  ::WSAStartup(MAKEWORD(1, 1), &data);
#endif  // _WIN32
}
TCPSocket::~TCPSocket()
{
  close();
}

void TCPSocket::setState(SocketState state)
{
  StateGeneration current = state_generation_.load();
  while (!state_generation_.compare_exchange_weak(current, makeStateGeneration(state, current)))
  {
  }
}

bool TCPSocket::startConnectionAttempt(StateGeneration& connection_attempt)
{
  connection_attempt = state_generation_.load();
  // close() sets the target state to Closed before it changes the state. Thus, if close() runs
  // concurrently, either this loop sees the stop request, or close() changes the state after this
  // loop wrote Connecting. A deliberate close can not be replaced by a new connection attempt.
  while (!isStopRequested())
  {
    const StateGeneration connecting =
        makeStateGeneration(SocketState::Connecting, connection_attempt + GENERATION_INCREMENT);
    if (state_generation_.compare_exchange_weak(connection_attempt, connecting))
    {
      connection_attempt = connecting;
      return true;
    }
  }
  return false;
}

void TCPSocket::setupOptions()
{
  constexpr int flag = 1;
  setSocketOptionAndWarnOnError(socket_fd_.get(), IPPROTO_TCP, TCP_NODELAY, &flag, sizeof(flag), "TCP_NODELAY");

  // macOS does not have TCP_QUICKACK
#ifdef TCP_QUICKACK
  setSocketOptionAndWarnOnError(socket_fd_.get(), IPPROTO_TCP, TCP_QUICKACK, &flag, sizeof(flag), "TCP_QUICKACK");
#endif

  // Writing to a connection that the peer has closed must not raise SIGPIPE, which terminates the
  // process by default. Where MSG_NOSIGNAL is not available (macOS), this is a socket option.
#ifdef SO_NOSIGPIPE
  setSocketOptionAndWarnOnError(socket_fd_.get(), SOL_SOCKET, SO_NOSIGPIPE, &flag, sizeof(flag), "SO_NOSIGPIPE");
#endif

  applyKeepalive(false);
  applyUserTimeout();

  if (recv_timeout_ != nullptr)
  {
#ifdef _WIN32
    DWORD value = recv_timeout_->tv_sec * 1000;
    value += recv_timeout_->tv_usec / 1000;
    setSocketOptionAndWarnOnError(socket_fd_.get(), SOL_SOCKET, SO_RCVTIMEO, &value, sizeof(value), "SO_RCVTIMEO");
#else
    setSocketOptionAndWarnOnError(socket_fd_.get(), SOL_SOCKET, SO_RCVTIMEO, recv_timeout_.get(), sizeof(timeval),
                                  "SO_RCVTIMEO");
#endif
  }
}

bool TCPSocket::openInterruptible(socket_t socket_fd, struct sockaddr* address, size_t address_len,
                                  const std::chrono::steady_clock::time_point deadline, bool& timed_out)
{
  timed_out = false;
  if (!setSocketBlocking(socket_fd, false))
  {
    return false;
  }

  int connect_res = ::connect(socket_fd, address, static_cast<socklen_t>(address_len));
  bool connected = false;
  if (connect_res == 0)
  {
    // Connected immediately (common for loopback).
    connected = true;
  }
  else if (connectInProgress())
  {
    // Poll in short slices until the connect resolves, the deadline or the OS connect timeout expires,
    // or a concurrent disconnect() asks us to abort.
    while (true)
    {
      if (isStopRequested())
      {
        return false;
      }
      // Round up to never give up before the deadline.
      const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
      if (remaining <= std::chrono::milliseconds::zero())
      {
        timed_out = true;
        return false;
      }
      const int slice_ms =
          static_cast<int>(std::min<std::chrono::milliseconds::rep>(remaining.count(), CONNECT_POLL_SLICE_MS));
      int ready = waitForSocketWritable(socket_fd, slice_ms);
      if (ready < 0)
      {
        // poll() error (e.g. the fd was closed by disconnect()).
        return false;
      }
      if (ready == 0)
      {
        // Timeout slice elapsed without the connect resolving: re-check stop and keep waiting.
        continue;
      }
      // The socket reported an event: query SO_ERROR to find out whether the connect succeeded.
      int so_error = 0;
      socklen_t len = sizeof(so_error);
      if (::getsockopt(socket_fd, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&so_error), &len) < 0)
      {
        return false;
      }
      connected = (so_error == 0);
      break;
    }
  }
  else
  {
    // Immediate, permanent failure (e.g. connection refused).
    connected = false;
  }

  if (connected && !setSocketBlocking(socket_fd, true))
  {
    // Could not restore blocking mode; treat the connection as failed.
    return false;
  }
  return connected;
}

bool TCPSocket::setupInternal(const std::string& host, const int port, const size_t max_num_tries,
                              const std::chrono::milliseconds reconnection_time, StateGeneration& connection_attempt)
{
  // This can be removed once we remove the setReconnectionTime() method
  auto reconnection_time_resolved = reconnection_time;
  if (reconnection_time_modified_deprecated_)
  {
    URCL_LOG_WARN("TCPSocket::setupInternal(): Reconnection time was modified using `setReconnectionTime()` which is "
                  "deprecated. Please change your code to set reconnection_time through the `(re)connect()` method "
                  "directly. The value passed to this function will be ignored.");
    reconnection_time_resolved = reconnection_time_;
  }

  connection_attempt = state_generation_.load();
  if (stateFrom(connection_attempt) == SocketState::Connected)
    return false;

  if (!startConnectionAttempt(connection_attempt))
    return false;

  URCL_LOG_DEBUG("Setting up connection: %s:%d", host.c_str(), port);

  const std::chrono::milliseconds connect_timeout = connect_timeout_;

  const char* host_name = host.empty() ? nullptr : host.c_str();
  std::string service = std::to_string(port);
  struct addrinfo hints, *result;
  std::memset(&hints, 0, sizeof(hints));

  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  hints.ai_flags = AI_PASSIVE;

  size_t connect_counter = 0;
  bool connected = false;
  while (!connected)
  {
    if (isStopRequested())
      return false;

    if (getaddrinfo(host_name, service.c_str(), &hints, &result) != 0)
    {
      URCL_LOG_ERROR("Failed to get address for %s:%d", host.c_str(), port);
      return false;
    }
    const auto deadline = connectDeadline(connect_timeout);
    bool timed_out = false;
    // loop through the list of addresses until we find one that's connectable
    for (struct addrinfo* p = result; p != nullptr && std::chrono::steady_clock::now() < deadline; p = p->ai_next)
    {
      socket_fd_.reset(::socket(p->ai_family, p->ai_socktype, p->ai_protocol));

      if (socket_fd_.get() != -1 && openInterruptible(socket_fd_.get(), p->ai_addr, p->ai_addrlen, deadline, timed_out))
      {
        connected = true;
        break;
      }

      // Close right away, so a timed-out request cannot still be accepted during the back-off.
      socket_fd_.reset();

      if (isStopRequested())
      {
        freeaddrinfo(result);
        return false;
      }
    }

    freeaddrinfo(result);

    if (!connected && timed_out)
    {
      URCL_LOG_INFO("Connection attempt to %s:%d timed out after %lld ms", host.c_str(), port,
                    static_cast<long long>(connect_timeout.count()));
    }

    if (!connected)
    {
      if (++connect_counter >= max_num_tries && max_num_tries > 0)
      {
        URCL_LOG_ERROR("Failed to establish connection for %s:%d after %d tries", host.c_str(), port, max_num_tries);
        socket_fd_.reset();
        return false;
      }
      else
      {
        std::stringstream ss;
        ss << "Failed to connect to robot on IP " << host_name << ":" << port
           << ". Please check that the robot is booted and reachable on " << host_name << ". Retrying in "
           << std::chrono::duration_cast<std::chrono::duration<float>>(reconnection_time_resolved).count()
           << " seconds.";
        URCL_LOG_ERROR("%s", ss.str().c_str());
        // Sleep in short slices so that a concurrent disconnect() (e.g. from ~RTDEClient or
        // ~PrimaryClient before joining the reconnect thread) can interrupt the back-off promptly.
        const auto sleep_slice = std::chrono::milliseconds(100);
        for (auto slept = std::chrono::milliseconds(0); slept < reconnection_time_resolved && !isStopRequested();
             slept += sleep_slice)
        {
          std::this_thread::sleep_for(sleep_slice);
        }
        if (isStopRequested())
        {
          socket_fd_.reset();
          return false;
        }
      }
    }
  }
  setupOptions();
  // Mark Connected only if no deliberate disconnect() slipped in while we were finishing up; a late
  // disconnect() must win so we do not advertise a usable socket that was just torn down.
  StateGeneration expected = connection_attempt;
  if (!state_generation_.compare_exchange_strong(expected,
                                                 makeStateGeneration(SocketState::Connected, connection_attempt)))
  {
    close();
    return false;
  }
  URCL_LOG_DEBUG("Connection established for %s:%d", host.c_str(), port);
  return connected;
}

bool TCPSocket::connect(const std::string& host, const int port, const size_t max_num_tries,
                        const std::chrono::milliseconds reconnection_time)
{
  if (getState() == SocketState::Connected)
  {
    URCL_LOG_ERROR("Connect called on a socket that is already connected");
    return false;
  }
  target_state_ = SocketState::Connected;
  StateGeneration connection_attempt;
  if (!setupInternal(host, port, max_num_tries, reconnection_time, connection_attempt))
  {
    disconnect();
    return false;
  }
  return true;
}

bool TCPSocket::reconnect(const std::string& host, const int port, const size_t max_num_tries,
                          const std::chrono::milliseconds reconnection_time)
{
  if (getState() != SocketState::LostConnection)
  {
    URCL_LOG_ERROR("Reconnect called on a socket that is not in LostConnection state");
    return false;
  }
  if (!setTargetStateUnlessStopRequested(SocketState::Connected))
  {
    return false;
  }
  StateGeneration connection_attempt;
  if (!setupInternal(host, port, max_num_tries, reconnection_time, connection_attempt))
  {
    // Only the connection attempt that this call started goes back to LostConnection, so that a
    // later reconnect() is possible. If setupInternal() did not start an attempt, connection_attempt
    // is not Connecting. If close() ran during the attempt, the state is not this exact value.
    if (stateFrom(connection_attempt) == SocketState::Connecting)
    {
      StateGeneration expected = connection_attempt;
      state_generation_.compare_exchange_strong(expected,
                                                makeStateGeneration(SocketState::LostConnection, connection_attempt));
    }
    return false;
  }
  return true;
}

bool TCPSocket::setTargetStateUnlessStopRequested(SocketState desired)
{
  SocketState current_target = target_state_.load();
  if (current_target == desired)
  {
    return true;  // already tracking target
  }

  // Lock-free compare-and-swap: move target_state_ to `desired` unless a deliberate disconnect()
  // (target state Closed) is in effect. This is not an unbounded spin: each iteration
  // either succeeds, or observes that another thread changed target_state_ and re-evaluates. We use
  // compare_exchange_strong so there are no spurious retries; the loop can only re-iterate when a
  // concurrent writer genuinely changed target_state_, and the only such writers (a racing disconnect(),
  // or a paired close()) make a bounded number of writes, so it terminates promptly.
  while (target_state_ != SocketState::Closed)
  {
    if (target_state_.compare_exchange_strong(current_target, desired))
    {
      return true;  // successfully moved to `desired`
    }
  }
  return false;  // a deliberate disconnect() is in effect; target_state_ left untouched
}

void TCPSocket::close()
{
  if (getState() != SocketState::Closed)
  {
    // closing overwrites everything, so we do not need to check for stopRequested() here
    target_state_ = SocketState::Closed;
    setState(SocketState::Disconnecting);
  }
  socket_fd_.reset();
  setState(SocketState::Closed);
}

std::string TCPSocket::getIP() const
{
  sockaddr_in name;
  socklen_t len = sizeof(name);
  int res = ::getsockname(socket_fd_.get(), (sockaddr*)&name, &len);

  if (res < 0)
  {
    URCL_LOG_ERROR("Could not get local IP");
    return std::string();
  }

  char buf[128];
  inet_ntop(AF_INET, &name.sin_addr, buf, sizeof(buf));
  return std::string(buf);
}

bool TCPSocket::read(char* character)
{
  size_t read_chars;
  // It's inefficient, but in our case we read very small messages
  // and the overhead connected with reading character by character is
  // negligible - adding buffering would complicate the code needlessly.
  return read((uint8_t*)character, 1, read_chars);
}

bool TCPSocket::read(uint8_t* buf, const size_t buf_len, size_t& read)
{
  read = 0;

  const StateGeneration read_state = state_generation_.load();
  if (stateFrom(read_state) != SocketState::Connected)
    return false;

  const auto mark_lost_connection = [this, read_state]() {
    // Only the exact connection on which recv() started may be marked lost. A concurrent close()
    // changes the state, and a reconnect changes the generation, so neither can be overwritten by
    // this read's stale result.
    StateGeneration expected = read_state;
    state_generation_.compare_exchange_strong(expected, makeStateGeneration(SocketState::LostConnection, read_state));
  };

  ssize_t res = receive(socket_fd_.get(), buf, buf_len);

  if (res == 0)
  {
    mark_lost_connection();
    return false;
  }
  else if (res < 0)
  {
    res = 0;
#ifdef _WIN32
    int code = ::WSAGetLastError();
    if (code != WSAETIMEDOUT && code != WSAEWOULDBLOCK)
    {
      mark_lost_connection();
    }
#else
    if (!(errno == EAGAIN || errno == EWOULDBLOCK))
    {
      // any permanent error should be detected early
      mark_lost_connection();
    }
#endif
    return false;
  }

  read = static_cast<size_t>(res);
  return true;
}

ssize_t TCPSocket::receive(socket_t socket_fd, uint8_t* buf, const size_t buf_len)
{
#ifdef _WIN32
  return ::recv(socket_fd, reinterpret_cast<char*>(buf), static_cast<const socklen_t>(buf_len), 0);
#else
  return ::recv(socket_fd, buf, buf_len, 0);
#endif
}

bool TCPSocket::write(const uint8_t* buf, const size_t buf_len, size_t& written)
{
  written = 0;

  if (getState() != SocketState::Connected)
  {
    URCL_LOG_ERROR("Attempt to write on a non-connected socket");
    return false;
  }

  size_t remaining = buf_len;

  // handle partial sends
  while (written < buf_len)
  {
    // MSG_NOSIGNAL: report a connection closed by the peer as an error instead of raising SIGPIPE.
    ssize_t sent = ::send(socket_fd_.get(), reinterpret_cast<const char*>(buf + written),
                          static_cast<socklen_t>(remaining), MSG_NOSIGNAL);

    if (sent <= 0)
    {
      URCL_LOG_ERROR("Sending data through socket failed.");
      return false;
    }

    written += static_cast<size_t>(sent);
    remaining -= sent;
  }

  return true;
}

void TCPSocket::setReceiveTimeout(const timeval& timeout)
{
  recv_timeout_.reset(new timeval(timeout));

  if (getState() == SocketState::Connected)
  {
    setupOptions();
  }
}

timeval TCPSocket::getReceiveTimeout() const
{
  if (recv_timeout_ == nullptr)
  {
    return timeval{ 0, 0 };
  }
  return *recv_timeout_;
}

timeval toTimeval(const std::chrono::microseconds duration)
{
  const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(duration);
  timeval tv;
  tv.tv_sec = static_cast<decltype(tv.tv_sec)>(seconds.count());
  tv.tv_usec = static_cast<decltype(tv.tv_usec)>((duration - seconds).count());
  return tv;
}

TCPSocket::ScopedReceiveTimeout TCPSocket::temporaryReceiveTimeout(const timeval& timeout)
{
  return ScopedReceiveTimeout(*this, timeout);
}

TCPSocket::ScopedReceiveTimeout TCPSocket::temporaryReceiveTimeout(const std::chrono::microseconds timeout)
{
  return ScopedReceiveTimeout(*this, toTimeval(timeout));
}

void TCPSocket::applyReceiveTimeoutSilently() noexcept
{
  if (recv_timeout_ == nullptr)
  {
    return;
  }
#ifdef _WIN32
  DWORD value = recv_timeout_->tv_sec * 1000;
  value += recv_timeout_->tv_usec / 1000;
  ur_setsockopt(socket_fd_.get(), SOL_SOCKET, SO_RCVTIMEO, &value, sizeof(value));
#else
  ur_setsockopt(socket_fd_.get(), SOL_SOCKET, SO_RCVTIMEO, recv_timeout_.get(), sizeof(timeval));
#endif
}

void TCPSocket::restoreReceiveTimeout(std::unique_ptr<timeval> timeout) noexcept
{
  // The guard always set a timeout, so recv_timeout_ holds an allocation that can be reused or handed over.
  const bool had_timeout = timeout != nullptr;
  if (had_timeout)
  {
    recv_timeout_ = std::move(timeout);
  }
  else if (recv_timeout_ != nullptr)
  {
    // A zero timeout removes the timeout from an open socket.
    *recv_timeout_ = timeval{ 0, 0 };
  }

  if (getState() == SocketState::Connected)
  {
    applyReceiveTimeoutSilently();
  }
  if (!had_timeout)
  {
    // Afterwards the socket is in the same state as one that never had a timeout set.
    recv_timeout_.reset();
  }
}

TCPSocket::ScopedReceiveTimeout::ScopedReceiveTimeout(TCPSocket& socket, const timeval& timeout) : socket_(&socket)
{
  if (socket.recv_timeout_ != nullptr)
  {
    previous_ = std::make_unique<timeval>(*socket.recv_timeout_);
  }
  try
  {
    socket.setReceiveTimeout(timeout);
  }
  catch (...)
  {
    socket.restoreReceiveTimeout(std::move(previous_));
    throw;
  }
}

TCPSocket::ScopedReceiveTimeout::ScopedReceiveTimeout(ScopedReceiveTimeout&& other) noexcept
  : socket_(other.socket_), previous_(std::move(other.previous_))
{
  other.socket_ = nullptr;
}

TCPSocket::ScopedReceiveTimeout::~ScopedReceiveTimeout()
{
  if (socket_ != nullptr)
  {
    socket_->restoreReceiveTimeout(std::move(previous_));
  }
}

void TCPSocket::setConnectTimeout(const std::chrono::milliseconds connect_timeout)
{
  if (connect_timeout < std::chrono::milliseconds::zero())
  {
    throw std::invalid_argument("Connect timeout must not be negative, got " + std::to_string(connect_timeout.count()) +
                                " ms");
  }
  connect_timeout_ = connect_timeout;
}

// Keepalive options are named differently across platforms: macOS calls the idle time TCP_KEEPALIVE.
#if defined(TCP_KEEPIDLE)
#  define URCL_TCP_KEEPIDLE TCP_KEEPIDLE
#elif defined(TCP_KEEPALIVE)
#  define URCL_TCP_KEEPIDLE TCP_KEEPALIVE
#endif

void TCPSocket::applyKeepalive(bool disable_if_unset)
{
  std::optional<KeepaliveSettings> keepalive;
  {
    std::lock_guard<std::mutex> lock(options_mutex_);
    keepalive = keepalive_;
  }
  if (!keepalive)
  {
    if (disable_if_unset)
    {
      constexpr int off = 0;
      setSocketOptionAndWarnOnError(socket_fd_.get(), SOL_SOCKET, SO_KEEPALIVE, &off, sizeof(off), "SO_KEEPALIVE");
    }
    return;
  }

  constexpr int on = 1;
  setSocketOptionAndWarnOnError(socket_fd_.get(), SOL_SOCKET, SO_KEEPALIVE, &on, sizeof(on), "SO_KEEPALIVE");
#ifdef URCL_TCP_KEEPIDLE
  const int idle = static_cast<int>(keepalive->idle.count());
  setSocketOptionAndWarnOnError(socket_fd_.get(), IPPROTO_TCP, URCL_TCP_KEEPIDLE, &idle, sizeof(idle), "TCP_KEEPIDLE");
#else
  URCL_LOG_WARN("Setting the keepalive idle time is not supported on this platform, using the system default.");
#endif
#ifdef TCP_KEEPINTVL
  const int interval = static_cast<int>(keepalive->interval.count());
  setSocketOptionAndWarnOnError(socket_fd_.get(), IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof(interval),
                                "TCP_KEEPINTVL");
#else
  URCL_LOG_WARN("Setting the keepalive interval is not supported on this platform, using the system default.");
#endif
#ifdef TCP_KEEPCNT
  const int count = keepalive->count;
  setSocketOptionAndWarnOnError(socket_fd_.get(), IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof(count), "TCP_KEEPCNT");
#else
  URCL_LOG_WARN("Setting the keepalive probe count is not supported on this platform, using the system default.");
#endif
}

void TCPSocket::applyUserTimeout()
{
  std::chrono::milliseconds user_timeout;
  {
    std::lock_guard<std::mutex> lock(options_mutex_);
    user_timeout = user_timeout_;
  }
#ifdef TCP_USER_TIMEOUT
  // Applied also when it is 0, so that resetting it on a connected socket takes effect.
  const unsigned int value = static_cast<unsigned int>(user_timeout.count());
  setSocketOptionAndWarnOnError(socket_fd_.get(), IPPROTO_TCP, TCP_USER_TIMEOUT, &value, sizeof(value),
                                "TCP_USER_TIMEOUT");
#else
  if (user_timeout > std::chrono::milliseconds::zero())
  {
    URCL_LOG_WARN("TCP_USER_TIMEOUT is not supported on this platform, using the system default.");
  }
#endif
}

void TCPSocket::setKeepalive(const KeepaliveSettings& settings)
{
  const auto valid_seconds = [](const std::chrono::seconds value) {
    return value > std::chrono::seconds::zero() && value.count() <= INT_MAX;
  };
  if (!valid_seconds(settings.idle) || !valid_seconds(settings.interval) || settings.count <= 0)
  {
    throw std::invalid_argument(
        "Keepalive settings must be positive, got idle " + std::to_string(settings.idle.count()) + " s, interval " +
        std::to_string(settings.interval.count()) + " s, count " + std::to_string(settings.count));
  }
  {
    std::lock_guard<std::mutex> lock(options_mutex_);
    keepalive_ = settings;
  }
  if (getState() == SocketState::Connected)
  {
    applyKeepalive(true);
  }
}

void TCPSocket::disableKeepalive()
{
  {
    std::lock_guard<std::mutex> lock(options_mutex_);
    keepalive_.reset();
  }
  if (getState() == SocketState::Connected)
  {
    applyKeepalive(true);
  }
}

std::optional<KeepaliveSettings> TCPSocket::getKeepalive() const
{
  std::lock_guard<std::mutex> lock(options_mutex_);
  return keepalive_;
}

void TCPSocket::setUserTimeout(const std::chrono::milliseconds user_timeout)
{
  if (user_timeout < std::chrono::milliseconds::zero() || user_timeout.count() > UINT_MAX)
  {
    throw std::invalid_argument("User timeout must be between 0 and " + std::to_string(UINT_MAX) + " ms, got " +
                                std::to_string(user_timeout.count()) + " ms");
  }
  {
    std::lock_guard<std::mutex> lock(options_mutex_);
    user_timeout_ = user_timeout;
  }
  if (getState() == SocketState::Connected)
  {
    applyUserTimeout();
  }
}

std::chrono::milliseconds TCPSocket::getUserTimeout() const
{
  std::lock_guard<std::mutex> lock(options_mutex_);
  return user_timeout_;
}

void TCPSocket::setReconnectionTime(const std::chrono::milliseconds reconnection_time)
{
  URCL_LOG_ERROR("Calling setReconnectionTime is deprecated. Reconnection timeout is passed to the setup method "
                 "directly.");
  reconnection_time_ = reconnection_time;
  reconnection_time_modified_deprecated_ = true;
}

}  // namespace comm
}  // namespace urcl
