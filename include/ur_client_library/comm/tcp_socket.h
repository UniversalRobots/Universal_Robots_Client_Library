/*
 * Copyright 2019, FZI Forschungszentrum Informatik (refactor)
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

#pragma once
#include <atomic>
#include <chrono>
#include <cstdint>
#include <string>
#include <memory>
#include <mutex>
#include <optional>

#include "ur_client_library/comm/socket_t.h"
#include "ur_client_library/comm/unique_fd.h"

namespace urcl
{
namespace comm
{
/*!
 * \brief State the socket can be in
 */
enum class SocketState
{
  Invalid,         ///< Socket is initialized but was never connected
  Connecting,      ///< A connection is in progress
  Connected,       ///< Socket is connected and ready to use
  LostConnection,  ///< Connection dropped unexpectedly; auto-reconnect is expected to pick it up
  Disconnecting,   ///< A deliberate disconnect() is in progress
  Closed,          ///< Connection to socket got closed
};

const std::string& socketStateToString(SocketState state);

/*!
 * \brief Converts a duration into a timeval as used for socket timeouts.
 *
 * \param duration Duration to convert, keeps microsecond precision
 *
 * \returns The duration split into seconds and microseconds
 */
timeval toTimeval(const std::chrono::microseconds duration);

/*!
 * \brief Settings for the TCP keepalive probes of a TCPSocket.
 *
 * Without keepalive, a connection whose peer disappears without closing it (e.g. a cable is unplugged or the peer is
 * powered off) is only noticed when data is sent. With keepalive, the connection is dropped after
 * idle + count * interval without an answer from the peer.
 */
struct KeepaliveSettings
{
  std::chrono::seconds idle;      ///< Time without traffic before the first probe is sent
  std::chrono::seconds interval;  ///< Time between two probes
  int count;                      ///< Number of unanswered probes after which the connection is dropped
};

/*!
 * \brief Class for TCP socket abstraction
 */
class TCPSocket
{
private:
  using StateGeneration = uint64_t;
  static constexpr StateGeneration STATE_MASK = 0xff;
  static constexpr StateGeneration GENERATION_INCREMENT = STATE_MASK + 1;

  UniqueFd socket_fd_;
  // State and connection generation share one atomic value. This lets a read that failed on an
  // old connection change only that connection's state, rather than a newly reconnected socket.
  std::atomic<StateGeneration> state_generation_;
  std::atomic<SocketState> target_state_;
  std::chrono::milliseconds reconnection_time_;
  bool reconnection_time_modified_deprecated_ = false;
  std::atomic<std::chrono::milliseconds> connect_timeout_;

  void setupOptions();
  static constexpr StateGeneration makeStateGeneration(SocketState state, StateGeneration generation = 0)
  {
    return (generation & ~STATE_MASK) | static_cast<StateGeneration>(state);
  }
  static constexpr SocketState stateFrom(StateGeneration state_generation)
  {
    return static_cast<SocketState>(state_generation & STATE_MASK);
  }
  void setState(SocketState state);
  // Moves the state to Connecting with a new connection generation and stores that value in
  // connection_attempt. Returns false without a state change if a deliberate disconnect() is in
  // effect. In that case, connection_attempt holds the current value, which is not Connecting.
  bool startConnectionAttempt(StateGeneration& connection_attempt);

  // Performs an interruptible, non-blocking connect on an already-created socket.
  // Polls in short slices so that a concurrent disconnect() aborts the attempt
  // promptly on all platforms (POSIX close() of a blocked connect() is reliable,
  // Winsock's is not). Gives up at the deadline and sets timed_out. Restores blocking mode on success.
  bool openInterruptible(socket_t socket_fd, struct sockaddr* address, size_t address_len,
                         const std::chrono::steady_clock::time_point deadline, bool& timed_out);

  bool setupInternal(const std::string& host, const int port, const size_t max_num_tries,
                     const std::chrono::milliseconds reconnection_time, StateGeneration& connection_attempt);

  // Restores a receive timeout saved by ScopedReceiveTimeout. nullptr means that no timeout was set. Neither allocates
  // nor logs, as it runs inside a destructor.
  void restoreReceiveTimeout(std::unique_ptr<timeval> timeout) noexcept;

  // Applies recv_timeout_ to the open socket. Ignores errors instead of logging them, so it is safe in a destructor.
  void applyReceiveTimeoutSilently() noexcept;

protected:
  /*!
   * \brief Atomically moves the target state to `desired`, unless a deliberate disconnect() is in effect.
   *
   * Returns true if the target state was set, false if a deliberate stop is
   * active (in which case the target state is left untouched). This is how the connect/retry machinery
   * updates its in-progress target without ever clobbering a teardown signal.
   */
  bool setTargetStateUnlessStopRequested(SocketState desired);

  /*!
   * \brief Receives data from the socket. read() calls this for each receive.
   *
   * The default implementation calls the platform's recv(). Derived classes can override this,
   * for example to control in a test when a receive returns and what it returns.
   *
   * \param socket_fd Socket to receive from
   * \param buf Buffer to store the received data in
   * \param buf_len Size of the buffer in bytes
   *
   * \returns The number of received bytes, 0 if the peer closed the connection, or -1 on an
   * error. On an error, errno (WSAGetLastError() on Windows) gives the cause.
   */
  virtual ssize_t receive(socket_t socket_fd, uint8_t* buf, const size_t buf_len);

  /*!
   * \brief Query whether there has been a deliberate disconnect() request.
   *
   * True while a deliberate disconnect() is in progress or has completed (the "deliberate-stop
   * set").
   */
  bool isStopRequested() const
  {
    return target_state_ == SocketState::Closed;
  }

  /*!
   * \brief Performs a blocking connect on an already-created socket.
   *
   * This is the platform-native, uninterruptible connect. It is used when the caller has
   * already established that no deliberate disconnect() is in effect, and is willing to block
   * until the connect succeeds or fails. The caller must ensure that the socket is in blocking
   * mode before calling this.
   */
  [[deprecated("Use connect() instead, which is interruptible by a concurrent disconnect()")]]
  static bool open(socket_t socket_fd, struct sockaddr* address, size_t address_len)
  {
    return ::connect(socket_fd, address, static_cast<socklen_t>(address_len)) == 0;
  }

  [[deprecated("Use the public method connect() instead")]]
  bool setup(const std::string& host, const int port, const size_t max_num_tries = 0,
             const std::chrono::milliseconds reconnection_time = DEFAULT_RECONNECTION_TIME)
  {
    return connect(host, port, max_num_tries, reconnection_time);
  }

  std::unique_ptr<timeval> recv_timeout_;

  // Guards keepalive_ and user_timeout_, which are applied by the thread that connects.
  mutable std::mutex options_mutex_;
  std::optional<KeepaliveSettings> keepalive_;
  std::chrono::milliseconds user_timeout_{ 0 };

  void applyKeepalive(bool disable_if_unset);
  void applyUserTimeout();

public:
  /*!
   * \brief Changes the receive timeout of a TCPSocket while it exists and restores the previous one afterwards.
   *
   * Usually created with temporaryReceiveTimeout(). The previous timeout is restored when the guard goes out of
   * scope, including when an exception is thrown. If no receive timeout was set before, the socket has no receive
   * timeout again afterwards.
   *
   * The guard must not outlive the socket it was created for.
   */
  class ScopedReceiveTimeout
  {
  public:
    /*!
     * \brief Sets \p timeout as the receive timeout of \p socket until the guard is destroyed.
     *
     * \param socket Socket whose receive timeout is changed
     * \param timeout Receive timeout to use while the guard exists. 0 means no receive timeout.
     */
    ScopedReceiveTimeout(TCPSocket& socket, const timeval& timeout);
    ScopedReceiveTimeout(ScopedReceiveTimeout&& other) noexcept;
    ScopedReceiveTimeout(const ScopedReceiveTimeout&) = delete;
    ScopedReceiveTimeout& operator=(const ScopedReceiveTimeout&) = delete;
    ScopedReceiveTimeout& operator=(ScopedReceiveTimeout&&) = delete;
    ~ScopedReceiveTimeout();

  private:
    TCPSocket* socket_;
    std::unique_ptr<timeval> previous_;
  };

  static constexpr std::chrono::milliseconds DEFAULT_RECONNECTION_TIME{ 10000 };
  /*!
   * \brief Creates a TCPSocket object
   */
  TCPSocket();
  virtual ~TCPSocket();

  /*!
   * \brief Getter for the state of the socket.
   *
   * \returns Returns the current state of the socket
   */
  SocketState getState()
  {
    return stateFrom(state_generation_.load());
  }

  /*!
   * \brief Getter for the file descriptor of the socket.
   *
   * \returns The file descriptor of the socket
   */
  socket_t getSocketFD()
  {
    return socket_fd_.get();
  }

  /*!
   * \brief Determines the local IP address of the currently configured socket
   *
   * \returns The local IP address of the socket associated to the current file descriptor
   */
  std::string getIP() const;

  /*!
   * \brief Reads one byte from the socket
   *
   * \param[out] character Target buffer
   *
   * \returns True on success, false otherwise
   */
  bool read(char* character);

  /*!
   * \brief Reads data from the socket
   *
   * \param[out] buf Buffer where the data shall be stored
   * \param[in] buf_len Number of bytes allocated for the buffer
   * \param[out] read Number of bytes actually read
   *
   * \returns True on success, false otherwise
   */
  bool read(uint8_t* buf, const size_t buf_len, size_t& read);

  /*!
   * \brief Writes to the socket
   *
   * \param[in] buf Buffer of bytes to write
   * \param[in] buf_len Number of bytes in the buffer
   * \param[out] written Number of bytes actually written
   *
   * \returns True on success, false otherwise. Writing to a connection that the peer has closed
   * returns false and does not raise SIGPIPE.
   */
  bool write(const uint8_t* buf, const size_t buf_len, size_t& written);

  /*!
   * \brief Establishes a connection to the configured host/port.
   *
   * This is the explicit connection setup method. It clears any prior deliberate
   * disconnect() (moving the socket to Connecting) and then attempts to connect, retrying up to
   * max_num_tries times (unlimited when 0).
   *
   * \param host Host to connect to
   * \param port Port to connect to
   * \param max_num_tries Maximum number of connection attempts before failing. Unlimited when 0.
   * \param reconnection_time Time between connection attempts
   *
   * \returns True on success, false if the connection could not be established or was aborted by
   * a concurrent disconnect()
   */
  bool connect(const std::string& host, const int port, const size_t max_num_tries = 0,
               const std::chrono::milliseconds reconnection_time = DEFAULT_RECONNECTION_TIME);

  /*!
   * \brief Reconnects to the configured host/port.
   *
   * This is the explicit reconnection method. It can only be called when the socket is in
   * LostConnection state, and will attempt to reconnect, retrying up to max_num_tries times
   * (unlimited when 0). Thus, when an explicit disconnect() is in effect, this will fail
   * immediately. When a concurrent disconnect() is called while this is in progress, it will abort
   * and return false.
   *
   * \param host Host to connect to
   * \param port Port to connect to
   * \param max_num_tries Maximum number of connection attempts before failing. Unlimited when 0.
   * \param reconnection_time Time between connection attempts
   *
   * \returns True on success, false if the connection could not be established or was aborted by
   * a concurrent disconnect()
   */
  bool reconnect(const std::string& host, const int port, const size_t max_num_tries = 0,
                 const std::chrono::milliseconds reconnection_time = DEFAULT_RECONNECTION_TIME);

  /*!
   * \brief Disconnects the client
   *
   * This overwrites connection attempts. When a deliberate disconnect() has been called, the
   * socket will not execute any connection attempts until it has reached the CLOSED state and
   * connect() is called again.
   */
  void close();

  /*!
   * \brief Alias function for close() to disconnect the client
   */
  void disconnect()
  {
    close();
  }

  /*!
   * \brief Setup Receive timeout used for this socket.
   *
   * \param timeout Timeout used for setting things up
   */
  void setReceiveTimeout(const timeval& timeout);

  /*!
   * \brief Getter for the receive timeout.
   *
   * \returns The timeout last passed to setReceiveTimeout(), or 0 if it was never called. With 0 the socket has no
   * receive timeout, so a read blocks until data arrives or the connection closes.
   */
  timeval getReceiveTimeout() const;

  /*!
   * \brief Sets a receive timeout that only lasts as long as the returned guard exists.
   *
   * Use this for single requests that need a different timeout than usual, e.g. a command that takes a long time to
   * complete. The previous timeout is restored when the guard goes out of scope, also when an exception is thrown.
   *
   * \code
   * {
   *   auto timeout_guard = socket.temporaryReceiveTimeout(timeval{ 180, 0 });
   *   // reads in here use the 180 s timeout
   * }
   * // the previous timeout is active again
   * \endcode
   *
   * \param timeout Receive timeout to use while the guard exists. 0 means no receive timeout.
   *
   * \returns A guard that restores the previous timeout when it is destroyed
   */
  [[nodiscard]] ScopedReceiveTimeout temporaryReceiveTimeout(const timeval& timeout);

  /*!
   * \brief Sets a receive timeout that only lasts as long as the returned guard exists.
   *
   * \param timeout Receive timeout to use while the guard exists. 0 means no receive timeout.
   *
   * \returns A guard that restores the previous timeout when it is destroyed
   */
  [[nodiscard]] ScopedReceiveTimeout temporaryReceiveTimeout(const std::chrono::microseconds timeout);

  /*!
   * \brief Sets the maximum duration of a single connection attempt.
   *
   * An attempt covers all addresses the host resolves to, but not the name resolution. The timeout
   * applies to all following connect() and reconnect() calls.
   *
   * \param connect_timeout Connect timeout, 0 (default) leaves it to the operating system
   *
   * \throws std::invalid_argument if \p connect_timeout is negative
   */
  void setConnectTimeout(const std::chrono::milliseconds connect_timeout);

  /*!
   * \brief Getter for the connect timeout.
   *
   * \returns The connect timeout, 0 if disabled
   */
  std::chrono::milliseconds getConnectTimeout() const
  {
    return connect_timeout_;
  }

  /*!
   * \brief Enables TCP keepalive probes.
   *
   * The settings apply to all following connect() and reconnect() calls and, if the socket is connected, also to
   * the current connection. If the platform does not support setting one of the values, a warning is logged and the
   * system default is used for it.
   *
   * \param settings Keepalive settings, all values must be positive
   *
   * \throws std::invalid_argument if a value in \p settings is not positive
   */
  void setKeepalive(const KeepaliveSettings& settings);

  /*!
   * \brief Disables TCP keepalive probes, which is the default.
   *
   * Applies to all following connections and, if the socket is connected, also to the current connection.
   */
  void disableKeepalive();

  /*!
   * \brief Getter for the keepalive settings.
   *
   * \returns The settings passed to setKeepalive(), or an empty optional if keepalive is disabled
   */
  std::optional<KeepaliveSettings> getKeepalive() const;

  /*!
   * \brief Sets how long sent data may remain unacknowledged before the connection is dropped (TCP_USER_TIMEOUT).
   *
   * Without it, a connection to a peer that stopped answering is only dropped after the TCP retransmissions are
   * exhausted, which takes about 15 minutes on Linux. During that time, write() blocks once the send buffer is
   * full. The timeout also limits how long keepalive probes may stay unanswered.
   *
   * The timeout applies to all following connect() and reconnect() calls and, if the socket is connected, also to
   * the current connection. It is only supported on Linux; on other platforms a warning is logged when a non-zero
   * timeout is applied.
   *
   * \param user_timeout Timeout, 0 (default) leaves it to the operating system
   *
   * \throws std::invalid_argument if \p user_timeout is negative or too large
   */
  void setUserTimeout(const std::chrono::milliseconds user_timeout);

  /*!
   * \brief Getter for the user timeout.
   *
   * \returns The user timeout, 0 if it is left to the operating system
   */
  std::chrono::milliseconds getUserTimeout() const;

  /*!
   * \brief Set reconnection time, if the server is unavailable during connection this will set the time before
   * trying connect to the server again.
   *
   * \param reconnection_time time in between connection attempts to the server
   */
  [[deprecated("Reconnection time is passed to setup directly now.")]] void
  setReconnectionTime(const std::chrono::milliseconds reconnection_time);
};
}  // namespace comm
}  // namespace urcl
