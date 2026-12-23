// -- BEGIN LICENSE BLOCK ----------------------------------------------
// Copyright 2022 Universal Robots A/S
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

#include <gtest/gtest.h>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include "test_utils.h"

#include <ur_client_library/comm/tcp_socket.h>
#include <ur_client_library/comm/tcp_server.h>
#include "ur_client_library/types.h"

#ifdef __linux__
#  include <dirent.h>
#  include <unistd.h>
#endif

#ifndef _WIN32
#  include <arpa/inet.h>
#  include <netinet/in.h>
#  include <netinet/tcp.h>
#  include <sys/socket.h>
#  include <csignal>
#endif

using namespace urcl;

#ifdef __linux__
namespace
{
// Counts the process' currently open file descriptors by listing /proc/self/fd. The transient
// descriptor opened for the directory itself is present in every measurement, so it cancels out
// when comparing a before/after count.
size_t countOpenFds()
{
  DIR* dir = ::opendir("/proc/self/fd");
  EXPECT_NE(dir, nullptr) << "Could not open /proc/self/fd";
  if (dir == nullptr)
  {
    return 0;
  }
  size_t count = 0;
  while (struct dirent* entry = ::readdir(dir))
  {
    if (std::string(entry->d_name) == "." || std::string(entry->d_name) == "..")
    {
      continue;
    }
    ++count;
  }
  ::closedir(dir);
  return count;
}
}  // namespace
#endif  // __linux__

class TCPSocketTest : public ::testing::Test
{
protected:
  void SetUp()
  {
    server_.reset(new TestableTcpServer(0));
    server_->start();
    port_ = server_->getPort();

    client_.reset(new Client(port_));
  }

  void TearDown()
  {
    server_.reset();
    client_.reset();
  }

  class Client : public comm::TCPSocket
  {
  public:
    Client(int port, const std::string& ip = "127.0.0.1")
    {
      port_ = port;
      ip_ = ip;
    }

    bool connect(const size_t max_num_tries = 0,
                 const std::chrono::milliseconds reconnection_time = std::chrono::seconds(10))
    {
      return TCPSocket::connect(ip_, port_, max_num_tries, reconnection_time);
    }

    bool reconnect(const size_t max_num_tries = 0,
                   const std::chrono::milliseconds reconnection_time = std::chrono::seconds(10))
    {
      return TCPSocket::reconnect(ip_, port_, max_num_tries, reconnection_time);
    }

    bool reconnectTo(const std::string& ip, const int port, const size_t max_num_tries = 0,
                     const std::chrono::milliseconds reconnection_time = std::chrono::seconds(10))
    {
      return TCPSocket::reconnect(ip, port, max_num_tries, reconnection_time);
    }

    bool setTargetStateUnlessStopRequested(comm::SocketState desired)
    {
      URCL_LOG_INFO("Setting target state to %s", socketStateToString(desired).c_str());
      return TCPSocket::setTargetStateUnlessStopRequested(desired);
    }

    bool isStopRequested() const
    {
      return TCPSocket::isStopRequested();
    }

    void printState()
    {
      comm::SocketState state = getState();
      std::string state_str = socketStateToString(state);
      std::cout << "Client state: " << state_str << ", stop_requested: " << std::boolalpha << isStopRequested()
                << std::endl;
    }

    void disconnect()
    {
      TCPSocket::close();
    }

    void setupClientBeforeServer(const size_t max_num_tries = 0,
                                 const std::chrono::milliseconds reconnection_time = std::chrono::seconds(10))
    {
      done_setting_up_client_ = false;
      client_setup_thread_ = std::thread(&Client::setupClient, this, port_, max_num_tries, reconnection_time);
    }

    bool waitForClientSetupThread()
    {
      unsigned int max_count = 50;
      unsigned int count = 0;
      while (count < max_count)
      {
        if (done_setting_up_client_)
        {
          client_setup_thread_.join();
          return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        count++;
      }
      client_setup_thread_.detach();
      return false;
    }

  private:
    std::thread client_setup_thread_;
    int port_;
    std::string ip_;
    bool done_setting_up_client_;

    void setupClient(int port, const size_t max_num_tries = 0,
                     std::chrono::milliseconds reconnection_time = std::chrono::seconds(10))
    {
      std::string ip = "127.0.0.1";
      TCPSocket::connect(ip, port, max_num_tries, reconnection_time);
      done_setting_up_client_ = true;
    }
  };

  // Client whose receive() blocks until the test releases it. With this, a test can change the socket while a read
  // is pending in receive(), and select what that receive returns.
  class GatedReceiveClient : public Client
  {
  public:
    using Client::Client;

    // Waits until a read is pending in receive().
    bool waitForPendingReceive(const std::chrono::milliseconds timeout = std::chrono::seconds(1))
    {
      std::unique_lock<std::mutex> lock(mutex_);
      return cv_.wait_for(lock, timeout, [this]() { return receive_pending_; });
    }

    // Lets the pending receive return `result`. If `result` is negative, the receive also sets an error that marks
    // the socket as unusable, as a receive on a closed descriptor does.
    void releaseReceive(const ssize_t result)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      result_ = result;
      released_ = true;
      cv_.notify_all();
    }

  protected:
    ssize_t receive(socket_t /*socket_fd*/, uint8_t* /*buf*/, const size_t /*buf_len*/) override
    {
      std::unique_lock<std::mutex> lock(mutex_);
      receive_pending_ = true;
      cv_.notify_all();
      // The timeout only prevents a hang if a test fails before it releases the receive.
      cv_.wait_for(lock, std::chrono::seconds(5), [this]() { return released_; });
      if (result_ < 0)
      {
#ifdef _WIN32
        ::WSASetLastError(WSAENOTSOCK);
#else
        errno = EBADF;
#endif
      }
      return result_;
    }

  private:
    std::mutex mutex_;
    std::condition_variable cv_;
    bool receive_pending_ = false;
    bool released_ = false;
    ssize_t result_ = -1;
  };

  // Closes the client while a read is pending in receive(), then lets that receive return `receive_result`.
  void disconnectDuringPendingRead(const ssize_t receive_result)
  {
    GatedReceiveClient client(port_);
    ASSERT_TRUE(client.connect());
    ASSERT_TRUE(server_->waitForConnectionCallback());

    bool read_success = true;
    std::thread read_thread([&client, &read_success]() {
      uint8_t character;
      size_t read_chars = 0;
      read_success = client.read(&character, 1, read_chars);
    });

    EXPECT_TRUE(client.waitForPendingReceive());
    client.disconnect();
    client.releaseReceive(receive_result);
    read_thread.join();

    EXPECT_FALSE(read_success);
    EXPECT_EQ(client.getState(), comm::SocketState::Closed);
  }

  std::unique_ptr<TestableTcpServer> server_;
  std::unique_ptr<Client> client_;
  int port_ = 0;
};

TEST_F(TCPSocketTest, socket_state)
{
  // Client state should be invalid
  comm::SocketState expected_state = comm::SocketState::Invalid;
  comm::SocketState actual_state = client_->getState();

  EXPECT_EQ(toUnderlying(expected_state), toUnderlying(actual_state));

  // Client state should be connected after setup
  client_->connect();
  expected_state = comm::SocketState::Connected;
  actual_state = client_->getState();

  EXPECT_EQ(toUnderlying(expected_state), toUnderlying(actual_state));

  // Client state should be closed after close call
  client_->close();
  expected_state = comm::SocketState::Closed;
  actual_state = client_->getState();

  EXPECT_EQ(toUnderlying(expected_state), toUnderlying(actual_state));
}

TEST_F(TCPSocketTest, setup_client_before_server)
{
  // Make server unavailable
  server_.reset();

  client_->setupClientBeforeServer(0, std::chrono::seconds(1));

  // Make sure that the client has tried to connect to the server, before creating the server
  std::this_thread::sleep_for(std::chrono::seconds(1));

  // Client state should be Connecting while it keeps retrying and the server is not available
  comm::SocketState expected_state = comm::SocketState::Connecting;
  comm::SocketState actual_state = client_->getState();

  EXPECT_EQ(toUnderlying(expected_state), toUnderlying(actual_state));

  server_.reset(new TestableTcpServer(port_));
  server_->start();

  // Test that client goes into connected state after the server has been started
  EXPECT_TRUE(client_->waitForClientSetupThread());
  expected_state = comm::SocketState::Connected;
  actual_state = client_->getState();

  EXPECT_EQ(toUnderlying(expected_state), toUnderlying(actual_state));
}

TEST_F(TCPSocketTest, get_ip)
{
  // Ip should be empty when the client is not connected to any server
  std::string expected_ip = "";
  std::string actual_ip = client_->getIP();

  EXPECT_EQ(expected_ip, actual_ip);

  client_->connect();
  expected_ip = "127.0.0.1";
  actual_ip = client_->getIP();

  EXPECT_EQ(expected_ip, actual_ip);
}

TEST_F(TCPSocketTest, write_on_non_connected_socket)
{
  std::string message = "test message";
  const uint8_t* data = reinterpret_cast<const uint8_t*>(message.c_str());
  size_t len = message.size();
  size_t written;

  EXPECT_FALSE(client_->write(data, len, written));
}

TEST_F(TCPSocketTest, read_on_non_connected_socket)
{
  char character;
  size_t read_chars = 0;

  EXPECT_FALSE(client_->read((uint8_t*)&character, 1, read_chars));
}

TEST_F(TCPSocketTest, write_on_connected_socket)
{
  client_->connect();

  std::string message = "test message";
  const uint8_t* data = reinterpret_cast<const uint8_t*>(message.c_str());
  size_t len = message.size();
  size_t written;
  client_->write(data, len, written);

  EXPECT_TRUE(server_->waitForMessageCallback());
  EXPECT_EQ(message, server_->getReceivedMessage());
}

TEST_F(TCPSocketTest, read_on_connected_socket)
{
  client_->connect();

  // Make sure the client has connected to the server, before writing to the client
  EXPECT_TRUE(server_->waitForConnectionCallback());

  std::string send_message = "test message";
  size_t len = send_message.size();
  const uint8_t* data = reinterpret_cast<const uint8_t*>(send_message.c_str());
  size_t written;
  server_->write(data, len, written);

  std::stringstream ss;
  char characters;
  size_t read_chars = 0;
  while (len > 0)
  {
    client_->read((uint8_t*)&characters, 1, read_chars);
    ss << characters;
    len -= 1;
  }

  std::string received_message = ss.str();

  EXPECT_EQ(send_message, received_message);
}

TEST_F(TCPSocketTest, get_socket_fd)
{
  socket_t expected_fd = INVALID_SOCKET;
  socket_t actual_fd = client_->getSocketFD();

  EXPECT_EQ(expected_fd, actual_fd);

  client_->connect();
  actual_fd = client_->getSocketFD();

  EXPECT_NE(expected_fd, actual_fd);

  client_->close();
  actual_fd = client_->getSocketFD();

  EXPECT_EQ(expected_fd, actual_fd);
}

TEST_F(TCPSocketTest, receive_timeout)
{
  client_->connect();

  timeval tv;
  tv.tv_sec = 1;
  tv.tv_usec = 0;
  client_->setReceiveTimeout(tv);

  char character;
  size_t read_chars = 0;

  // Read should return false, when it times out
  EXPECT_FALSE(client_->read((uint8_t*)&character, 1, read_chars));
}

TEST_F(TCPSocketTest, failed_pending_read_marks_connection_lost)
{
  // Makes sure that the gated receive reaches the code that marks a connection lost. Without this, the tests below
  // could pass for the wrong reason.
  GatedReceiveClient client(port_);
  ASSERT_TRUE(client.connect());
  ASSERT_TRUE(server_->waitForConnectionCallback());

  bool read_success = true;
  std::thread read_thread([&client, &read_success]() {
    uint8_t character;
    size_t read_chars = 0;
    read_success = client.read(&character, 1, read_chars);
  });

  EXPECT_TRUE(client.waitForPendingReceive());
  client.releaseReceive(0);
  read_thread.join();

  EXPECT_FALSE(read_success);
  EXPECT_EQ(client.getState(), comm::SocketState::LostConnection);
}

TEST_F(TCPSocketTest, disconnect_during_read_with_peer_shutdown_keeps_socket_closed)
{
  disconnectDuringPendingRead(0);
}

TEST_F(TCPSocketTest, disconnect_during_read_with_receive_error_keeps_socket_closed)
{
  disconnectDuringPendingRead(-1);
}

TEST_F(TCPSocketTest, stale_read_does_not_mark_new_connection_lost)
{
  GatedReceiveClient client(port_);
  ASSERT_TRUE(client.connect());
  ASSERT_TRUE(server_->waitForConnectionCallback());

  bool read_success = true;
  std::thread read_thread([&client, &read_success]() {
    uint8_t character;
    size_t read_chars = 0;
    read_success = client.read(&character, 1, read_chars);
  });

  EXPECT_TRUE(client.waitForPendingReceive());
  // The read is still pending on the first connection while the client connects again.
  client.disconnect();
  EXPECT_TRUE(client.connect());
  client.releaseReceive(0);
  read_thread.join();

  EXPECT_FALSE(read_success);
  EXPECT_EQ(client.getState(), comm::SocketState::Connected);
}

TEST_F(TCPSocketTest, setup_while_client_is_connected)
{
  client_->connect();

  EXPECT_FALSE(client_->connect());
}

TEST_F(TCPSocketTest, connect_non_running_robot)
{
  RefusedPort refused;
  Client client(refused.getPort(), "127.0.0.1");
  auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(client.connect(2, std::chrono::milliseconds(500)));
  auto end = std::chrono::steady_clock::now();
  auto elapsed = end - start;
  // This is only a rough estimate, obviously
  EXPECT_LT(elapsed, std::chrono::milliseconds(7500));
}

// Regression test for the bug where TCPSocket::setup() could block the caller
// indefinitely when the wait between retry attempts was not interruptible.
//
// setup() is interrupted by disconnect(), which moves the socket into the deliberate-stop
// state (Disconnecting/Disconnected) and closes it. setup() never overwrites that state and
// aborts as soon as it observes it, so a teardown signal cannot be lost by setup()'s internal
// state updates. This is the path used by ~RTDEClient()/~PrimaryClient() before joining their
// reconnect threads.
TEST_F(TCPSocketTest, setup_interruptible_by_close)
{
  // Hold a bound port with no listener so every connect attempt fails immediately,
  // sending setup() into the between-attempt wait. The port stays ours under ctest -j.
  RefusedPort refused;
  const std::chrono::milliseconds large_reconnect_timeout(5000);

  Client client(refused.getPort(), "127.0.0.1");

  // Run setup() with unlimited retries in a background thread.
  std::thread setup_thread([&client, &large_reconnect_timeout]() {
    // max_num_tries=0 (unlimited) → setup() waits large_reconnect_timeout after
    // every failed connect attempt and never exits on its own.
    client.connect(0, large_reconnect_timeout);
  });

  // Give the thread time to reach the between-attempt wait inside setup().
  std::this_thread::sleep_for(std::chrono::milliseconds(300));

  // disconnect() moves the socket to the deliberate-stop state; the sliced wait in setup()
  // detects it within 100 ms and setup() returns, allowing the thread to finish.
  const auto t0 = std::chrono::steady_clock::now();
  client.disconnect();

  setup_thread.join();
  const auto elapsed = std::chrono::steady_clock::now() - t0;

  // Without the fix, elapsed would be >= large_reconnect_timeout (5 s).
  EXPECT_LT(elapsed, std::chrono::seconds(2)) << "TCPSocket::setup() was not interrupted by disconnect() within 2 s; "
                                                 "the between-attempt wait is not interruptible";
}

// Regression test for issue #368: a reconnect thread blocked inside connect() to a
// genuinely unreachable host (no SYN-ACK, no RST) must still be abortable. The
// previous fix only made the between-attempt *sleep* interruptible, not the connect
// itself, so this case could block for the full OS connect timeout. setup() now uses
// a non-blocking connect polled in short slices, so disconnect() aborts it promptly.
TEST_F(TCPSocketTest, setup_interruptible_during_blocking_connect)
{
  // 10.255.255.1 is in a private range and is (almost) never routable, so connect()
  // hangs in SYN retransmit rather than failing fast like a refused localhost port.
  const int unused_port = 12323;
  const std::chrono::milliseconds large_reconnect_timeout(5000);

  Client client(unused_port, "10.255.255.1");

  std::thread setup_thread([&client, &large_reconnect_timeout]() { client.connect(0, large_reconnect_timeout); });

  // Give the thread time to enter the (blocking) connect attempt.
  std::this_thread::sleep_for(std::chrono::milliseconds(500));

  const auto t0 = std::chrono::steady_clock::now();
  client.disconnect();

  setup_thread.join();
  const auto elapsed = std::chrono::steady_clock::now() - t0;

  EXPECT_LT(elapsed, std::chrono::seconds(2)) << "TCPSocket::setup() was not interrupted while blocked in connect() "
                                                 "within 2 s; "
                                                 "the connect attempt is not interruptible";
}

TEST_F(TCPSocketTest, receive_timeout_is_unset_by_default)
{
  const timeval timeout = client_->getReceiveTimeout();
  EXPECT_EQ(timeout.tv_sec, 0);
  EXPECT_EQ(timeout.tv_usec, 0);
}

TEST_F(TCPSocketTest, get_receive_timeout_returns_the_set_one)
{
  timeval set_timeout;
  set_timeout.tv_sec = 2;
  set_timeout.tv_usec = 500000;
  client_->setReceiveTimeout(set_timeout);

  const timeval timeout = client_->getReceiveTimeout();
  EXPECT_EQ(timeout.tv_sec, 2);
  EXPECT_EQ(timeout.tv_usec, 500000);
}

namespace
{
std::chrono::microseconds toDuration(const timeval& tv)
{
  return std::chrono::seconds(tv.tv_sec) + std::chrono::microseconds(tv.tv_usec);
}

// Duration of a read on a socket that never receives data, i.e. the receive timeout that is active on the socket
std::chrono::steady_clock::duration measureFailingRead(comm::TCPSocket& socket)
{
  char character;
  size_t read_chars = 0;
  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(socket.read(reinterpret_cast<uint8_t*>(&character), 1, read_chars));
  return std::chrono::steady_clock::now() - start;
}
}  // namespace

TEST_F(TCPSocketTest, temporary_receive_timeout_restores_previous_timeout)
{
  client_->setReceiveTimeout(timeval{ 2, 500000 });
  {
    const auto guard = client_->temporaryReceiveTimeout(timeval{ 180, 0 });
    EXPECT_EQ(toDuration(client_->getReceiveTimeout()), std::chrono::seconds(180));
  }
  EXPECT_EQ(toDuration(client_->getReceiveTimeout()), std::chrono::milliseconds(2500));
}

TEST_F(TCPSocketTest, temporary_receive_timeout_restores_unset_timeout)
{
  {
    const auto guard = client_->temporaryReceiveTimeout(timeval{ 1, 0 });
    EXPECT_EQ(toDuration(client_->getReceiveTimeout()), std::chrono::seconds(1));
  }
  EXPECT_EQ(toDuration(client_->getReceiveTimeout()), std::chrono::microseconds::zero());
}

TEST_F(TCPSocketTest, temporary_receive_timeout_restores_previous_timeout_on_exception)
{
  client_->setReceiveTimeout(timeval{ 1, 0 });
  EXPECT_THROW(
      {
        const auto guard = client_->temporaryReceiveTimeout(timeval{ 600, 0 });
        throw std::runtime_error("request failed");
      },
      std::runtime_error);
  EXPECT_EQ(toDuration(client_->getReceiveTimeout()), std::chrono::seconds(1));
}

TEST_F(TCPSocketTest, moved_temporary_receive_timeout_restores_once)
{
  client_->setReceiveTimeout(timeval{ 1, 0 });
  {
    std::optional<comm::TCPSocket::ScopedReceiveTimeout> outer;
    {
      auto guard = client_->temporaryReceiveTimeout(timeval{ 5, 0 });
      outer.emplace(std::move(guard));
    }
    // The moved-from guard must not have restored the timeout
    EXPECT_EQ(toDuration(client_->getReceiveTimeout()), std::chrono::seconds(5));
    client_->setReceiveTimeout(timeval{ 7, 0 });
  }
  // Restores the timeout from before the guard was created
  EXPECT_EQ(toDuration(client_->getReceiveTimeout()), std::chrono::seconds(1));
}

TEST_F(TCPSocketTest, temporary_receive_timeout_applies_to_connected_socket)
{
  ASSERT_TRUE(client_->connect());
  client_->setReceiveTimeout(timeval{ 1, 0 });
  std::chrono::steady_clock::duration with_guard;
  {
    const auto guard = client_->temporaryReceiveTimeout(std::chrono::milliseconds(50));
    with_guard = measureFailingRead(*client_);
  }
  const auto after_guard = measureFailingRead(*client_);
  // Only compare the two reads with each other, as some platforms add a fixed amount to the receive timeout
  EXPECT_LT(with_guard, after_guard);
  EXPECT_GE(after_guard, std::chrono::milliseconds(900));
}

TEST_F(TCPSocketTest, temporary_receive_timeout_accepts_chrono_durations)
{
  {
    const auto guard = client_->temporaryReceiveTimeout(std::chrono::milliseconds(2500));
    const timeval timeout = client_->getReceiveTimeout();
    EXPECT_EQ(timeout.tv_sec, 2);
    EXPECT_EQ(timeout.tv_usec, 500000);
  }
  EXPECT_EQ(toDuration(client_->getReceiveTimeout()), std::chrono::microseconds::zero());
}

TEST(TimevalConversionTest, to_timeval_keeps_sub_second_precision)
{
  const timeval tv = comm::toTimeval(std::chrono::microseconds(3'000'042));
  EXPECT_EQ(tv.tv_sec, 3);
  EXPECT_EQ(tv.tv_usec, 42);
}

TEST_F(TCPSocketTest, temporary_receive_timeout_removes_timeout_from_connected_socket)
{
  ASSERT_TRUE(client_->connect());
  {
    const auto guard = client_->temporaryReceiveTimeout(timeval{ 0, 50000 });
  }
#ifdef _WIN32
  DWORD active = 1;
  int len = sizeof(active);
  ASSERT_EQ(getsockopt(client_->getSocketFD(), SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<char*>(&active), &len), 0);
  EXPECT_EQ(active, 0u);
#else
  timeval active{ 1, 1 };
  socklen_t len = sizeof(active);
  ASSERT_EQ(getsockopt(client_->getSocketFD(), SOL_SOCKET, SO_RCVTIMEO, &active, &len), 0);
  EXPECT_EQ(toDuration(active), std::chrono::microseconds::zero());
#endif
}

#ifdef __linux__
namespace
{
class WarningCountingLogHandler : public LogHandler
{
public:
  void log(const char*, int, LogLevel loglevel, const char*) override
  {
    if (loglevel == LogLevel::WARN)
    {
      ++warnings;
    }
  }

  size_t warnings = 0;
};
}  // namespace

// The restore runs in a destructor, also while an exception unwinds. A failing setsockopt must neither log nor throw
// there, as logging allocates and a log handler may throw.
TEST_F(TCPSocketTest, temporary_receive_timeout_restore_does_not_log_when_setting_the_option_fails)
{
  ASSERT_TRUE(client_->connect());
  client_->setReceiveTimeout(timeval{ 1, 0 });

  auto handler = std::make_unique<WarningCountingLogHandler>();
  auto* counter = handler.get();
  registerLogHandler(std::move(handler));
  {
    const auto guard = client_->temporaryReceiveTimeout(timeval{ 5, 0 });
    // Replace the socket with a pipe, so that setting a socket option on this descriptor fails with ENOTSOCK
    int pipe_fds[2];
    ASSERT_EQ(::pipe(pipe_fds), 0);
    ASSERT_GE(::dup2(pipe_fds[0], client_->getSocketFD()), 0);
    ::close(pipe_fds[0]);
    ::close(pipe_fds[1]);
  }
  const size_t warnings = counter->warnings;
  unregisterLogHandler();

  EXPECT_EQ(warnings, 0u);
  EXPECT_EQ(toDuration(client_->getReceiveTimeout()), std::chrono::seconds(1));
}
#endif  // __linux__

// A zero SO_RCVTIMEO means "no timeout" on every platform, so a read after the restore waits for data.
TEST_F(TCPSocketTest, read_blocks_after_temporary_receive_timeout_restores_unset_timeout)
{
  ASSERT_TRUE(client_->connect());
  ASSERT_TRUE(server_->waitForConnectionCallback());
  {
    const auto guard = client_->temporaryReceiveTimeout(std::chrono::milliseconds(50));
  }

  constexpr std::chrono::milliseconds write_delay{ 300 };
  std::thread delayed_write([&]() {
    std::this_thread::sleep_for(write_delay);
    const uint8_t data = 'x';
    size_t written = 0;
    server_->write(&data, 1, written);
  });

  char character = 0;
  size_t read_chars = 0;
  const auto start = std::chrono::steady_clock::now();
  const bool read_ok = client_->read(reinterpret_cast<uint8_t*>(&character), 1, read_chars);
  const auto elapsed = std::chrono::steady_clock::now() - start;
  delayed_write.join();

  EXPECT_TRUE(read_ok);
  EXPECT_EQ(character, 'x');
  EXPECT_GE(elapsed, write_delay - std::chrono::milliseconds(50));
}

TEST_F(TCPSocketTest, connect_timeout_is_disabled_by_default)
{
  EXPECT_EQ(client_->getConnectTimeout(), std::chrono::milliseconds::zero());
}

TEST_F(TCPSocketTest, set_connect_timeout)
{
  client_->setConnectTimeout(std::chrono::milliseconds(750));
  EXPECT_EQ(client_->getConnectTimeout(), std::chrono::milliseconds(750));

  client_->setConnectTimeout(std::chrono::milliseconds::zero());
  EXPECT_EQ(client_->getConnectTimeout(), std::chrono::milliseconds::zero());
}

TEST_F(TCPSocketTest, set_connect_timeout_rejects_negative_values)
{
  client_->setConnectTimeout(std::chrono::milliseconds(750));
  EXPECT_THROW(client_->setConnectTimeout(std::chrono::milliseconds(-1)), std::invalid_argument);
  EXPECT_EQ(client_->getConnectTimeout(), std::chrono::milliseconds(750));
}

namespace
{
int getIntSocketOption(socket_t fd, int level, int name)
{
  int value = -1;
  socklen_t len = sizeof(value);
  EXPECT_EQ(getsockopt(fd, level, name, reinterpret_cast<char*>(&value), &len), 0);
  return value;
}

// Checks the socket options that the platform supports.
void expectKeepalive(socket_t fd, const comm::KeepaliveSettings& settings)
{
  // BSD-like systems report a boolean option as its flag value, so only check for non-zero.
  EXPECT_NE(getIntSocketOption(fd, SOL_SOCKET, SO_KEEPALIVE), 0);
#if defined(TCP_KEEPIDLE)
  EXPECT_EQ(getIntSocketOption(fd, IPPROTO_TCP, TCP_KEEPIDLE), settings.idle.count());
#elif defined(TCP_KEEPALIVE)
  EXPECT_EQ(getIntSocketOption(fd, IPPROTO_TCP, TCP_KEEPALIVE), settings.idle.count());
#endif
#ifdef TCP_KEEPINTVL
  EXPECT_EQ(getIntSocketOption(fd, IPPROTO_TCP, TCP_KEEPINTVL), settings.interval.count());
#endif
#ifdef TCP_KEEPCNT
  EXPECT_EQ(getIntSocketOption(fd, IPPROTO_TCP, TCP_KEEPCNT), settings.count);
#endif
}
}  // namespace

TEST_F(TCPSocketTest, keepalive_and_user_timeout_are_disabled_by_default)
{
  EXPECT_FALSE(client_->getKeepalive().has_value());
  EXPECT_EQ(client_->getUserTimeout(), std::chrono::milliseconds::zero());

  ASSERT_TRUE(client_->connect());
  EXPECT_EQ(getIntSocketOption(client_->getSocketFD(), SOL_SOCKET, SO_KEEPALIVE), 0);
}

TEST_F(TCPSocketTest, get_keepalive_returns_the_set_one)
{
  client_->setKeepalive({ std::chrono::seconds(5), std::chrono::seconds(2), 4 });
  const auto keepalive = client_->getKeepalive();
  ASSERT_TRUE(keepalive.has_value());
  EXPECT_EQ(keepalive->idle, std::chrono::seconds(5));
  EXPECT_EQ(keepalive->interval, std::chrono::seconds(2));
  EXPECT_EQ(keepalive->count, 4);

  client_->disableKeepalive();
  EXPECT_FALSE(client_->getKeepalive().has_value());
}

TEST_F(TCPSocketTest, set_keepalive_rejects_values_that_are_not_positive)
{
  const comm::KeepaliveSettings valid{ std::chrono::seconds(5), std::chrono::seconds(2), 4 };
  client_->setKeepalive(valid);

  EXPECT_THROW(client_->setKeepalive({ std::chrono::seconds(0), std::chrono::seconds(2), 4 }), std::invalid_argument);
  EXPECT_THROW(client_->setKeepalive({ std::chrono::seconds(5), std::chrono::seconds(-1), 4 }), std::invalid_argument);
  EXPECT_THROW(client_->setKeepalive({ std::chrono::seconds(5), std::chrono::seconds(2), 0 }), std::invalid_argument);
  EXPECT_THROW(client_->setKeepalive({ std::chrono::seconds(1LL << 40), std::chrono::seconds(2), 4 }),
               std::invalid_argument);

  const auto keepalive = client_->getKeepalive();
  ASSERT_TRUE(keepalive.has_value());
  EXPECT_EQ(keepalive->idle, valid.idle);
  EXPECT_EQ(keepalive->interval, valid.interval);
  EXPECT_EQ(keepalive->count, valid.count);
}

TEST_F(TCPSocketTest, keepalive_is_applied_to_every_new_connection)
{
  const comm::KeepaliveSettings settings{ std::chrono::seconds(7), std::chrono::seconds(3), 5 };
  client_->setKeepalive(settings);

  ASSERT_TRUE(client_->connect());
  expectKeepalive(client_->getSocketFD(), settings);

  client_->close();
  ASSERT_TRUE(client_->connect());
  expectKeepalive(client_->getSocketFD(), settings);
}

TEST_F(TCPSocketTest, keepalive_can_be_changed_on_a_connected_socket)
{
  ASSERT_TRUE(client_->connect());

  const comm::KeepaliveSettings settings{ std::chrono::seconds(9), std::chrono::seconds(4), 2 };
  client_->setKeepalive(settings);
  expectKeepalive(client_->getSocketFD(), settings);

  client_->disableKeepalive();
  EXPECT_EQ(getIntSocketOption(client_->getSocketFD(), SOL_SOCKET, SO_KEEPALIVE), 0);
}

TEST_F(TCPSocketTest, set_user_timeout)
{
  client_->setUserTimeout(std::chrono::milliseconds(1500));
  EXPECT_EQ(client_->getUserTimeout(), std::chrono::milliseconds(1500));

  EXPECT_THROW(client_->setUserTimeout(std::chrono::milliseconds(-1)), std::invalid_argument);
  EXPECT_THROW(client_->setUserTimeout(std::chrono::milliseconds(1LL << 40)), std::invalid_argument);
  EXPECT_EQ(client_->getUserTimeout(), std::chrono::milliseconds(1500));
}

#ifdef TCP_USER_TIMEOUT
TEST_F(TCPSocketTest, user_timeout_is_applied_to_every_new_connection_and_while_connected)
{
  client_->setUserTimeout(std::chrono::milliseconds(1500));
  ASSERT_TRUE(client_->connect());
  EXPECT_EQ(getIntSocketOption(client_->getSocketFD(), IPPROTO_TCP, TCP_USER_TIMEOUT), 1500);

  client_->setUserTimeout(std::chrono::milliseconds(2500));
  EXPECT_EQ(getIntSocketOption(client_->getSocketFD(), IPPROTO_TCP, TCP_USER_TIMEOUT), 2500);

  client_->setUserTimeout(std::chrono::milliseconds::zero());
  EXPECT_EQ(getIntSocketOption(client_->getSocketFD(), IPPROTO_TCP, TCP_USER_TIMEOUT), 0);

  client_->setUserTimeout(std::chrono::milliseconds(3500));
  client_->close();
  ASSERT_TRUE(client_->connect());
  EXPECT_EQ(getIntSocketOption(client_->getSocketFD(), IPPROTO_TCP, TCP_USER_TIMEOUT), 3500);
}
#endif

TEST_F(TCPSocketTest, connect_with_connect_timeout)
{
  client_->setConnectTimeout(std::chrono::seconds(1));
  ASSERT_TRUE(client_->connect());
  EXPECT_EQ(client_->getState(), comm::SocketState::Connected);

  // Blocking mode has to be restored after the connect.
  std::string message = "test message";
  const uint8_t* data = reinterpret_cast<const uint8_t*>(message.c_str());
  size_t written;
  ASSERT_TRUE(client_->write(data, message.size(), written));
  EXPECT_TRUE(server_->waitForMessageCallback());
  EXPECT_EQ(message, server_->getReceivedMessage());
}

TEST_F(TCPSocketTest, connect_timeout_does_not_delay_refused_connection)
{
  const std::chrono::milliseconds connect_timeout(5000);
  Client client(12324, "127.0.0.1");
  client.setConnectTimeout(connect_timeout);

  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(client.connect(1));
  const auto elapsed = std::chrono::steady_clock::now() - start;

  EXPECT_LT(elapsed, connect_timeout);
}

TEST_F(TCPSocketTest, connect_timeout_bounds_attempt_to_unresponsive_host)
{
  UnresponsiveServer unresponsive_server;
  if (!unresponsive_server.isUnresponsive())
  {
    GTEST_SKIP() << "This operating system refuses connection requests to a full accept queue";
  }
  const std::chrono::milliseconds connect_timeout(500);
  Client client(unresponsive_server.getPort());
  client.setConnectTimeout(connect_timeout);

  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(client.connect(1));
  const auto elapsed = std::chrono::steady_clock::now() - start;

  EXPECT_GE(elapsed, connect_timeout);
  EXPECT_LT(elapsed, std::chrono::seconds(3));
  EXPECT_EQ(client.getState(), comm::SocketState::Closed);
}

TEST_F(TCPSocketTest, connect_timeout_applies_to_each_attempt)
{
  UnresponsiveServer unresponsive_server;
  if (!unresponsive_server.isUnresponsive())
  {
    GTEST_SKIP() << "This operating system refuses connection requests to a full accept queue";
  }
  const std::chrono::milliseconds connect_timeout(300);
  const std::chrono::milliseconds reconnection_time(100);
  const int max_num_tries = 3;
  Client client(unresponsive_server.getPort());
  client.setConnectTimeout(connect_timeout);

  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(client.connect(max_num_tries, reconnection_time));
  const auto elapsed = std::chrono::steady_clock::now() - start;

  EXPECT_GE(elapsed, connect_timeout * max_num_tries + reconnection_time * (max_num_tries - 1));
  EXPECT_LT(elapsed, std::chrono::seconds(5));
}

TEST_F(TCPSocketTest, timed_out_connection_is_closed_before_next_attempt)
{
  UnresponsiveServer unresponsive_server;
  if (!unresponsive_server.isUnresponsive())
  {
    GTEST_SKIP() << "This operating system refuses connection requests to a full accept queue";
  }
  Client client(unresponsive_server.getPort());
  client.setConnectTimeout(std::chrono::milliseconds(200));

  bool connected = false;
  std::thread connect_thread([&client, &connected]() { connected = client.connect(2, std::chrono::seconds(2)); });

  // Free the accept queue after the first attempt timed out. A still pending request would be
  // retransmitted after about one second and accepted.
  std::this_thread::sleep_for(std::chrono::milliseconds(400));
  unresponsive_server.acceptPending();
  std::this_thread::sleep_for(std::chrono::milliseconds(1100));
  EXPECT_EQ(unresponsive_server.acceptPending(), 0u) << "The timed-out connection request was still pending during the "
                                                        "wait before the next attempt";

  connect_thread.join();
  EXPECT_TRUE(connected);
}

TEST_F(TCPSocketTest, connect_timeout_of_zero_leaves_timeout_to_operating_system)
{
  UnresponsiveServer unresponsive_server;
  if (!unresponsive_server.isUnresponsive())
  {
    GTEST_SKIP() << "This operating system refuses connection requests to a full accept queue";
  }
  Client client(unresponsive_server.getPort());
  client.setConnectTimeout(std::chrono::milliseconds(200));
  client.setConnectTimeout(std::chrono::milliseconds::zero());

  std::atomic<bool> done(false);
  std::thread connect_thread([&client, &done]() {
    client.connect(1);
    done = true;
  });

  std::this_thread::sleep_for(std::chrono::milliseconds(1000));
  EXPECT_FALSE(done);
  EXPECT_EQ(client.getState(), comm::SocketState::Connecting);

  client.disconnect();
  connect_thread.join();
}

TEST_F(TCPSocketTest, disconnect_interrupts_connect_with_connect_timeout)
{
  UnresponsiveServer unresponsive_server;
  Client client(unresponsive_server.getPort());
  client.setConnectTimeout(std::chrono::seconds(10));

  std::thread connect_thread([&client]() { client.connect(0, std::chrono::seconds(5)); });
  std::this_thread::sleep_for(std::chrono::milliseconds(300));

  const auto start = std::chrono::steady_clock::now();
  client.disconnect();
  connect_thread.join();
  const auto elapsed = std::chrono::steady_clock::now() - start;

  EXPECT_LT(elapsed, std::chrono::seconds(2));
}

TEST_F(TCPSocketTest, reconnect_honors_connect_timeout)
{
  UnresponsiveServer unresponsive_server;
  if (!unresponsive_server.isUnresponsive())
  {
    GTEST_SKIP() << "This operating system refuses connection requests to a full accept queue";
  }

  ASSERT_TRUE(client_->connect());
  ASSERT_TRUE(server_->waitForConnectionCallback());
  timeval tv;
  tv.tv_sec = 0;
  tv.tv_usec = 100000;
  client_->setReceiveTimeout(tv);
  server_.reset();
  uint8_t buffer[64];
  size_t read_chars = 0;
  ASSERT_NO_THROW(waitFor(
      [this, &buffer, &read_chars]() {
        client_->read(buffer, sizeof(buffer), read_chars);
        return client_->getState() == comm::SocketState::LostConnection;
      },
      std::chrono::seconds(2)));

  const std::chrono::milliseconds connect_timeout(500);
  client_->setConnectTimeout(connect_timeout);

  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(client_->reconnectTo("127.0.0.1", unresponsive_server.getPort(), 1));
  const auto elapsed = std::chrono::steady_clock::now() - start;

  EXPECT_GE(elapsed, connect_timeout);
  EXPECT_LT(elapsed, std::chrono::seconds(3));
  EXPECT_EQ(client_->getState(), comm::SocketState::LostConnection);
}

TEST_F(TCPSocketTest, test_deprecated_reconnection_time_interface)
{
  URCL_SILENCE_DEPRECATED_BEGIN
  client_->setReconnectionTime(std::chrono::milliseconds(100));
  URCL_SILENCE_DEPRECATED_END
  EXPECT_TRUE(client_->connect(2));
}

TEST_F(TCPSocketTest, test_read_on_socket_abruptly_closed)
{
  client_->connect();

  // Make sure the client has connected to the server, before writing to the client
  EXPECT_TRUE(server_->waitForConnectionCallback());

  std::string send_message = "test message";
  size_t len = send_message.size();
  const uint8_t* data = reinterpret_cast<const uint8_t*>(send_message.c_str());
  size_t written;
  server_->write(data, len, written);

  // Simulate socket failure
  ur_close(client_->getSocketFD());

  char characters;
  size_t read_chars = 0;
  EXPECT_FALSE(client_->read((uint8_t*)&characters, 1, read_chars));
  EXPECT_EQ(client_->getState(), comm::SocketState::LostConnection);
}

TEST_F(TCPSocketTest, test_socket_client_lifecycle)
{
  // After startup a client should be in state Invalid
  EXPECT_EQ(client_->getState(), comm::SocketState::Invalid);
  client_->printState();

  client_->connect();
  EXPECT_EQ(client_->getState(), comm::SocketState::Connected);
  client_->printState();

  // Make sure the client has connected to the server, before writing to the client
  EXPECT_TRUE(server_->waitForConnectionCallback());

  std::atomic<int> read_count(0);
  auto read_fun = [this, &read_count]() {
    bool read_success = true;
    uint8_t buffer[64];
    size_t read_chars = 0;
    while (read_success)
    {
      std::cout << "Reading from socket..." << std::endl;
      read_success = client_->read(buffer, 64, read_chars);
      if (read_success)
      {
        std::cout << "Read " << read_chars << " characters." << std::endl;
        read_count.store(read_count.load() + 1);
      }
    }
  };

  // Scenario 1: Client is connected, server is shutdown, client should go into LostConnection
  // state. Afterwards we should be able to restart the server and reconnect the client.
  {
    std::thread read_thread(read_fun);

    std::string send_message = "test message";
    size_t len = send_message.size();
    const uint8_t* data = reinterpret_cast<const uint8_t*>(send_message.c_str());
    size_t written;
    server_->write(data, len, written);

    ASSERT_NO_THROW(waitFor([&read_count]() { return read_count.load() > 0; }, std::chrono::seconds(1)));
    std::cout << "Read count: " << read_count.load() << std::endl;

    EXPECT_EQ(client_->getState(), comm::SocketState::Connected);
    client_->printState();

    std::cout << "Shutting down server..." << std::endl;
    server_->shutdown();

    read_thread.join();
    EXPECT_EQ(client_->getState(), comm::SocketState::LostConnection);
    client_->printState();

    std::cout << "Restarting server..." << std::endl;
    server_.reset(new TestableTcpServer(port_));
    server_->start();

    std::cout << "Reconnecting client..." << std::endl;
    ASSERT_TRUE(client_->connect());
    client_->printState();
  }

  // Scenario 2: Deliberate disconnect() while a read is in progress should abort the read and put
  // the client into Disconnected state. We should be able to reconnect the client afterwards.
  {
    std::thread read_thread(read_fun);
    client_->disconnect();
    read_thread.join();
    EXPECT_EQ(client_->getState(), comm::SocketState::Closed);
    client_->printState();

    client_->connect();
    EXPECT_EQ(client_->getState(), comm::SocketState::Connected)
        << "Expected state" << comm::socketStateToString(comm::SocketState::Connected)
        << ". Got state : " << socketStateToString(client_->getState());
    client_->printState();
  }

  // Scenario 3: Server shuts down, client disconnects. Connecting the client will go into a
  // connection attempt loop. At some point we start the server again and the client should reconnect successfully.
  // This simulates a client application with a auto-reconnect on read-failure.
  {
    std::thread read_thread(read_fun);

    std::cout << "Shutting down server..." << std::endl;
    server_->shutdown();

    read_thread.join();
    EXPECT_EQ(client_->getState(), comm::SocketState::LostConnection);
    client_->printState();

    std::cout << "Starting connection attempt loop..." << std::endl;
    std::thread connect_thread([this]() {
      bool result = client_->reconnect(0, std::chrono::milliseconds(100));
      EXPECT_TRUE(result) << "Client failed to reconnect after server restart";
    });

    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    server_.reset(new TestableTcpServer(port_));
    server_->start();

    connect_thread.join();
    EXPECT_EQ(client_->getState(), comm::SocketState::Connected)
        << "Expected state" << comm::socketStateToString(comm::SocketState::Connected)
        << ". Got state: " << socketStateToString(client_->getState());
    client_->printState();
  }

  // Scenario 4: Same as scenario 3, but while reconnecting we do not start the server but
  // disconnect the client. The client should abort the connection attempt loop and go into Disconnected state.
  {
    std::thread read_thread(read_fun);

    std::cout << "Shutting down server..." << std::endl;
    server_->shutdown();

    read_thread.join();
    EXPECT_EQ(client_->getState(), comm::SocketState::LostConnection)
        << "Client state after reconnect: " << socketStateToString(client_->getState());
    client_->printState();

    std::cout << "Starting connection attempt loop..." << std::endl;
    std::thread connect_thread([this]() {
      bool result = client_->reconnect(0, std::chrono::milliseconds(100));
      EXPECT_FALSE(result) << "Client should have aborted the connection attempt loop";
    });

    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    client_->disconnect();

    connect_thread.join();
    EXPECT_EQ(client_->getState(), comm::SocketState::Closed)
        << "Client state after reconnect: " << socketStateToString(client_->getState());
    client_->printState();
  }

  // Scenario 5: We attempt to connect to a non-reachable server. Disconnecting the client should abort the connection
  // attempt loop and put the client into Disconnected state.
  {
    server_->shutdown();
    std::thread connect_thread([this]() {
      bool result = client_->connect(0, std::chrono::milliseconds(100));
      EXPECT_FALSE(result) << "Client should have aborted the connection attempt loop";
    });

    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    client_->disconnect();

    connect_thread.join();
    EXPECT_EQ(client_->getState(), comm::SocketState::Closed)
        << "Client state after reconnect: " << socketStateToString(client_->getState());
    client_->printState();
  }

  // Scenario 6: Server shuts down, connection lost. Then, client gets disconnected. Server starts
  // again, reconnect should fail, since it was deliberately disconnected. Connect should work.
  {
    server_.reset(new TestableTcpServer(port_));
    server_->start();
    client_->connect();
    std::thread read_thread(read_fun);

    std::cout << "Shutting down server..." << std::endl;
    server_->shutdown();

    read_thread.join();
    EXPECT_EQ(client_->getState(), comm::SocketState::LostConnection);
    client_->printState();

    std::cout << "Disconnecting client..." << std::endl;
    client_->disconnect();
    EXPECT_EQ(client_->getState(), comm::SocketState::Closed);
    client_->printState();

    std::cout << "Starting server..." << std::endl;
    server_.reset(new TestableTcpServer(port_));
    server_->start();

    std::cout << "Attempting to reconnect client..." << std::endl;
    bool result = client_->reconnect(0, std::chrono::milliseconds(100));
    EXPECT_FALSE(result) << "Client should not have reconnected after deliberate disconnect()";
    EXPECT_EQ(client_->getState(), comm::SocketState::Closed);
    client_->printState();

    std::cout << "Attempting to connect client..." << std::endl;
    result = client_->connect(0, std::chrono::milliseconds(100));
    EXPECT_TRUE(result) << "Client should have connected after deliberate disconnect()";
    EXPECT_EQ(client_->getState(), comm::SocketState::Connected);
    client_->printState();
  }
}

TEST_F(TCPSocketTest, test_set_target_state_unless_stop_requested)
{
  ASSERT_EQ(client_->getState(), comm::SocketState::Invalid);
  // Requesting to go to current state should return true
  ASSERT_TRUE(client_->setTargetStateUnlessStopRequested(comm::SocketState::Invalid));
  // We should be able to set the target state to Connected, since we are not in a deliberate
  // disconnect() state
  ASSERT_TRUE(client_->setTargetStateUnlessStopRequested(comm::SocketState::Connected));
  // This should not have modified the state of the client, since we are not connected yet
  ASSERT_EQ(client_->getState(), comm::SocketState::Invalid);
  client_->connect();

  // Make sure the client has connected to the server, before writing to the client
  EXPECT_TRUE(server_->waitForConnectionCallback());

  ASSERT_EQ(client_->getState(), comm::SocketState::Connected);
  // Requesting to go to current state should return true
  ASSERT_TRUE(client_->setTargetStateUnlessStopRequested(comm::SocketState::Connected));

  client_->disconnect();
  ASSERT_EQ(client_->getState(), comm::SocketState::Closed);
  ASSERT_TRUE(client_->isStopRequested());
  ASSERT_FALSE(client_->setTargetStateUnlessStopRequested(comm::SocketState::Connected));
  client_->printState();
}

// Regression test for a file-descriptor leak: each connection attempt creates a new socket
// descriptor, and a failed attempt must free it. Repeatedly failing to connect must therefore not
// grow the number of open descriptors.
TEST_F(TCPSocketTest, no_fd_leak_on_repeated_failed_connects)
{
#ifndef __linux__
  GTEST_SKIP() << "Counting open file descriptors via /proc/self/fd is Linux-only";
#else
  // A bound port with no listener, so every attempt fails quickly and no other test can take it.
  RefusedPort refused;
  const int dead_port = refused.getPort();
  // A little slack absorbs unrelated descriptors (e.g. logging, DNS caches) that may be opened
  // lazily on the first attempts; a real leak grows linearly with the iteration count and blows
  // well past this.
  const size_t slack = 4;

  // Warm up once so any one-off descriptor allocation happens before we take the baseline.
  {
    Client warmup(dead_port, "127.0.0.1");
    EXPECT_FALSE(warmup.connect(2, std::chrono::milliseconds(20)));
  }

  const size_t baseline = countOpenFds();
  for (int i = 0; i < 50; ++i)
  {
    Client client(dead_port, "127.0.0.1");
    EXPECT_FALSE(client.connect(2, std::chrono::milliseconds(20)));
  }
  const size_t after = countOpenFds();

  EXPECT_LE(after, baseline + slack) << "Open file descriptors grew from " << baseline << " to " << after
                                     << " over 50 failed connection attempts; a descriptor is leaking";
#endif  // __linux__
}

// Regression test targeting the retry loop specifically: with unlimited retries the socket keeps
// creating new descriptors between attempts. Letting it retry several times and then disconnecting
// must not leave leaked descriptors behind.
TEST_F(TCPSocketTest, no_fd_leak_in_retry_loop)
{
#ifndef __linux__
  GTEST_SKIP() << "Counting open file descriptors via /proc/self/fd is Linux-only";
#else
  RefusedPort refused;
  const int dead_port = refused.getPort();
  const size_t slack = 4;

  const size_t baseline = countOpenFds();

  Client client(dead_port, "127.0.0.1");
  // Unlimited retries with a short back-off, so the loop runs many iterations while we wait.
  std::thread connect_thread([&client]() { client.connect(0, std::chrono::milliseconds(50)); });

  // Give the retry loop time to run through a good number of failed attempts.
  std::this_thread::sleep_for(std::chrono::milliseconds(500));

  client.disconnect();
  connect_thread.join();

  const size_t after = countOpenFds();
  EXPECT_LE(after, baseline + slack) << "Open file descriptors grew from " << baseline << " to " << after
                                     << " while retrying to connect; the retry loop is leaking descriptors";
#endif  // __linux__
}

int main(int argc, char* argv[])
{
  ::testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}

#ifndef _WIN32
TEST(TCPSocketSigpipeTest, write_to_connection_closed_by_peer_does_not_raise_sigpipe)
{
  // SIGPIPE terminates the process by default. Make sure the default is in effect, so that the test
  // would be killed instead of passing if write() raised it.
  struct sigaction default_action{};
  default_action.sa_handler = SIG_DFL;
  struct sigaction previous_action{};
  ASSERT_EQ(::sigaction(SIGPIPE, &default_action, &previous_action), 0);

  const int listener = ::socket(AF_INET, SOCK_STREAM, 0);
  ASSERT_GE(listener, 0);
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  ASSERT_EQ(::bind(listener, reinterpret_cast<sockaddr*>(&address), sizeof(address)), 0);
  ASSERT_EQ(::listen(listener, 1), 0);
  socklen_t address_len = sizeof(address);
  ASSERT_EQ(::getsockname(listener, reinterpret_cast<sockaddr*>(&address), &address_len), 0);

  comm::TCPSocket client;
  ASSERT_TRUE(client.connect("127.0.0.1", ntohs(address.sin_port), 1));
  const int peer = ::accept(listener, nullptr, nullptr);
  ASSERT_GE(peer, 0);
  // Close with a reset, so that the next write fails right away.
  const linger reset{ 1, 0 };
  ASSERT_EQ(::setsockopt(peer, SOL_SOCKET, SO_LINGER, &reset, sizeof(reset)), 0);
  ::close(peer);
  ::close(listener);

  const uint8_t data[64] = {};
  size_t written = 0;
  bool write_failed = false;
  for (int i = 0; i < 100 && !write_failed; ++i)
  {
    write_failed = !client.write(data, sizeof(data), written);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_TRUE(write_failed);
  // The first write after the reset may only report the reset. Writing again fails with EPIPE, which
  // is where SIGPIPE would be raised.
  for (int i = 0; i < 3; ++i)
  {
    EXPECT_FALSE(client.write(data, sizeof(data), written));
  }

  ::sigaction(SIGPIPE, &previous_action, nullptr);
}
#endif  // _WIN32
