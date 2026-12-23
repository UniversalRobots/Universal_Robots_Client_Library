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

#ifndef UR_CLIENT_LIBRARY_UR_TOOL_COMMUNICATION_FORWARDER_H_INCLUDED
#define UR_CLIENT_LIBRARY_UR_TOOL_COMMUNICATION_FORWARDER_H_INCLUDED

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

namespace urcl
{
/*!
 * \brief Relays the robot's tool communication (RS485) to a local pseudo terminal.
 *
 * Creates a pseudo terminal, exposes its slave side via a symlink at \p device_name and relays all
 * bytes between the PTY and the robot's tool communication TCP port, which is provided by the
 * ToolComm Forwarder URCap.
 *
 *  - The PTY and the symlink are created synchronously in start(). Once start() returned, the device
 *    exists and stays valid until stop() is called, independent of the state of the TCP connection.
 *  - start() fails right away if the robot address cannot be resolved.
 *  - The TCP connection is (re-)established in the background with comm::TCPSocket, which tries all
 *    resolved addresses and retries until it succeeds or stop() is called. While disconnected, data
 *    written to the PTY is discarded, so clients do not block. Data that is still queued in the PTY
 *    when the connection is established is discarded as well, so it never reaches the robot.
 *  - The relay keeps the slave side open itself, so clients may open and close the device
 *    repeatedly without tearing down the relay.
 *  - An existing entry at \p device_name is never clobbered. Only symbolic links (e.g. stale ones
 *    from a relay that did not shut down cleanly) are replaced.
 *  - An exclusive lock on \p device_name + ".lock" is held while the relay is running, so that two
 *    relays never publish or remove the same device concurrently.
 *
 * This is only supported on Linux. On other platforms, start() throws.
 */
class ToolCommForwarder
{
public:
  /*!
   * \param robot_ip IP address or hostname of the robot
   * \param tcp_port TCP port of the ToolComm Forwarder URCap
   * \param device_name Path at which the PTY is made available, e.g. "/tmp/ttyUR"
   */
  ToolCommForwarder(std::string robot_ip, uint16_t tcp_port, std::string device_name);
  ~ToolCommForwarder();

  ToolCommForwarder(const ToolCommForwarder&) = delete;
  ToolCommForwarder& operator=(const ToolCommForwarder&) = delete;

  /*!
   * \brief Creates the PTY + symlink and starts the relay thread.
   *
   * \throws std::runtime_error if the robot address cannot be resolved, the device is in use by
   * another relay, or the PTY or the symlink cannot be created.
   */
  void start();

  /*!
   * \brief Stops the relay thread, closes the PTY and removes the symlink (if it still points to
   * our PTY). Safe to call multiple times.
   */
  void stop();

  /*!
   * \brief Blocks until the TCP connection to the robot is established or the timeout expires.
   *
   * \returns true if connected
   */
  bool waitForConnection(std::chrono::milliseconds timeout);

  /*!
   * \returns true if the TCP connection to the robot is currently established
   */
  bool isConnected() const;

  /*!
   * \returns Path of the PTY slave device that \p device_name links to. Empty before start().
   */
  const std::string& slaveName() const;

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace urcl

#endif  // UR_CLIENT_LIBRARY_UR_TOOL_COMMUNICATION_FORWARDER_H_INCLUDED
