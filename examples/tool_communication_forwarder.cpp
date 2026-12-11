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

// Relays the robot's tool communication (RS485) to a local device file, e.g. /tmp/ttyUR. This requires the ToolComm
// Forwarder URCap to be installed and running on the robot and the tool communication interface to be configured, e.g.
// in the installation.
//
// Usage: tool_communication_forwarder [robot_ip] [seconds_to_run] [tcp_port] [device_name]
//
// While this is running, the device can be used like a serial port by any RS485 / Modbus RTU client.

#include <ur_client_library/log.h>
#include <ur_client_library/ur/tool_communication_forwarder.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <exception>
#include <iostream>
#include <string>
#include <thread>

const std::string DEFAULT_ROBOT_IP = "192.168.56.101";
const uint16_t DEFAULT_TCP_PORT = 54321;
const std::string DEFAULT_DEVICE_NAME = "/tmp/ttyUR";

std::atomic<bool> g_stop{ false };

void signalHandler(int /*signum*/)
{
  g_stop = true;
}

int main(int argc, char* argv[])
{
  urcl::setLogLevel(urcl::LogLevel::INFO);

  std::string robot_ip = DEFAULT_ROBOT_IP;
  if (argc > 1)
  {
    robot_ip = std::string(argv[1]);
  }

  // Run until interrupted (Ctrl-C) if 0
  auto seconds_to_run = std::chrono::seconds(0);
  if (argc > 2)
  {
    seconds_to_run = std::chrono::seconds(std::stoi(argv[2]));
  }

  uint16_t tcp_port = DEFAULT_TCP_PORT;
  if (argc > 3)
  {
    int port = 0;
    try
    {
      port = std::stoi(argv[3]);
    }
    catch (const std::exception&)
    {
    }
    if (port < 1 || port > 65535)
    {
      std::cerr << "Invalid TCP port '" << argv[3] << "'. It has to be in the range 1-65535." << std::endl
                << "Usage: " << argv[0] << " [robot_ip] [seconds_to_run] [tcp_port] [device_name]" << std::endl;
      return 1;
    }
    tcp_port = static_cast<uint16_t>(port);
  }

  std::string device_name = DEFAULT_DEVICE_NAME;
  if (argc > 4)
  {
    device_name = std::string(argv[4]);
  }

  std::signal(SIGINT, signalHandler);
  std::signal(SIGTERM, signalHandler);

  // Creates the device and connects to the URCap in the background. The device exists as soon as
  // start() returns, independent of the connection state.
  urcl::ToolCommForwarder forwarder(robot_ip, tcp_port, device_name);
  try
  {
    forwarder.start();
  }
  catch (const std::exception& e)
  {
    URCL_LOG_ERROR("Could not start the tool communication forwarder: %s", e.what());
    return 1;
  }
  URCL_LOG_INFO("Tool communication device '%s' -> '%s' created.", device_name.c_str(), forwarder.slaveName().c_str());

  // Not connecting is not an error. The forwarder keeps retrying in the background, e.g. until the
  // URCap is started.
  if (!forwarder.waitForConnection(std::chrono::seconds(2)))
  {
    URCL_LOG_WARN("Not connected to %s:%u yet. Retrying in the background.", robot_ip.c_str(), tcp_port);
  }

  const auto start_time = std::chrono::steady_clock::now();
  while (!g_stop && (seconds_to_run.count() == 0 || std::chrono::steady_clock::now() - start_time < seconds_to_run))
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  // Closes the device and removes the link at device_name.
  forwarder.stop();
  URCL_LOG_INFO("Tool communication forwarder stopped.");
  return 0;
}
