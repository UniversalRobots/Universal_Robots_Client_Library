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

#include "ur_client_library/exceptions.h"
#include "ur_client_library/log.h"

#include <ur_client_library/ur/dashboard_client.h>
#include <ur_client_library/ur/dashboard_client_implementation_g5.h>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <chrono>
#include <exception>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include "test_utils.h"

using namespace urcl;

// This test mocks all the calls from the G5 DashboardClient implementation. It's main purpose is to validate the
// correct connection of all commands between the DashboardClient and its implementation.

const DashboardResponse SUCCESS_RESPONSE{ true, "Success", {} };

class MockDashboardClientImpl : public DashboardClientImplG5
{
public:
  MockDashboardClientImpl(const std::string& host) : DashboardClientImplG5(host)
  {
  }

  bool connect([[maybe_unused]] const size_t max_num_tries,
               [[maybe_unused]] const std::chrono::milliseconds reconnection_time) override
  {
    return true;  // Simulate a successful connection
  }

  MOCK_METHOD(DashboardResponse, commandAddToLog, (const std::string&), (override));
  MOCK_METHOD(DashboardResponse, commandBrakeRelease, (), (override));
  MOCK_METHOD(DashboardResponse, commandClearOperationalMode, (), (override));
  MOCK_METHOD(DashboardResponse, commandClosePopup, (), (override));
  MOCK_METHOD(DashboardResponse, commandCloseSafetyPopup, (), (override));
  MOCK_METHOD(DashboardResponse, commandGenerateFlightReport, (const std::string&), (override));
  MOCK_METHOD(DashboardResponse, commandGenerateSupportFile, (const std::string&), (override));
  MOCK_METHOD(DashboardResponse, commandDownloadSupportFiles, (const std::string&), (override));
  MOCK_METHOD(DashboardResponse, commandGetLoadedProgram, (), (override));
  MOCK_METHOD(DashboardResponse, commandGetOperationalMode, (), (override));
  MOCK_METHOD(DashboardResponse, commandGetRobotModel, (), (override));
  MOCK_METHOD(DashboardResponse, commandGetSerialNumber, (), (override));
  MOCK_METHOD(DashboardResponse, commandGetUserRole, (), (override));
  MOCK_METHOD(DashboardResponse, commandIsInRemoteControl, (), (override));
  MOCK_METHOD(DashboardResponse, commandIsProgramSaved, (), (override));
  MOCK_METHOD(DashboardResponse, commandLoadInstallation, (const std::string&), (override));
  MOCK_METHOD(DashboardResponse, commandLoadProgram, (const std::string& program_name), (override));
  MOCK_METHOD(DashboardResponse, commandPause, (), (override));
  MOCK_METHOD(DashboardResponse, commandPlay, (), (override));
  MOCK_METHOD(DashboardResponse, commandPolyscopeVersion, (), (override));
  MOCK_METHOD(DashboardResponse, commandPopup, (const std::string&, const std::string&), (override));
  MOCK_METHOD(DashboardResponse, commandPowerOff, (), (override));
  MOCK_METHOD(DashboardResponse, commandPowerOn, (const std::chrono::duration<double> timeout), (override));
  MOCK_METHOD(DashboardResponse, commandProgramState, (), (override));
  MOCK_METHOD(DashboardResponse, commandQuit, (), (override));
  MOCK_METHOD(DashboardResponse, commandRestartSafety, (), (override));
  MOCK_METHOD(DashboardResponse, commandRobotMode, (), (override));
  MOCK_METHOD(DashboardResponse, commandRunning, (), (override));
  MOCK_METHOD(DashboardResponse, commandSafetyMode, (), (override));
  MOCK_METHOD(DashboardResponse, commandSafetyStatus, (), (override));
  MOCK_METHOD(DashboardResponse, commandSaveLog, (), (override));
  MOCK_METHOD(DashboardResponse, commandSetOperationalMode, (const std::string&), (override));
  MOCK_METHOD(DashboardResponse, commandSetUserRole, (const std::string&), (override));
  MOCK_METHOD(DashboardResponse, commandShutdown, (), (override));
  MOCK_METHOD(DashboardResponse, commandStop, (), (override));
  MOCK_METHOD(DashboardResponse, commandUnlockProtectiveStop, (), (override));
  MOCK_METHOD(DashboardResponse, commandGetProgramList, (), (override));
  MOCK_METHOD(DashboardResponse, commandUploadProgram, (const std::string&), (override));
  MOCK_METHOD(DashboardResponse, commandUpdateProgram, (const std::string&), (override));
  MOCK_METHOD(DashboardResponse, commandDownloadProgram, (const std::string&, const std::string&), (override));

  void setPolyscopeVersion(const std::string& version)
  {
    polyscope_version_ = VersionInformation::fromString(version);
  }
};

class TestableDashboardClient : public DashboardClient
{
public:
  TestableDashboardClient(const std::string& host) : DashboardClient(host, DashboardClient::ClientPolicy::G5)
  {
    impl_ = std::make_shared<MockDashboardClientImpl>(host);
  }

  std::shared_ptr<MockDashboardClientImpl> getImplPtr()
  {
    return std::static_pointer_cast<MockDashboardClientImpl>(impl_);
  }
};

class DashboardClientTest : public ::testing::Test
{
protected:
  void SetUp()
  {
    dashboard_client_.reset(new TestableDashboardClient("1.2.3.4"));
  }

  void TearDown()
  {
    dashboard_client_.reset();
  }

  std::unique_ptr<TestableDashboardClient> dashboard_client_;
};

TEST_F(DashboardClientTest, connect)
{
  EXPECT_TRUE(dashboard_client_->connect());
  auto mine = dashboard_client_->getImplPtr();
  EXPECT_CALL(*mine, commandCloseSafetyPopup()).WillOnce(testing::Return(SUCCESS_RESPONSE));
  EXPECT_TRUE(dashboard_client_->commandCloseSafetyPopup());
}

TEST_F(DashboardClientTest, run_program)
{
  EXPECT_TRUE(dashboard_client_->connect());

  const auto impl = dashboard_client_->getImplPtr();

  EXPECT_CALL(*impl, commandLoadProgram("wait_program.urp")).WillOnce([](const std::string& str) {
    return DashboardResponse{ true, "Program loaded: " + str, { { "program_name", str } } };
  });
  EXPECT_CALL(*impl, commandPowerOn(std::chrono::duration<double>(1))).WillOnce(testing::Return(SUCCESS_RESPONSE));
  EXPECT_CALL(*impl, commandPlay()).Times(2).WillRepeatedly(testing::Return(SUCCESS_RESPONSE));
  EXPECT_CALL(*impl, commandPowerOff()).Times(2).WillRepeatedly(testing::Return(SUCCESS_RESPONSE));
  EXPECT_CALL(*impl, commandBrakeRelease()).WillOnce(testing::Return(SUCCESS_RESPONSE));
  EXPECT_CALL(*impl, commandPause()).WillOnce(testing::Return(SUCCESS_RESPONSE));
  EXPECT_CALL(*impl, commandRunning())
      .Times(2)
      .WillOnce([]() {
        DashboardResponse response;
        response.ok = true;
        response.data["running"] = true;  // Simulate that the program is running
        return response;
      })
      .WillOnce([]() {
        DashboardResponse response;
        response.ok = true;
        response.data["running"] = false;  // Simulate that the program is not running
        return response;
      });
  EXPECT_CALL(*impl, commandStop()).WillOnce(testing::Return(SUCCESS_RESPONSE));
  EXPECT_CALL(*impl, commandIsProgramSaved())
      .WillOnce(testing::Return(DashboardResponse{ true, "true", { { "saved", true } } }));
  EXPECT_CALL(*impl, commandQuit()).WillOnce(testing::Return(SUCCESS_RESPONSE));
  EXPECT_CALL(*impl, commandShutdown()).WillOnce(testing::Return(SUCCESS_RESPONSE));

  EXPECT_TRUE(dashboard_client_->commandLoadProgram("wait_program.urp"));
  EXPECT_TRUE(dashboard_client_->commandPowerOff());
  EXPECT_TRUE(dashboard_client_->commandPowerOn(std::chrono::duration<double>(1)));
  EXPECT_TRUE(dashboard_client_->commandBrakeRelease());
  EXPECT_TRUE(dashboard_client_->commandPlay());
  EXPECT_TRUE(dashboard_client_->commandPause());
  EXPECT_TRUE(dashboard_client_->commandPlay());
  EXPECT_TRUE(dashboard_client_->commandRunning());
  EXPECT_TRUE(dashboard_client_->commandStop());
  EXPECT_FALSE(dashboard_client_->commandRunning());
  EXPECT_TRUE(dashboard_client_->commandPowerOff());
  EXPECT_TRUE(dashboard_client_->commandIsProgramSaved());
  EXPECT_TRUE(dashboard_client_->commandQuit());
  EXPECT_TRUE(dashboard_client_->commandShutdown());
}

TEST_F(DashboardClientTest, load_installation)
{
  EXPECT_TRUE(dashboard_client_->connect());
  const auto impl = dashboard_client_->getImplPtr();
  EXPECT_CALL(*impl, commandLoadInstallation("default.installation")).WillOnce(testing::Return(SUCCESS_RESPONSE));
  EXPECT_TRUE(dashboard_client_->commandLoadInstallation("default.installation"));
}

TEST_F(DashboardClientTest, popup)
{
  EXPECT_TRUE(dashboard_client_->connect());
  const auto impl = dashboard_client_->getImplPtr();
  EXPECT_CALL(*impl, commandPopup("Test Popup", "Test")).WillOnce(testing::Return(SUCCESS_RESPONSE));
  EXPECT_CALL(*impl, commandClosePopup()).WillOnce(testing::Return(SUCCESS_RESPONSE));
  EXPECT_TRUE(dashboard_client_->commandPopup("Test Popup", "Test"));
  EXPECT_TRUE(dashboard_client_->commandClosePopup());
}

TEST_F(DashboardClientTest, log_and_getters)
{
  std::string msg;
  EXPECT_TRUE(dashboard_client_->connect());
  const auto impl = dashboard_client_->getImplPtr();
  EXPECT_CALL(*impl, commandAddToLog("Testing Log:")).WillOnce(testing::Return(SUCCESS_RESPONSE));
  EXPECT_CALL(*impl, commandPolyscopeVersion()).WillOnce(testing::Return(DashboardResponse{ true, "5.6.0", {} }));
  EXPECT_CALL(*impl, commandRobotMode())
      .WillOnce(testing::Return(DashboardResponse{ true, "Robotmode: POWER_OFF", {} }));
  EXPECT_CALL(*impl, commandGetLoadedProgram())
      .WillOnce(testing::Return(DashboardResponse{ true, "Loaded program: wait_program.urp", {} }));
  EXPECT_CALL(*impl, commandProgramState())
      .WillOnce(testing::Return(DashboardResponse{ true, "STOPPED wait_program.urp", {} }));
  EXPECT_CALL(*impl, commandSaveLog()).WillOnce(testing::Return(SUCCESS_RESPONSE));

  EXPECT_TRUE(dashboard_client_->commandAddToLog("Testing Log:"));
  EXPECT_TRUE(dashboard_client_->commandPolyscopeVersion(msg));
  EXPECT_TRUE(dashboard_client_->commandRobotMode(msg));
  EXPECT_TRUE(dashboard_client_->commandGetLoadedProgram(msg));
  EXPECT_TRUE(dashboard_client_->commandProgramState(msg));
  EXPECT_TRUE(dashboard_client_->commandSaveLog());
}

TEST_F(DashboardClientTest, flight_report_and_support_file)
{
  EXPECT_TRUE(dashboard_client_->connect());
  const auto impl = dashboard_client_->getImplPtr();
  EXPECT_CALL(*impl, commandGenerateFlightReport("")).WillOnce(testing::Return(SUCCESS_RESPONSE));
  EXPECT_CALL(*impl, commandGenerateSupportFile(".")).WillOnce(testing::Return(SUCCESS_RESPONSE));
  EXPECT_TRUE(dashboard_client_->commandGenerateFlightReport(""));
  EXPECT_TRUE(dashboard_client_->commandGenerateSupportFile("."));
}

TEST_F(DashboardClientTest, download_support_files)
{
  EXPECT_TRUE(dashboard_client_->connect());
  const auto impl = dashboard_client_->getImplPtr();
  EXPECT_CALL(*impl, commandDownloadSupportFiles("/tmp/support.zip")).WillOnce(testing::Return(SUCCESS_RESPONSE));
  EXPECT_TRUE(dashboard_client_->commandDownloadSupportFiles("/tmp/support.zip"));
}

TEST_F(DashboardClientTest, version_specific_calls)
{
  // Since we mock everything, we can call all version-specific calls in this test.
  EXPECT_TRUE(dashboard_client_->connect());
  const auto impl = dashboard_client_->getImplPtr();
  EXPECT_CALL(*impl, commandSafetyStatus())
      .WillOnce(testing::Return(DashboardResponse{ true, "Safety status: NORMAL", {} }));
  EXPECT_CALL(*impl, commandSetUserRole("PROGRAMMER")).WillOnce(testing::Return(SUCCESS_RESPONSE));
  EXPECT_CALL(*impl, commandGetUserRole()).WillOnce(testing::Return(DashboardResponse{ true, "PROGRAMMER", {} }));

  std::string msg, user_role;
  EXPECT_TRUE(dashboard_client_->commandSafetyStatus(msg));
  EXPECT_TRUE(dashboard_client_->commandSetUserRole("PROGRAMMER"));
  EXPECT_TRUE(dashboard_client_->commandGetUserRole(user_role));
}

TEST_F(DashboardClientTest, safety_mode_and_protective_stop)
{
  EXPECT_TRUE(dashboard_client_->connect());
  const auto impl = dashboard_client_->getImplPtr();
  EXPECT_CALL(*impl, commandSafetyMode())
      .WillOnce(testing::Return(DashboardResponse{ true, "Safetymode: NORMAL", { { "safety_mode", "NORMAL" } } }));
  EXPECT_CALL(*impl, commandUnlockProtectiveStop()).WillOnce(testing::Return(SUCCESS_RESPONSE));
  EXPECT_CALL(*impl, commandCloseSafetyPopup()).WillOnce(testing::Return(SUCCESS_RESPONSE));

  std::string safety_mode;
  EXPECT_TRUE(dashboard_client_->commandSafetyMode(safety_mode));
  EXPECT_EQ(safety_mode, "NORMAL");
  EXPECT_TRUE(dashboard_client_->commandUnlockProtectiveStop());
  EXPECT_TRUE(dashboard_client_->commandCloseSafetyPopup());
}

TEST_F(DashboardClientTest, restart_safety)
{
  ASSERT_TRUE(dashboard_client_->connect());
  const auto impl = dashboard_client_->getImplPtr();
  EXPECT_CALL(*impl, commandRestartSafety()).WillOnce(testing::Return(SUCCESS_RESPONSE));
  ASSERT_TRUE(dashboard_client_->commandRestartSafety());
}

TEST_F(DashboardClientTest, operational_mode)
{
  ASSERT_TRUE(dashboard_client_->connect());
  const auto impl = dashboard_client_->getImplPtr();

  EXPECT_CALL(*impl, commandSetOperationalMode("AUTOMATIC")).WillOnce(testing::Return(SUCCESS_RESPONSE));
  EXPECT_CALL(*impl, commandGetOperationalMode()).WillOnce(testing::Return(DashboardResponse{ true, "AUTOMATIC", {} }));
  EXPECT_CALL(*impl, commandClearOperationalMode()).WillOnce(testing::Return(SUCCESS_RESPONSE));
  EXPECT_CALL(*impl, commandIsInRemoteControl())
      .WillOnce(testing::Return(DashboardResponse{ true, "false", { { "remote_control", false } } }));

  std::string operational_mode;
  ASSERT_TRUE(dashboard_client_->commandSetOperationalMode("AUTOMATIC"));
  EXPECT_TRUE(dashboard_client_->commandGetOperationalMode(operational_mode));
  ASSERT_TRUE(dashboard_client_->commandClearOperationalMode());
  EXPECT_FALSE(dashboard_client_->commandIsInRemoteControl());
}

TEST_F(DashboardClientTest, get_robot_info)
{
  ASSERT_TRUE(dashboard_client_->connect());
  const auto impl = dashboard_client_->getImplPtr();

  EXPECT_CALL(*impl, commandGetRobotModel())
      .WillOnce(testing::Return(DashboardResponse{ true, "UR10e", { { "robot_model", "UR10e" } } }));
  EXPECT_CALL(*impl, commandGetSerialNumber())
      .WillOnce(testing::Return(DashboardResponse{ true, "20235212345", { { "serial_number", "20235212345" } } }));

  std::string robot_model;
  std::string serial_number;
  ASSERT_TRUE(dashboard_client_->commandGetRobotModel(robot_model));
  ASSERT_TRUE(dashboard_client_->commandGetSerialNumber(serial_number));
}

TEST_F(DashboardClientTest, assert_version)
{
  ASSERT_TRUE(dashboard_client_->connect());
  const auto impl = dashboard_client_->getImplPtr();

  // Set a valid version
  impl->setPolyscopeVersion("5.6.0");
  EXPECT_NO_THROW(dashboard_client_->assertVersion("5.2.0", "3.15.1", "foobar"));
  impl->setPolyscopeVersion("5.12.0");
  EXPECT_NO_THROW(dashboard_client_->assertVersion("5.2.0", "3.15.1", "foobar"));
  EXPECT_THROW(dashboard_client_->assertVersion("-", "3.15.1", "foobar"), UrException);
  impl->setPolyscopeVersion("5.1.0");
  EXPECT_THROW(dashboard_client_->assertVersion("5.2.0", "3.15.1", "foobar"), UrException);
  impl->setPolyscopeVersion("3.5.0");
  EXPECT_THROW(dashboard_client_->assertVersion("5.2.0", "3.15.1", "foobar"), UrException);
  EXPECT_THROW(dashboard_client_->assertVersion("5.2.0", "-", "foobar"), UrException);
}

TEST_F(DashboardClientTest, set_receive_timeout)
{
  timeval expected_tv;
  expected_tv.tv_sec = 30;
  expected_tv.tv_usec = 0;
  dashboard_client_->setReceiveTimeout(expected_tv);
  EXPECT_TRUE(dashboard_client_->connect());

  // Ensure that the receive timeout hasn't been overwritten
  timeval actual_tv = dashboard_client_->getConfiguredReceiveTimeout();
  EXPECT_EQ(expected_tv.tv_sec, actual_tv.tv_sec);
  EXPECT_EQ(expected_tv.tv_usec, actual_tv.tv_usec);
}

TEST_F(DashboardClientTest, X_program_api)
{
  EXPECT_TRUE(dashboard_client_->connect());
  const auto impl = dashboard_client_->getImplPtr();

  EXPECT_CALL(*impl, commandUploadProgram("test_prog")).WillOnce([]() {
    DashboardResponse response;
    response.ok = true;
    return response;
  });
  EXPECT_TRUE(dashboard_client_->commandUploadProgramWithResponse("test_prog").ok);

  EXPECT_CALL(*impl, commandUpdateProgram("test_prog")).WillOnce([]() {
    DashboardResponse response;
    response.ok = true;
    return response;
  });
  EXPECT_TRUE(dashboard_client_->commandUpdateProgramWithResponse("test_prog").ok);

  EXPECT_CALL(*impl, commandDownloadProgram("test_prog", "/tmp/test_prog.urpx")).WillOnce([]() {
    DashboardResponse response;
    response.ok = true;
    return response;
  });
  EXPECT_TRUE(dashboard_client_->commandDownloadProgramWithResponse("test_prog", "/tmp/test_prog.urpx").ok);

  EXPECT_CALL(*impl, commandGetProgramList()).WillOnce([]() {
    DashboardResponse response;
    response.ok = true;
    response.data["programs"] =
        std::vector<urcl::ProgramInformation>{ { 123, "this is no program", 456, 789, "fake prog", "FINAL" } };
    return response;
  });
  auto response = dashboard_client_->commandGetProgramListWithResponse();
  EXPECT_TRUE(response.ok);
  auto prog = std::get<std::vector<urcl::ProgramInformation>>(response.data["programs"])[0];
  EXPECT_EQ(prog.createdDate, 123);
  EXPECT_EQ(prog.description, "this is no program");
  EXPECT_EQ(prog.lastModifiedDate, 456);
  EXPECT_EQ(prog.lastSavedDate, 789);
  EXPECT_EQ(prog.name, "fake prog");
  EXPECT_EQ(prog.programState, "FINAL");
}

// A dashboard peer may accept TCP but never send the welcome line. A deliberate
// disconnect must end that receive without waiting for its ten-second timeout.
TEST(DashboardClientWelcomeTest, disconnect_interrupts_silent_welcome)
{
  TestableTcpServer server(0);
  server.start();
  DashboardClientImplG5 client("127.0.0.1", server.getPort());
  bool connected = false;
  std::exception_ptr connection_error;
  std::thread connection([&]() {
    try
    {
      connected = client.connect(1);
    }
    catch (...)
    {
      connection_error = std::current_exception();
    }
  });

  const bool accepted = server.waitForConnectionCallback(5000);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto started = std::chrono::steady_clock::now();
  client.disconnect();
  connection.join();
  const auto elapsed = std::chrono::steady_clock::now() - started;

  ASSERT_TRUE(accepted) << "The loopback dashboard server did not accept the connection";
  if (connection_error)
  {
    std::rethrow_exception(connection_error);
  }
  EXPECT_FALSE(connected);
  EXPECT_LT(elapsed, std::chrono::seconds(3));
}

// A missing welcome is a failed connection attempt, not a connected socket
// that leaves every later external connect() unable to try again.
TEST(DashboardClientWelcomeTest, welcome_timeout_allows_external_retry)
{
  TestableTcpServer server(0);
  server.start();
  DashboardClientImplG5 client("127.0.0.1", server.getPort());

  const auto first_started = std::chrono::steady_clock::now();
  const bool first_connected = client.connect(1);
  const auto first_elapsed = std::chrono::steady_clock::now() - first_started;
  const bool first_accepted = server.waitForConnectionCallback(1000);
  const bool first_disconnected = server.waitForDisconnectionCallback(1000);

  bool second_connected = false;
  std::exception_ptr connection_error;
  std::thread second_attempt([&]() {
    try
    {
      second_connected = client.connect(1);
    }
    catch (...)
    {
      connection_error = std::current_exception();
    }
  });

  const bool second_accepted = server.waitForConnectionCallback(1000);
  bool greeting_sent = false;
  bool version_requested = false;
  bool version_sent = false;
  if (second_accepted)
  {
    const std::string greeting = "Connected: Universal Robots Dashboard Server\n";
    size_t written = 0;
    greeting_sent = server.write(reinterpret_cast<const uint8_t*>(greeting.data()), greeting.size(), written) &&
                    written == greeting.size();
    if (greeting_sent)
    {
      version_requested = server.waitForMessageCallback(2000);
    }
    if (version_requested)
    {
      const std::string version = "URSoftware 5.12.0.1 (validation)\n";
      version_sent = server.write(reinterpret_cast<const uint8_t*>(version.data()), version.size(), written) &&
                     written == version.size();
    }
  }
  if (!second_accepted || !greeting_sent || !version_requested || !version_sent)
  {
    client.disconnect();
  }
  second_attempt.join();

  EXPECT_TRUE(first_accepted);
  EXPECT_FALSE(first_connected);
  EXPECT_LT(first_elapsed, std::chrono::seconds(13));
  EXPECT_TRUE(first_disconnected) << "The timed-out welcome left the socket connected";
  EXPECT_TRUE(second_accepted) << "The next connect() never reached the dashboard server";
  EXPECT_TRUE(greeting_sent);
  EXPECT_TRUE(version_requested);
  EXPECT_TRUE(version_sent);
  if (connection_error)
  {
    std::rethrow_exception(connection_error);
  }
  EXPECT_TRUE(second_connected);
}

// A long-running command whose answer never arrives must not leave its long receive timeout behind.
TEST(DashboardClientG5ReceiveTimeoutTest, failing_long_command_restores_configured_receive_timeout)
{
  auto server = std::make_unique<TestableTcpServer>(29999);
  server->start();
  DashboardClientImplG5 client("127.0.0.1");
  client.setReceiveTimeout(timeval{ 2, 0 });

  bool connected = false;
  std::exception_ptr connection_error;
  std::thread connection([&]() {
    try
    {
      connected = client.connect(1);
    }
    catch (...)
    {
      connection_error = std::current_exception();
    }
  });
  bool handshake_done = false;
  if (server->waitForConnectionCallback(2000))
  {
    size_t written = 0;
    const std::string greeting = "Connected: Universal Robots Dashboard Server\n";
    const std::string version = "URSoftware 5.12.0.1 (validation)\n";
    handshake_done = server->write(reinterpret_cast<const uint8_t*>(greeting.data()), greeting.size(), written) &&
                     server->waitForMessageCallback(2000) &&
                     server->write(reinterpret_cast<const uint8_t*>(version.data()), version.size(), written);
  }
  if (!handshake_done)
  {
    client.disconnect();
  }
  connection.join();
  if (connection_error)
  {
    std::rethrow_exception(connection_error);
  }
  ASSERT_TRUE(handshake_done);
  ASSERT_TRUE(connected);

  // The server goes away while the client waits for the flight report, so the read fails.
  std::thread server_shutdown([&]() {
    server->waitForMessageCallback(2000);
    server->shutdown();
  });
  std::string timeout_message;
  try
  {
    client.commandGenerateFlightReport("");
  }
  catch (const TimeoutException& e)
  {
    timeout_message = e.what();
  }
  server_shutdown.join();

  // The exception reports the timeout that was active for the command, not the configured one.
  EXPECT_NE(timeout_message.find("Configured timeout: 180 sec"), std::string::npos) << timeout_message;

  const timeval timeout = client.getConfiguredReceiveTimeout();
  EXPECT_EQ(timeout.tv_sec, 2);
  EXPECT_EQ(timeout.tv_usec, 0);
}

class QueryVersionDashboardClient : public DashboardClientImplG5
{
public:
  using DashboardClientImplG5::DashboardClientImplG5;
  std::string reply;

  std::string sendAndReceive(const std::string&) override
  {
    return reply;
  }

  VersionInformation queryVersion()
  {
    return queryPolyScopeVersion();
  }
};

TEST(DashboardClientG5VersionParse, valid_software_version_parses)
{
  QueryVersionDashboardClient client("127.0.0.1");
  client.reply = "URSoftware 5.15.0 (a2025)";
  const auto version = client.queryVersion();
  EXPECT_EQ(version.major, 5u);
  EXPECT_EQ(version.minor, 15u);
  EXPECT_EQ(version.bugfix, 0u);
}

TEST(DashboardClientG5VersionParse, malformed_replies_throw_ur_exception)
{
  QueryVersionDashboardClient client("127.0.0.1");
  const std::vector<std::string> replies = {
    "URSoftware 99999999999999999999.1.1 (a2025)",
    "URSoftware 5.15.0junk (a2025)",
    "URSoftware -1.1.1 (a2025)",
    "URSoftware 5 (a2025)",
    "URSoftware 5.15.0.1.2 (a2025)",
    "URSoftware  (a2025)",
    "not a version reply",
    "",
  };
  for (const auto& reply : replies)
  {
    client.reply = reply;
    EXPECT_THROW(client.queryVersion(), UrException) << "reply: " << reply;
  }
}

// Answers like a dashboard server that loads every program and installation it is asked for.
class LoadFileDashboardClient : public DashboardClientImplG5
{
public:
  LoadFileDashboardClient() : DashboardClientImplG5("127.0.0.1")
  {
    polyscope_version_ = VersionInformation::fromString("5.15.0");
  }

  std::string sendAndReceive(const std::string& command) override
  {
    const std::string load_installation = "load installation ";
    const std::string load_program = "load ";
    if (command.rfind(load_installation, 0) == 0)
    {
      return "Loading installation: /programs/" + command.substr(load_installation.size());
    }
    if (command.rfind(load_program, 0) == 0)
    {
      loaded_program_ = command.substr(load_program.size());
      return "Loading program: /programs/" + loaded_program_;
    }
    if (command == "programState")
    {
      return "STOPPED " + loaded_program_;
    }
    return "";
  }

private:
  std::string loaded_program_;
};

// File names are plain text. Characters with a meaning in regular expressions must not change
// whether the answer of the dashboard server is accepted.
TEST(DashboardClientG5LoadFileTest, file_names_with_regex_characters_can_be_loaded)
{
  LoadFileDashboardClient client;
  const std::vector<std::string> names = { "plain", "pick+place", "copy (1)", "part[2]", "what?", "a|b", "{x}^*" };
  for (const auto& name : names)
  {
    const DashboardResponse program_response = client.commandLoadProgram(name + ".urp");
    EXPECT_TRUE(program_response.ok) << "program: " << name << ".urp, message: " << program_response.message;

    const DashboardResponse installation_response = client.commandLoadInstallation(name + ".installation");
    EXPECT_TRUE(installation_response.ok)
        << "installation: " << name << ".installation, message: " << installation_response.message;
  }
}

namespace
{
struct MockG5ConnectResult
{
  bool connected = false;
  bool threw = false;
  std::string exception_what;
};

MockG5ConnectResult connectAgainstVersionReply(DashboardClientImplG5& client, TestableTcpServer& server,
                                               const std::string& version_line)
{
  MockG5ConnectResult result;
  std::exception_ptr connection_error;
  std::thread connection([&]() {
    try
    {
      result.connected = client.connect(1);
    }
    catch (...)
    {
      connection_error = std::current_exception();
    }
  });

  const bool accepted = server.waitForConnectionCallback(5000);
  bool greeting_sent = false;
  bool version_requested = false;
  bool version_sent = false;
  if (accepted)
  {
    const std::string greeting = "Connected: Universal Robots Dashboard Server\n";
    size_t written = 0;
    greeting_sent = server.write(reinterpret_cast<const uint8_t*>(greeting.data()), greeting.size(), written) &&
                    written == greeting.size();
    if (greeting_sent)
    {
      version_requested = server.waitForMessageCallback(2000);
    }
    if (version_requested)
    {
      std::string version = version_line;
      if (version.empty() || version.back() != '\n')
      {
        version.push_back('\n');
      }
      version_sent = server.write(reinterpret_cast<const uint8_t*>(version.data()), version.size(), written) &&
                     written == version.size();
    }
  }
  if (!accepted || !greeting_sent || !version_requested || !version_sent)
  {
    client.disconnect();
  }
  connection.join();
  if (connection_error)
  {
    result.threw = true;
    try
    {
      std::rethrow_exception(connection_error);
    }
    catch (const std::exception& e)
    {
      result.exception_what = e.what();
    }
  }
  return result;
}

MockG5ConnectResult connectAgainstVersionReply(const std::string& version_line)
{
  TestableTcpServer server(0);
  server.start();
  DashboardClientImplG5 client("127.0.0.1", server.getPort());
  auto result = connectAgainstVersionReply(client, server, version_line);
  client.disconnect();
  return result;
}
}  // namespace

TEST(DashboardClientWelcomeTest, valid_version_reply_connects)
{
  const auto result = connectAgainstVersionReply("URSoftware 5.15.0 (a2025)");
  EXPECT_FALSE(result.threw) << result.exception_what;
  EXPECT_TRUE(result.connected);
}

TEST(DashboardClientWelcomeTest, malformed_version_reply_fails_connect_without_throwing)
{
  const std::vector<std::string> poison_replies = {
    "URSoftware 99999999999999999999.1.1 (a2025)",
    "URSoftware 5.15.0junk (a2025)",
    "URSoftware -1.1.1 (a2025)",
    "URSoftware 5 (a2025)",
    "URSoftware 5.15.0.1.2 (a2025)",
    "not a version reply",
    "URSoftware  (a2025)",
  };
  for (const auto& reply : poison_replies)
  {
    const auto result = connectAgainstVersionReply(reply);
    EXPECT_FALSE(result.threw) << "reply: " << reply << " exception: " << result.exception_what;
    EXPECT_FALSE(result.connected) << "reply: " << reply;
  }
}

TEST(DashboardClientWelcomeTest, connect_can_retry_after_malformed_version_reply)
{
  TestableTcpServer server(0);
  server.start();
  DashboardClientImplG5 client("127.0.0.1", server.getPort());

  const auto poisoned = connectAgainstVersionReply(client, server, "URSoftware 99999999999999999999.1.1 (a2025)");
  EXPECT_FALSE(poisoned.threw) << poisoned.exception_what;
  EXPECT_FALSE(poisoned.connected);
  EXPECT_TRUE(server.waitForDisconnectionCallback(1000)) << "The failed version query left the socket connected";

  const auto recovered = connectAgainstVersionReply(client, server, "URSoftware 5.15.0 (a2025)");
  EXPECT_FALSE(recovered.threw) << recovered.exception_what;
  EXPECT_TRUE(recovered.connected);
}

int main(int argc, char* argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  urcl::setLogLevel(urcl::LogLevel::DEBUG);

  return RUN_ALL_TESTS();
}
