// -- BEGIN LICENSE BLOCK ----------------------------------------------
// Copyright 2023 Universal Robots A/S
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

#include <ur_client_library/ur/dashboard_client.h>
#include <ur_client_library/ur/ur_driver.h>
#include <ur_client_library/example_robot_wrapper.h>
#include <ur_client_library/helpers.h>
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <thread>
#include "test_utils.h"

using namespace urcl;

const std::string SCRIPT_FILE = "../resources/external_control.urscript";
const std::string OUTPUT_RECIPE = "resources/rtde_output_recipe.txt";
const std::string INPUT_RECIPE = "resources/rtde_input_recipe.txt";
const std::vector<std::string> OUTPUT_RECIPE_VECTOR = { "timestamp",
                                                        "actual_q",
                                                        "actual_qd",
                                                        "speed_scaling",
                                                        "target_speed_fraction",
                                                        "runtime_state",
                                                        "actual_TCP_force",
                                                        "actual_TCP_pose",
                                                        "actual_digital_input_bits",
                                                        "actual_digital_output_bits",
                                                        "standard_analog_input0",
                                                        "standard_analog_input1",
                                                        "standard_analog_output0",
                                                        "standard_analog_output1",
                                                        "analog_io_types",
                                                        "tool_mode",
                                                        "tool_analog_input_types",
                                                        "tool_analog_input0",
                                                        "tool_analog_input1",
                                                        "tool_output_voltage",
                                                        "tool_output_current",
                                                        "tool_temperature",
                                                        "robot_mode",
                                                        "safety_mode",
                                                        "robot_status_bits",
                                                        "actual_current",
                                                        "tcp_offset" };
const std::vector<std::string> INPUT_RECIPE_VECTOR = {
  "speed_slider_fraction",
  "speed_slider_mask",
  "standard_digital_output_mask",
  "standard_digital_output",
  "configurable_digital_output_mask",
  "configurable_digital_output",
  "tool_digital_output_mask",
  "tool_digital_output",
  "standard_analog_output_mask",
  "standard_analog_output_type",
  "standard_analog_output_0",
};
const std::string OUTPUT_RECIPE_VECTOR_EXCLUDED_VALUE = "safety_status_bits";
const std::string INPUT_RECIPE_VECTOR_EXCLUDED_VALUE = "standard_analog_output_1";
const std::string CALIBRATION_CHECKSUM = "calib_12788084448423163542";
std::string g_ROBOT_IP = "192.168.56.101";
bool g_HEADLESS = true;

std::unique_ptr<ExampleRobotWrapper> g_my_robot;

class UrDriverTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!(robotVersionLessThan(g_ROBOT_IP, "10.0.0") || g_HEADLESS))
    {
      GTEST_SKIP_("Running URCap tests for PolyScope X is currently not supported.");
    }
    // Setup driver
    g_my_robot = std::make_unique<ExampleRobotWrapper>(g_ROBOT_IP, OUTPUT_RECIPE_VECTOR, INPUT_RECIPE_VECTOR,
                                                       g_HEADLESS, "external_control.urp", SCRIPT_FILE);

    g_my_robot->startRTDECommununication(true);
  }

  void SetUp()
  {
    if (!g_my_robot->isHealthy())
    {
      ASSERT_TRUE(g_my_robot->resendRobotProgram());
      ASSERT_TRUE(g_my_robot->waitForProgramRunning(500));
    }
  }

  void TearDown()
  {
    g_my_robot->getUrDriver()->stopControl();
    g_my_robot->waitForProgramNotRunning(1000);
  }
};

TEST_F(UrDriverTest, read_non_existing_script_file)
{
  const std::string non_existing_script_file = "";
  URCL_SILENCE_DEPRECATED_BEGIN
  EXPECT_THROW(UrDriver::readScriptFile(non_existing_script_file), UrException);
  URCL_SILENCE_DEPRECATED_END
}

TEST_F(UrDriverTest, read_existing_script_file)
{
  char existing_script_file[] = "urscript.XXXXXX";
#ifdef _WIN32
#  define mkstemp _mktemp_s
#endif
  std::ignore = mkstemp(existing_script_file);

  std::ofstream ofs(existing_script_file);
  if (ofs.bad())
  {
    std::cout << "Failed to create temporary files" << std::endl;
    GTEST_FAIL();
  }
  URCL_SILENCE_DEPRECATED_BEGIN
  EXPECT_NO_THROW(UrDriver::readScriptFile(existing_script_file));
  URCL_SILENCE_DEPRECATED_END
  // clean up
  ofs.close();
  std::remove(existing_script_file);
}

TEST_F(UrDriverTest, robot_receive_timeout)
{
  // Robot program should time out after the robot receive timeout, whether it takes exactly 200 ms is not so important
  vector6d_t zeros = { 0, 0, 0, 0, 0, 0 };
  g_my_robot->getUrDriver()->writeJointCommand(zeros, comm::ControlMode::MODE_IDLE, RobotReceiveTimeout::millisec(200));
  EXPECT_TRUE(g_my_robot->waitForProgramNotRunning(400));

  // Start robot program
  g_my_robot->resendRobotProgram();
  EXPECT_TRUE(g_my_robot->waitForProgramRunning(1000));

  // Robot program should time out after the robot receive timeout, whether it takes exactly 200 ms is not so important
  g_my_robot->getUrDriver()->writeFreedriveControlMessage(control::FreedriveControlMessage::FREEDRIVE_NOOP,
                                                          RobotReceiveTimeout::millisec(200));
  EXPECT_TRUE(g_my_robot->waitForProgramNotRunning(400));

  // Start robot program
  g_my_robot->resendRobotProgram();
  EXPECT_TRUE(g_my_robot->waitForProgramRunning(1000));

  // Robot program should time out after the robot receive timeout, whether it takes exactly 200 ms is not so important
  g_my_robot->getUrDriver()->writeTrajectoryControlMessage(control::TrajectoryControlMessage::TRAJECTORY_NOOP, -1,
                                                           RobotReceiveTimeout::millisec(200));
  EXPECT_TRUE(g_my_robot->waitForProgramNotRunning(400));

  // Start robot program
  g_my_robot->resendRobotProgram();
  EXPECT_TRUE(g_my_robot->waitForProgramRunning(1000));

  // Robot program should time out after the robot receive timeout, whether it takes exactly 200 ms is not so important
  g_my_robot->getUrDriver()->writeKeepalive(RobotReceiveTimeout::millisec(200));
  EXPECT_TRUE(g_my_robot->waitForProgramNotRunning(400));
}

TEST_F(UrDriverTest, robot_receive_timeout_off)
{
  // Program should keep running when setting receive timeout off
  g_my_robot->getUrDriver()->writeKeepalive(RobotReceiveTimeout::off());
  EXPECT_FALSE(g_my_robot->waitForProgramNotRunning(1000));

  // Program should keep running when setting receive timeout off
  g_my_robot->getUrDriver()->writeFreedriveControlMessage(control::FreedriveControlMessage::FREEDRIVE_NOOP,
                                                          RobotReceiveTimeout::off());
  EXPECT_FALSE(g_my_robot->waitForProgramNotRunning(1000));

  // Program should keep running when setting receive timeout off
  g_my_robot->getUrDriver()->writeTrajectoryControlMessage(control::TrajectoryControlMessage::TRAJECTORY_NOOP, -1,
                                                           RobotReceiveTimeout::off());
  EXPECT_FALSE(g_my_robot->waitForProgramNotRunning(1000));

  // It shouldn't be possible to set robot receive timeout off, when dealing with realtime commands
  vector6d_t zeros = { 0, 0, 0, 0, 0, 0 };
  g_my_robot->getUrDriver()->writeJointCommand(zeros, comm::ControlMode::MODE_SPEEDJ, RobotReceiveTimeout::off());
  EXPECT_TRUE(g_my_robot->waitForProgramNotRunning(400));
}

TEST_F(UrDriverTest, stop_robot_control)
{
  vector6d_t zeros = { 0, 0, 0, 0, 0, 0 };
  g_my_robot->getUrDriver()->writeJointCommand(zeros, comm::ControlMode::MODE_IDLE, RobotReceiveTimeout::off());

  // Make sure that we can stop the robot control, when robot receive timeout has been set off
  g_my_robot->getUrDriver()->stopControl();
  EXPECT_TRUE(g_my_robot->waitForProgramNotRunning(400));
}

TEST_F(UrDriverTest, target_outside_limits_servoj)
{
  rtde_interface::DataPackage data_pkg(g_my_robot->getUrDriver()->getRTDEOutputRecipe());
  ASSERT_TRUE(g_my_robot->getUrDriver()->getDataPackage(data_pkg));

  urcl::vector6d_t joint_positions_before;
  ASSERT_TRUE(data_pkg.getData("actual_q", joint_positions_before));

  // Create physically unfeasible target
  urcl::vector6d_t joint_target = joint_positions_before;
  joint_target[5] -= 2.5;

  // Send unfeasible targets to the robot
  ASSERT_TRUE(g_my_robot->getUrDriver()->getDataPackage(data_pkg));
  g_my_robot->getUrDriver()->writeJointCommand(joint_target, comm::ControlMode::MODE_SERVOJ,
                                               RobotReceiveTimeout::millisec(200));

  // Ensure that the robot didn't move
  ASSERT_TRUE(g_my_robot->getUrDriver()->getDataPackage(data_pkg));
  urcl::vector6d_t joint_positions;
  ASSERT_TRUE(data_pkg.getData("actual_q", joint_positions));
  for (unsigned int i = 0; i < 6; ++i)
  {
    EXPECT_FLOAT_EQ(joint_positions_before[i], joint_positions[i]);
  }

  // Make sure the program is stopped
  g_my_robot->getUrDriver()->stopControl();
  g_my_robot->waitForProgramNotRunning(1000);
}

TEST_F(UrDriverTest, target_outside_limits_pose)
{
  rtde_interface::DataPackage data_pkg(g_my_robot->getUrDriver()->getRTDEOutputRecipe());
  ASSERT_TRUE(g_my_robot->getUrDriver()->getDataPackage(data_pkg));

  urcl::vector6d_t tcp_pose_before;
  ASSERT_TRUE(data_pkg.getData("actual_TCP_pose", tcp_pose_before));

  // Create physically unfeasible target
  urcl::vector6d_t tcp_target = tcp_pose_before;
  tcp_target[2] += 0.3;

  // Send unfeasible targets to the robot
  ASSERT_TRUE(g_my_robot->getUrDriver()->getDataPackage(data_pkg));
  g_my_robot->getUrDriver()->writeJointCommand(tcp_target, comm::ControlMode::MODE_POSE,
                                               RobotReceiveTimeout::millisec(200));

  // Ensure that the robot didn't move
  ASSERT_TRUE(g_my_robot->getUrDriver()->getDataPackage(data_pkg));
  urcl::vector6d_t tcp_pose;
  ASSERT_TRUE(data_pkg.getData("actual_TCP_pose", tcp_pose));
  for (unsigned int i = 0; i < 6; ++i)
  {
    EXPECT_FLOAT_EQ(tcp_pose_before[i], tcp_pose[i]);
  }

  // Make sure the program is stopped
  g_my_robot->getUrDriver()->stopControl();
  g_my_robot->waitForProgramNotRunning(1000);
}

TEST_F(UrDriverTest, send_robot_program_retry_on_failure)
{
  // Check that sendRobotProgram is robust to the primary stream being disconnected. This is what happens when
  // switching from Remote to Local and back to Remote mode for example.

  // To be able to re-send the robot program we'll have to make sure it isn't running
  g_my_robot->getUrDriver()->stopControl();
  g_my_robot->waitForProgramNotRunning();

  g_my_robot->getUrDriver()->stopPrimaryClientCommunication();

  EXPECT_TRUE(g_my_robot->resendRobotProgram());

  EXPECT_TRUE(g_my_robot->waitForProgramRunning(1000));
}

TEST_F(UrDriverTest, reset_rtde_client)
{
  double target_frequency = 50;
  g_my_robot->getUrDriver()->resetRTDEClient(OUTPUT_RECIPE, INPUT_RECIPE, target_frequency);
  ASSERT_EQ(g_my_robot->getUrDriver()->getControlFrequency(), target_frequency);
}

TEST_F(UrDriverTest, read_error_code)
{
  // Wait until we actually received a package
  std::this_thread::sleep_for(std::chrono::milliseconds(1000));
  std::stringstream cmd;
  cmd << "sec setup():" << std::endl << " protective_stop()" << std::endl << "end";
  EXPECT_TRUE(g_my_robot->getUrDriver()->sendScript(cmd.str()));

  auto error_codes = g_my_robot->getUrDriver()->getErrorCodes();
  while (error_codes.size() == 0)
  {
    error_codes = g_my_robot->getUrDriver()->getErrorCodes();
  }

  ASSERT_EQ(error_codes.size(), 1);
  // Check whether it is a "A protective stop was triggered"
  // https://www.universal-robots.com/manuals/EN/HTML/SW5_21/Content/prod-err-codes/topics/CODE_209.html
  ASSERT_EQ(error_codes.at(0).message_code, 209);
  ASSERT_EQ(error_codes.at(0).message_argument, 0);

  // Wait for after PSTOP before clearing it
  std::this_thread::sleep_for(std::chrono::seconds(6));

  if (g_my_robot->getDashboardClient() != nullptr &&
      *(g_my_robot->getPrimaryClient()->getRobotVersion()) < urcl::VersionInformation::fromString("10.0.0"))
  {
    EXPECT_TRUE(g_my_robot->getDashboardClient()->commandCloseSafetyPopup());
  }
  EXPECT_NO_THROW(g_my_robot->getPrimaryClient()->commandUnlockProtectiveStop());
}

TEST_F(UrDriverTest, set_tcp_offset)
{
  ASSERT_TRUE(g_my_robot->getUrDriver()->setTcpOffset({ 0, 0, 0, 0, 0, 0 }));

  vector6d_t tcp_offset = { 0.1, 0.2, 0.3, 0.4, 0.5, 0.6 };
  ASSERT_TRUE(g_my_robot->getUrDriver()->setTcpOffset(tcp_offset));

  auto check_tcp_offset = [&](const vector6d_t& offset) {
    rtde_interface::DataPackage data_pkg(g_my_robot->getUrDriver()->getRTDEOutputRecipe());
    vector6d_t tcp_offset_received;
    for (int i = 0; i < 10; ++i)
    {
      ASSERT_TRUE(g_my_robot->getUrDriver()->getDataPackage(data_pkg));

      data_pkg.getData("tcp_offset", tcp_offset_received);
      if (tcp_offset_received == offset)
      {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    g_my_robot->getUrDriver()->getDataPackage(data_pkg);
    for (unsigned int i = 0; i < offset.size(); ++i)
    {
      EXPECT_DOUBLE_EQ(tcp_offset_received[i], offset[i]);
    }
  };

  check_tcp_offset(tcp_offset);

  // reset the tcp offset to avoid affecting other tests
  ASSERT_TRUE(g_my_robot->getUrDriver()->setTcpOffset({ 0, 0, 0, 0, 0, 0 }));
  check_tcp_offset(vector6d_t({ 0, 0, 0, 0, 0, 0 }));

  // Stop program on robot
  g_my_robot->getUrDriver()->stopControl();
  g_my_robot->waitForProgramNotRunning(1000);

  // TODO (feex): We cannot see from the outside whether the script command interface is connected. There is a race
  // condition between the reverse interface disconnection callback and the script_command_interface disconnect
  // callback. For now, we will just have to wait a bit to ensure that the script command interface
  // is disconnected before trying to use the script command interface.
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  // Check that we can't set TCP offset when the program isn't running
  ASSERT_FALSE(g_my_robot->getUrDriver()->setTcpOffset(tcp_offset));
}

TEST_F(UrDriverTest, set_target_payload_fallback_script)
{
  g_my_robot->getUrDriver()->stopControl();
  ASSERT_TRUE(g_my_robot->waitForProgramNotRunning(1000));

  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  double mass = 1.0;
  vector3d_t cog = { 0.2, 0.3, 0.1 };
  vector6d_t inertia = { 0.4, 0.7, 0.8, 0.2, 0.5, 0.6 };
  double transition_time = 0.002;

  EXPECT_TRUE(g_my_robot->getUrDriver()->setTargetPayload(mass, cog, inertia, transition_time));

  // restore empty payload
  EXPECT_TRUE(g_my_robot->getUrDriver()->setTargetPayload(0, { 0, 0, 0 }, { 0, 0, 0, 0, 0, 0 }, 0.002));
}

TEST_F(UrDriverTest, set_target_payload)
{
  double mass = 1.0;
  vector3d_t cog = { 0.2, 0.3, 0.1 };
  vector6d_t inertia = { 0.4, 0.7, 0.8, 0.2, 0.5, 0.6 };
  double transition_time = 0.002;

  EXPECT_TRUE(g_my_robot->getUrDriver()->setTargetPayload(mass, cog, inertia, transition_time));

  // restore empty payload
  EXPECT_TRUE(g_my_robot->getUrDriver()->setTargetPayload(0, { 0, 0, 0 }, { 0, 0, 0, 0, 0, 0 }, 0.002));
}

// Older controllers reject tool_output_voltage_2, so it stays out of OUTPUT_RECIPE_VECTOR.
// The value is measured: on a robot it reads e.g. 23 V for 24 V, and with nothing connected it takes
// seconds to decay after switching off. 5 V still tells 0, 24 and 48 V apart.
template <typename Voltages>
void expectToolOutputVoltages2(const Voltages& voltages)
{
  std::vector<std::string> output_recipe = OUTPUT_RECIPE_VECTOR;
  output_recipe.emplace_back("tool_output_voltage_2");
  g_my_robot->getUrDriver()->resetRTDEClient(output_recipe, INPUT_RECIPE_VECTOR);
  g_my_robot->getUrDriver()->startRTDECommunication(true);

  const int32_t tolerance = 5;
  rtde_interface::DataPackage data_pkg(g_my_robot->getUrDriver()->getRTDEOutputRecipe());
  for (const ToolVoltage voltage : voltages)
  {
    ASSERT_TRUE(g_my_robot->getUrDriver()->setToolVoltageT2(voltage));
    int32_t reported = -1;
    bool reached = false;
    try
    {
      urcl::waitFor(
          [&]() {
            return g_my_robot->getUrDriver()->getDataPackage(data_pkg) &&
                   data_pkg.getData("tool_output_voltage_2", reported) &&
                   std::abs(reported - toUnderlying(voltage)) <= tolerance;
          },
          std::chrono::seconds(5));
      reached = true;
    }
    catch (const TimeoutException&)
    {
    }
    EXPECT_TRUE(reached) << "Expected " << toUnderlying(voltage) << " V on T2, the robot reports " << reported << " V";
  }
}

TEST_F(UrDriverTest, set_tool_voltage_t2)
{
  if (g_my_robot->getUrDriver()->getRTDEWriter().getToolFlangeType() != ToolFlangeType::V2)
  {
    GTEST_SKIP() << "The robot does not report Tool Flange V2.";
  }
  expectToolOutputVoltages2(T2_TOOL_VOLTAGES);
}

TEST_F(UrDriverTest, set_tool_voltage_t2_fallback_script)
{
  if (g_my_robot->getUrDriver()->getRTDEWriter().getToolFlangeType() != ToolFlangeType::V2)
  {
    GTEST_SKIP() << "The robot does not report Tool Flange V2.";
  }
  g_my_robot->getUrDriver()->stopControl();
  ASSERT_TRUE(g_my_robot->waitForProgramNotRunning(1000));
  // See set_tcp_offset: the script command interface disconnects shortly after the program stops.
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  expectToolOutputVoltages2(std::array{ ToolVoltage::_24V, ToolVoltage::OFF });
}

TEST_F(UrDriverTest, set_tool_voltage_t2_rejected_without_flange_v2)
{
  if (g_my_robot->getUrDriver()->getRTDEWriter().getToolFlangeType() == ToolFlangeType::V2)
  {
    GTEST_SKIP() << "The robot reports Tool Flange V2.";
  }
  EXPECT_FALSE(g_my_robot->getUrDriver()->setToolVoltageT2(ToolVoltage::_24V));
}

TEST_F(UrDriverTest, set_tool_t2_voltage_invalid_voltage)
{
  // T2 only supports 0, 24, 48 V. 12 V is invalid for T2.
  EXPECT_FALSE(g_my_robot->getUrDriver()->setToolVoltageT2(ToolVoltage::_12V));
}

TEST_F(UrDriverTest, set_tool_voltage_t0_rejects_48v)
{
  // T0 only supports 0, 12, 24 V. 48 V is invalid for T0.
  EXPECT_FALSE(g_my_robot->getUrDriver()->setToolVoltage(ToolVoltage::_48V));
}

TEST(UrDriverInitTest, setting_connection_limits_works_correctly)
{
  UrDriverConfiguration config;
  config.socket_reconnect_attempts = 1;
  config.socket_reconnection_timeout = std::chrono::milliseconds(200);
  config.robot_ip = "192.168.56.100";  // That IP address should not exist on the test network
  config.input_recipe_file = INPUT_RECIPE;
  config.output_recipe_file = OUTPUT_RECIPE;
  config.headless_mode = g_HEADLESS;

  EXPECT_THROW(UrDriver ur_driver(config), UrException);
}

TEST(UrDriverInitTest, no_recipe_throws_error)
{
  UrDriverConfiguration config;
  config.socket_reconnect_attempts = 1;
  config.socket_reconnection_timeout = std::chrono::milliseconds(200);
  config.robot_ip = g_ROBOT_IP;  // That IP address should not exist on the test network
  config.headless_mode = g_HEADLESS;

  EXPECT_THROW(UrDriver ur_driver(config), UrException);
}

TEST(UrDriverInitTest, initialization_from_vectors)
{
  UrDriverConfiguration config;
  config.socket_reconnect_attempts = 1;
  config.socket_reconnection_timeout = std::chrono::milliseconds(200);
  config.robot_ip = g_ROBOT_IP;  // That IP address should not exist on the test network
  config.input_recipe = INPUT_RECIPE_VECTOR;
  config.output_recipe = OUTPUT_RECIPE_VECTOR;
  config.headless_mode = g_HEADLESS;
  config.script_file = SCRIPT_FILE;

  EXPECT_NO_THROW(UrDriver ur_driver(config));
}

TEST(UrDriverInitTest, non_existing_output_recipe_file_throws_exception)
{
  UrDriverConfiguration config;
  config.socket_reconnect_attempts = 1;
  config.socket_reconnection_timeout = std::chrono::milliseconds(200);
  config.robot_ip = g_ROBOT_IP;  // That IP address should not exist on the test network
  config.input_recipe_file = INPUT_RECIPE;
  config.output_recipe_file = " ";
  config.headless_mode = g_HEADLESS;

  EXPECT_THROW(UrDriver ur_driver(config), UrException);
}

TEST(UrDriverInitTest, non_existing_input_recipe_file_does_not_throw_exception)
{
  UrDriverConfiguration config;
  config.socket_reconnect_attempts = 1;
  config.socket_reconnection_timeout = std::chrono::milliseconds(200);
  config.robot_ip = g_ROBOT_IP;  // That IP address should not exist on the test network
  config.output_recipe_file = OUTPUT_RECIPE;
  config.headless_mode = g_HEADLESS;
  config.script_file = SCRIPT_FILE;

  EXPECT_NO_THROW(UrDriver ur_driver(config));
}

TEST(UrDriverInitTest, both_recipe_file_and_vector_select_vector)
{
  UrDriverConfiguration config;
  config.socket_reconnect_attempts = 1;
  config.socket_reconnection_timeout = std::chrono::milliseconds(200);
  config.robot_ip = g_ROBOT_IP;  // That IP address should not exist on the test network
  config.input_recipe_file = INPUT_RECIPE;
  config.output_recipe_file = OUTPUT_RECIPE;
  config.input_recipe = INPUT_RECIPE_VECTOR;
  config.output_recipe = OUTPUT_RECIPE_VECTOR;
  config.headless_mode = g_HEADLESS;
  config.script_file = SCRIPT_FILE;

  auto driver = UrDriver(config);
  auto output_recipe = driver.getRTDEOutputRecipe();
  EXPECT_TRUE(std::find(output_recipe.begin(), output_recipe.end(), OUTPUT_RECIPE_VECTOR_EXCLUDED_VALUE) ==
              output_recipe.end());
  auto input_recipe = driver.getRTDEInputRecipe();
  EXPECT_TRUE(std::find(input_recipe.begin(), input_recipe.end(), INPUT_RECIPE_VECTOR_EXCLUDED_VALUE) ==
              input_recipe.end());
}

TEST(UrDriverInitTest, script_with_vel_acc_placeholder_uses_fine_multiplier)
{
  UrDriverConfiguration config;
  config.robot_ip = g_ROBOT_IP;
  config.input_recipe_file = INPUT_RECIPE;
  config.output_recipe_file = OUTPUT_RECIPE;
  config.headless_mode = g_HEADLESS;
  config.script_file = SCRIPT_FILE;

  UrDriver ur_driver(config);
  EXPECT_EQ(ur_driver.getVelAccMultiplier(), control::TrajectoryPointInterface::MULT_VEL_ACC);
}

TEST(UrDriverInitTest, legacy_script_falls_back_to_joint_state_multiplier)
{
  // Legacy scripts define no dedicated spline vel/acc multiplier.
  std::ifstream ifs(SCRIPT_FILE);
  ASSERT_TRUE(ifs.is_open());
  std::string script((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
  const std::string placeholder = "{{VEL_ACC_REPLACE}}";
  ASSERT_NE(script.find(placeholder), std::string::npos);
  while (script.find(placeholder) != std::string::npos)
  {
    script.replace(script.find(placeholder), placeholder.size(), "{{JOINT_STATE_REPLACE}}");
  }

  const char legacy_script_file[] = "legacy_urscript.HRRW";
  std::ofstream ofs(legacy_script_file);
  ASSERT_TRUE(ofs.is_open());
  ofs << script;
  ofs.close();

  UrDriverConfiguration config;
  config.robot_ip = g_ROBOT_IP;
  config.input_recipe_file = INPUT_RECIPE;
  config.output_recipe_file = OUTPUT_RECIPE;
  config.headless_mode = g_HEADLESS;
  config.script_file = legacy_script_file;

  UrDriver ur_driver(config);
  const int32_t legacy_multiplier = control::ReverseInterface::MULT_JOINTSTATE;
  EXPECT_EQ(ur_driver.getVelAccMultiplier(), legacy_multiplier);

  std::remove(legacy_script_file);
}

TEST(UrDriverInitTest, tool_comm_setup_with_t2_voltage_requires_flange_v2)
{
  // The RTDE robot properties tell whether the robot has Tool Flange V2.
  ToolFlangeType tool_flange = ToolFlangeType::UNKNOWN;
  {
    comm::INotifier notifier;
    rtde_interface::RTDEClient rtde_client(g_ROBOT_IP, notifier, std::vector<std::string>{ "timestamp" },
                                           std::vector<std::string>{});
    ASSERT_TRUE(rtde_client.init());
    if (rtde_client.getVersion().major < 5)
    {
      GTEST_SKIP() << "This robot version does not support the tool communication interface.";
    }
    tool_flange = rtde_client.getWriter().getToolFlangeType();
  }

  UrDriverConfiguration config;
  config.robot_ip = g_ROBOT_IP;
  config.input_recipe = INPUT_RECIPE_VECTOR;
  config.output_recipe = OUTPUT_RECIPE_VECTOR;
  config.headless_mode = g_HEADLESS;
  config.script_file = SCRIPT_FILE;
  config.tool_comm_setup = std::make_unique<ToolCommSetup>();
  config.tool_comm_setup->setToolVoltageT2(ToolVoltage::_24V);

  if (tool_flange == ToolFlangeType::V2)
  {
    EXPECT_NO_THROW(UrDriver ur_driver(config));
  }
  else
  {
    EXPECT_THROW(UrDriver ur_driver(config), UrException)
        << "The robot properties report " << toolFlangeTypeString(tool_flange);
  }
}

TEST(UrDriverInitTest, script_with_move_ids_placeholder_supports_move_ids)
{
  UrDriverConfiguration config;
  config.robot_ip = g_ROBOT_IP;
  config.input_recipe_file = INPUT_RECIPE;
  config.output_recipe_file = OUTPUT_RECIPE;
  config.headless_mode = g_HEADLESS;
  config.script_file = SCRIPT_FILE;

  UrDriver ur_driver(config);
  EXPECT_TRUE(ur_driver.hasMoveIdSupport());
}

TEST(UrDriverInitTest, legacy_script_falls_back_to_no_move_ids)
{
  // Legacy scripts do not declare move identifier support.
  std::ifstream ifs(SCRIPT_FILE);
  ASSERT_TRUE(ifs.is_open());
  std::string script((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
  const std::string placeholder = "{{TRAJECTORY_MOVE_IDS_REPLACE}}";
  ASSERT_NE(script.find(placeholder), std::string::npos);
  while (script.find(placeholder) != std::string::npos)
  {
    script.replace(script.find(placeholder), placeholder.size(), "True");
  }

  const char legacy_script_file[] = "legacy_move_ids_urscript.HRRW";
  std::ofstream ofs(legacy_script_file);
  ASSERT_TRUE(ofs.is_open());
  ofs << script;
  ofs.close();

  UrDriverConfiguration config;
  config.robot_ip = g_ROBOT_IP;
  config.input_recipe_file = INPUT_RECIPE;
  config.output_recipe_file = OUTPUT_RECIPE;
  config.headless_mode = g_HEADLESS;
  config.script_file = legacy_script_file;

  UrDriver ur_driver(config);
  EXPECT_FALSE(ur_driver.hasMoveIdSupport());

  std::remove(legacy_script_file);
}
// TODO we should add more tests for the UrDriver class.

int main(int argc, char* argv[])
{
  ::testing::InitGoogleTest(&argc, argv);

  for (int i = 0; i < argc; i++)
  {
    if (std::string(argv[i]) == "--robot_ip" && i + 1 < argc)
    {
      g_ROBOT_IP = argv[i + 1];
      ++i;
    }
    if (std::string(argv[i]) == "--headless" && i + 1 < argc)
    {
      std::string headless = argv[i + 1];
      g_HEADLESS = headless == "true" || headless == "1" || headless == "True" || headless == "TRUE";
      ++i;
    }
  }

  return RUN_ALL_TESTS();
}
