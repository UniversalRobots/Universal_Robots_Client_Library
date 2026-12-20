cmake_minimum_required(VERSION 3.14.0)


project(ur_client_library_tests)


include(FetchContent)
FetchContent_Declare(
  googletest
  GIT_REPOSITORY https://github.com/google/googletest.git
  GIT_TAG        v1.17.0
)
# For Windows: Prevent overriding the parent project's compiler/linker settings
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

add_executable(fake_rtde_server fake_rtde_server.cpp fake_rtde_server_main.cpp)
target_link_libraries(fake_rtde_server PRIVATE ur_client_library::urcl)

add_executable(fake_primary_server fake_primary_server.cpp fake_primary_server_main.cpp)
target_link_libraries(fake_primary_server PRIVATE ur_client_library::urcl)

include(GoogleTest)

option(INTEGRATION_TESTS "Build the integration tests that require a running robot / URSim" OFF)
set(INTEGRATION_TESTS_ROBOT_IP "" CACHE STRING "If set, override the default robot IP (192.168.56.101) compiled into each integration test main() by passing --robot_ip <ip> to every ctest-registered integration test.")
# Build Tests
if (INTEGRATION_TESTS)
  # Integration tests require a reachable robot / URSim. The compiled-in default
  # address is 192.168.56.101; configure with -DINTEGRATION_TESTS_ROBOT_IP=<ip>
  # to override (e.g. 127.0.0.1 for a host-networked URSim).
  set(INTEGRATION_TESTS_ROBOT_IP_ARG "")
  if(INTEGRATION_TESTS_ROBOT_IP)
    set(INTEGRATION_TESTS_ROBOT_IP_ARG --robot_ip ${INTEGRATION_TESTS_ROBOT_IP})
  endif()

  add_executable(rtde_tests test_rtde_client.cpp fake_rtde_server.cpp)
  target_link_libraries(rtde_tests PRIVATE ur_client_library::urcl GTest::gmock_main)
  gtest_add_tests(TARGET      rtde_tests
                  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                  EXTRA_ARGS ${INTEGRATION_TESTS_ROBOT_IP_ARG}
  )

  add_executable(dashboard_client_g5_tests test_dashboard_client_g5.cpp)
  target_link_libraries(dashboard_client_g5_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
  gtest_add_tests(TARGET      dashboard_client_g5_tests
                  EXTRA_ARGS ${INTEGRATION_TESTS_ROBOT_IP_ARG}
  )

  add_executable(dashboard_client_x_tests test_dashboard_client_x.cpp)
  target_link_libraries(dashboard_client_x_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
  target_compile_options(dashboard_client_x_tests PRIVATE -Wno-uninitialized)
  gtest_add_tests(TARGET      dashboard_client_x_tests
                  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                  EXTRA_ARGS ${INTEGRATION_TESTS_ROBOT_IP_ARG}
  )

  # Spline tests
  add_executable(spline_tests_urcap test_spline_interpolation.cpp)
  target_link_libraries(spline_tests_urcap PRIVATE ur_client_library::urcl GTest::gtest_main)
  gtest_add_tests(TARGET      spline_tests_urcap
                  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                  EXTRA_ARGS --headless false ${INTEGRATION_TESTS_ROBOT_IP_ARG}
                  TEST_SUFFIX _urcap
  )
  add_executable(spline_tests_headless test_spline_interpolation.cpp)
  target_link_libraries(spline_tests_headless PRIVATE ur_client_library::urcl GTest::gtest_main)
  gtest_add_tests(TARGET      spline_tests_headless
                  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                  EXTRA_ARGS --headless true ${INTEGRATION_TESTS_ROBOT_IP_ARG}
                  TEST_SUFFIX _headless
  )

  # UrDriver tests
  add_executable(ur_driver_tests_urcap test_ur_driver.cpp)
  target_link_libraries(ur_driver_tests_urcap PRIVATE ur_client_library::urcl GTest::gtest_main)
  gtest_add_tests(TARGET      ur_driver_tests_urcap
                  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                  EXTRA_ARGS --headless false ${INTEGRATION_TESTS_ROBOT_IP_ARG}
                  TEST_SUFFIX _urcap
  )
  add_executable(ur_driver_tests_headless test_ur_driver.cpp)
  target_link_libraries(ur_driver_tests_headless PRIVATE ur_client_library::urcl GTest::gtest_main)
  gtest_add_tests(TARGET      ur_driver_tests_headless
                  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                  EXTRA_ARGS --headless true ${INTEGRATION_TESTS_ROBOT_IP_ARG}
                  TEST_SUFFIX _headless
  )

  # ExternalControlProgram tests
  add_executable(external_control_program_tests_urcap test_external_control_program.cpp)
  target_link_libraries(external_control_program_tests_urcap PRIVATE ur_client_library::urcl GTest::gtest_main)
  gtest_add_tests(TARGET      external_control_program_tests_urcap
                  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                  EXTRA_ARGS --headless false ${INTEGRATION_TESTS_ROBOT_IP_ARG}
                  TEST_SUFFIX _urcap
  )
  add_executable(external_control_program_tests_headless test_external_control_program.cpp)
  target_link_libraries(external_control_program_tests_headless PRIVATE ur_client_library::urcl GTest::gtest_main)
  gtest_add_tests(TARGET      external_control_program_tests_headless
                  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                  EXTRA_ARGS --headless true ${INTEGRATION_TESTS_ROBOT_IP_ARG}
                  TEST_SUFFIX _headless
  )

  # Streaming trajectory tests. Headless-only; the URCap path does not
  # exercise anything different at the URScript level for streaming.
  add_executable(trajectory_streaming_tests_headless test_trajectory_streaming.cpp)
  target_link_libraries(trajectory_streaming_tests_headless PRIVATE ur_client_library::urcl GTest::gtest_main)
  gtest_add_tests(TARGET      trajectory_streaming_tests_headless
                  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                  EXTRA_ARGS --headless true ${INTEGRATION_TESTS_ROBOT_IP_ARG}
                  TEST_SUFFIX _headless
  )

  # InstructionExecutor tests
  add_executable(instruction_executor_test_urcap test_instruction_executor.cpp)
  target_link_libraries(instruction_executor_test_urcap PRIVATE ur_client_library::urcl GTest::gtest_main)
  gtest_add_tests(TARGET instruction_executor_test_urcap
                  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                  EXTRA_ARGS --headless false ${INTEGRATION_TESTS_ROBOT_IP_ARG}
                  TEST_SUFFIX _urcap
  )
  add_executable(instruction_executor_test_headless test_instruction_executor.cpp)
  target_link_libraries(instruction_executor_test_headless PRIVATE ur_client_library::urcl GTest::gtest_main)
  gtest_add_tests(TARGET instruction_executor_test_headless
                  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                  EXTRA_ARGS --headless true ${INTEGRATION_TESTS_ROBOT_IP_ARG}
                  TEST_SUFFIX _headless
  )

  # InstructionExecutor standalone tests
  add_executable(instruction_executor_standalone_test_urcap test_instruction_executor_standalone.cpp)
  target_link_libraries(instruction_executor_standalone_test_urcap PRIVATE ur_client_library::urcl GTest::gtest_main)
  gtest_add_tests(TARGET instruction_executor_standalone_test_urcap
                  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                  EXTRA_ARGS --headless false ${INTEGRATION_TESTS_ROBOT_IP_ARG}
                  TEST_SUFFIX _urcap
  )
  add_executable(instruction_executor_standalone_test_headless test_instruction_executor_standalone.cpp)
  target_link_libraries(instruction_executor_standalone_test_headless PRIVATE ur_client_library::urcl GTest::gtest_main)
  gtest_add_tests(TARGET instruction_executor_standalone_test_headless
                  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                  EXTRA_ARGS --headless true ${INTEGRATION_TESTS_ROBOT_IP_ARG}
                  TEST_SUFFIX _headless
  )

  add_executable(primary_client_test_headless test_primary_client.cpp fake_primary_server.cpp)
  target_link_libraries(primary_client_test_headless PRIVATE ur_client_library::urcl GTest::gtest_main)
  gtest_add_tests(TARGET primary_client_test_headless
                  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                  EXTRA_ARGS ${INTEGRATION_TESTS_ROBOT_IP_ARG}
  )

  add_executable(ur_driver_deprecated_constructor_test test_deprecated_ur_driver_construction.cpp)
  # Silence -Wdeprecated-declarations for this file so GCC, and clang-tidy
  # reading compile_commands.json, do not fail on the constructors under test.
  set_source_files_properties(
    test_deprecated_ur_driver_construction.cpp
    PROPERTIES COMPILE_OPTIONS "-Wno-deprecated-declarations")
  target_link_libraries(ur_driver_deprecated_constructor_test PRIVATE ur_client_library::urcl GTest::gtest_main)
  gtest_add_tests(TARGET ur_driver_deprecated_constructor_test
                  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                  EXTRA_ARGS ${INTEGRATION_TESTS_ROBOT_IP_ARG}
  )
else()
  message(STATUS "Skipping integration tests.")
endif()


add_executable(dashboard_client_mock_tests test_dashboard_client.cpp)
target_link_libraries(dashboard_client_mock_tests PRIVATE ur_client_library::urcl GTest::gmock_main)
gtest_add_tests(TARGET      dashboard_client_mock_tests
)

# Robot-free PolyScope X DashboardClientImplX tests against an in-process httplib
# mock of the Robot API. Always built; the robot-backed cases stay in
# dashboard_client_x_tests behind INTEGRATION_TESTS.
add_executable(dashboard_client_x_unit_tests test_dashboard_client_x_unit.cpp)
target_include_directories(dashboard_client_x_unit_tests PRIVATE ${CMAKE_SOURCE_DIR}/3rdparty)
target_link_libraries(dashboard_client_x_unit_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET      dashboard_client_x_unit_tests
)
set_tests_properties(DashboardClientWelcomeTest.disconnect_interrupts_silent_welcome
                     PROPERTIES TIMEOUT 20 RUN_SERIAL TRUE)
set_tests_properties(DashboardClientWelcomeTest.welcome_timeout_allows_external_retry
                     PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
set_tests_properties(DashboardClientWelcomeTest.valid_version_reply_connects
                     DashboardClientWelcomeTest.malformed_version_reply_fails_connect_without_throwing
                     DashboardClientWelcomeTest.connect_can_retry_after_malformed_version_reply
                     PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)

add_executable(primary_parser_tests test_primary_parser.cpp)
target_link_libraries(primary_parser_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET      primary_parser_tests
)

add_executable(error_code_message_tests test_error_code_message.cpp)
target_link_libraries(error_code_message_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET      error_code_message_tests
)

add_executable(fake_primary_server_tests test_fake_primary_server.cpp fake_primary_server.cpp)
target_link_libraries(fake_primary_server_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET      fake_primary_server_tests
)

# Robot-free regression test for ~PrimaryClient() not blocking on a stuck
# reconnect thread. Uses the in-process FakePrimaryServer so it runs without a
# robot (unlike the INTEGRATION_TESTS-gated primary_client_test_headless).
add_executable(primary_client_reconnect_tests test_primary_client_reconnect.cpp fake_primary_server.cpp)
target_link_libraries(primary_client_reconnect_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET      primary_client_reconnect_tests
)
# Bound this teardown regression test so a hang fails CI in ~1 min instead of timing out the job.
set_tests_properties(PrimaryClientReconnectTest.destructor_not_blocked_by_stuck_reconnect_thread
                     PROPERTIES TIMEOUT 60)



# Robot-free checks that timeouts survive a change of the system clock. The test executable provides its own
# clock_gettime(), which only takes precedence over libc's version on Linux. It calls the kernel with libc's
# timespec, and the two only agree for sure on 64-bit systems.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SIZEOF_VOID_P EQUAL 8)
  add_executable(clock_step_tests test_clock_step.cpp fake_primary_server.cpp)
  target_link_libraries(clock_step_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
  gtest_add_tests(TARGET      clock_step_tests
                  TEST_LIST   clock_step_test_list
  )
  # These take less than 10 s even when they fail.
  set_tests_properties(${clock_step_test_list} PROPERTIES TIMEOUT 60)
endif()

# Robot-free checks that the clients give up on an unresponsive robot after their connect timeout.
add_executable(client_connect_timeout_tests test_client_connect_timeout.cpp)
target_link_libraries(client_connect_timeout_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET      client_connect_timeout_tests
)
# Without a working connect timeout these block until the OS gives up (~2 min on Linux); fail fast instead.
set_tests_properties(ClientConnectTimeoutTest.rtde_client_init_honors_connect_timeout
                     ClientConnectTimeoutTest.primary_client_start_honors_connect_timeout
                     ClientConnectTimeoutTest.dashboard_client_g5_connect_honors_connect_timeout
                     ClientConnectTimeoutTest.dashboard_client_x_connect_honors_connect_timeout
                     ClientConnectTimeoutTest.ur_driver_honors_socket_connect_timeout
                     PROPERTIES TIMEOUT 60)

add_executable(rtde_data_package_tests test_rtde_data_package.cpp)
target_link_libraries(rtde_data_package_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET      rtde_data_package_tests
)

add_executable(rtde_parser_tests test_rtde_parser.cpp)
target_link_libraries(rtde_parser_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET      rtde_parser_tests
)

# Checks that exchanging RTDE data doesn't allocate once the recipes have been set up. Uses the
# in-process fake RTDE server, so it runs without a robot.
add_executable(rtde_allocation_tests test_rtde_allocations.cpp fake_rtde_server.cpp)
target_link_libraries(rtde_allocation_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET      rtde_allocation_tests
)

# Covers RTDEClient's public interface against the in-process fake RTDE server. The tests in
# test_rtde_client.cpp go further but need a reachable robot, so they only run with INTEGRATION_TESTS.
add_executable(rtde_client_fake_server_tests test_rtde_client_fake_server.cpp fake_rtde_server.cpp)
target_link_libraries(rtde_client_fake_server_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET      rtde_client_fake_server_tests
                WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
)
set_tests_properties(RTDEClientFakeServerTest.server_sender_start_and_stop_are_idempotent
                     RTDEClientFakeServerTest.blocking_failures_preserve_caller_ownership
                     RTDEBackgroundReadTest.notifications_without_data_do_not_succeed
                     RTDEBackgroundReadTest.stop_and_reconnect_cancel_pending_reads
                     RTDEClientFakeServerTest.server_sender_start_and_stop_are_serialized
                     RTDEClientFakeServerTest.too_few_output_types_fail_then_recover
                     RTDEClientFakeServerTest.too_many_output_types_fail_then_recover
                     RTDEClientFakeServerTest.too_few_input_types_fail_then_recover
                     RTDEClientFakeServerTest.too_many_input_types_fail_then_recover
                     RTDEClientFakeServerTest.unknown_output_type_fails_then_recovers
                     RTDEClientFakeServerTest.unknown_input_type_fails_then_recovers
                     RTDEClientFakeServerTest.disconnection_wait_tracks_each_connection
                     RTDEClientFakeServerTest.repeated_output_negotiation_failures_recover
                     RTDEClientFakeServerTest.input_in_use_exhausts_retries_then_recovers
                     RTDEClientFakeServerTest.init_fails_when_the_robot_sends_no_data_after_start
                     RTDEClientFakeServerTest.init_waits_out_the_bootup_period_at_a_low_frequency
                     PROPERTIES TIMEOUT 60)

# Covers RTDEClient::reconnect() by taking the fake RTDE server away and giving it back, so it runs
# without a robot. Kept apart from the tests above because these wait on retry timing and are
# therefore slower.
add_executable(rtde_client_reconnect_tests test_rtde_client_reconnect.cpp fake_rtde_server.cpp)
target_link_libraries(rtde_client_reconnect_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET      rtde_client_reconnect_tests
                WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
)
# Bound these so a hang fails CI fast instead of timing out the job.
set_tests_properties(RTDEClientReconnectTest.destructor_not_blocked_by_stuck_reconnect_thread
                     RTDEClientReconnectTest.destroying_the_server_immediately_after_start
                     RTDEClientReconnectTest.reconnects_when_the_server_comes_back_during_background_read
                     RTDEClientReconnectTest.reconnects_when_the_server_comes_back_during_blocking_read
                     RTDEClientReconnectTest.destroying_the_client_while_the_server_is_silent
                     RTDEClientReconnectTest.reconnect_gives_up_when_the_handshake_keeps_failing
                     PROPERTIES TIMEOUT 60)

# Covers UrDriver's tool voltage handling against the in-process fake primary and RTDE servers, so it
# runs without a robot.
add_executable(ur_driver_tool_voltage_tests test_ur_driver_tool_voltage.cpp fake_primary_server.cpp
                                            fake_rtde_server.cpp)
target_link_libraries(ur_driver_tool_voltage_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET      ur_driver_tool_voltage_tests
                WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
)

add_executable(tcp_server_tests test_tcp_server.cpp)
if (MSVC)
  target_compile_options(tcp_server_tests PRIVATE /Zc:lambda)
endif()
target_link_libraries(tcp_server_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET      tcp_server_tests
)

add_executable(script_sender_tests test_script_sender.cpp)
target_link_libraries(script_sender_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET      script_sender_tests
)

add_executable(script_reader_tests test_script_reader.cpp)
# GCC 13-15 have a false positive -Wmaybe-uninitialized in <regex> headers
# (https://gcc.gnu.org/bugzilla/show_bug.cgi?id=105562). Source-file properties
# set in the top-level CMakeLists.txt do not apply to this subdirectory target.
# Bump the upper bound if the bug persists in newer GCC versions.
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU"
   AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 13
   AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 16)
  set_source_files_properties(
    test_dashboard_client_x_unit.cpp
    test_script_reader.cpp
    PROPERTIES COMPILE_OPTIONS "-Wno-maybe-uninitialized")
endif()
target_link_libraries(script_reader_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(
        TARGET script_reader_tests
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
)

add_executable(reverse_interface_tests test_reverse_interface.cpp)
target_link_libraries(reverse_interface_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET reverse_interface_tests
)

add_executable(control_interface_teardown_tests test_control_interface_teardown.cpp)
target_link_libraries(control_interface_teardown_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET control_interface_teardown_tests
)

add_executable(trajectory_point_interface_tests test_trajectory_point_interface.cpp)
target_link_libraries(trajectory_point_interface_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET trajectory_point_interface_tests
)

add_executable(rtde_control_package_pause_tests test_rtde_control_package_pause.cpp)
target_link_libraries(rtde_control_package_pause_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET rtde_control_package_pause_tests
)

add_executable(rtde_control_package_start_tests test_rtde_control_package_start.cpp)
target_link_libraries(rtde_control_package_start_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET rtde_control_package_start_tests
)

add_executable(rtde_control_package_setup_outputs_tests test_rtde_control_package_setup_outputs.cpp)
target_link_libraries(rtde_control_package_setup_outputs_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET rtde_control_package_setup_outputs_tests
)

add_executable(rtde_control_package_setup_inputs_tests test_rtde_control_package_setup_inputs.cpp)
target_link_libraries(rtde_control_package_setup_inputs_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET rtde_control_package_setup_inputs_tests
)

add_executable(rtde_get_urcontrol_version_tests test_rtde_get_urcontrol_version.cpp)
target_link_libraries(rtde_get_urcontrol_version_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET rtde_get_urcontrol_version_tests
)

add_executable(rtde_request_protocol_version_tests test_rtde_request_protocol_version.cpp)
target_link_libraries(rtde_request_protocol_version_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET rtde_request_protocol_version_tests
)

add_executable(rtde_writer_tests test_rtde_writer.cpp)
target_link_libraries(rtde_writer_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET rtde_writer_tests
)

add_executable(version_information_tests test_version_information.cpp)
target_link_libraries(version_information_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET version_information_tests
)

add_executable(bin_parser_tests test_bin_parser.cpp)
target_link_libraries(bin_parser_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET bin_parser_tests
)

add_executable(package_serializer_tests test_package_serializer.cpp)
target_link_libraries(package_serializer_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET package_serializer_tests
)

add_executable(tcp_socket_tests test_tcp_socket.cpp)
target_link_libraries(tcp_socket_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET tcp_socket_tests
)
# Bound the interruptible-setup regression tests so a hang fails CI fast instead of timing out the job.
set_tests_properties(TCPSocketTest.setup_interruptible_by_close
                     TCPSocketTest.setup_interruptible_during_blocking_connect
                     PROPERTIES TIMEOUT 60)
# disconnect() does not wake a recv() already blocked in another thread, so scenario 2 can hang.
set_tests_properties(TCPSocketTest.test_socket_client_lifecycle PROPERTIES TIMEOUT 60)
# Without a working connect timeout these block until the OS gives up (~2 min on Linux); fail fast instead.
set_tests_properties(TCPSocketTest.connect_timeout_bounds_attempt_to_unresponsive_host
                     TCPSocketTest.connect_timeout_applies_to_each_attempt
                     TCPSocketTest.timed_out_connection_is_closed_before_next_attempt
                     TCPSocketTest.connect_timeout_of_zero_leaves_timeout_to_operating_system
                     TCPSocketTest.disconnect_interrupts_connect_with_connect_timeout
                     TCPSocketTest.reconnect_honors_connect_timeout
                     PROPERTIES TIMEOUT 60)

add_executable(unique_fd_tests test_unique_fd.cpp)
target_link_libraries(unique_fd_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET unique_fd_tests
)

add_executable(stream_tests test_stream.cpp)
target_link_libraries(stream_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET stream_tests
)

add_executable(producer_tests test_producer.cpp)
target_link_libraries(producer_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET producer_tests
)

add_executable(pipeline_tests test_pipeline.cpp)
target_link_libraries(pipeline_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET pipeline_tests
)

add_executable(script_command_interface_tests test_script_command_interface.cpp)
target_link_libraries(script_command_interface_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET script_command_interface_tests
)

add_executable(robot_receive_timeout_tests test_robot_receive_timeout.cpp)
target_link_libraries(robot_receive_timeout_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET robot_receive_timeout_tests
)

add_executable(control_mode_tests test_control_mode.cpp)
target_link_libraries(control_mode_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET control_mode_tests
)

add_executable(helpers_tests test_helpers.cpp)
target_link_libraries(helpers_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET helpers_tests
)

add_executable(types_tests test_types.cpp)
target_link_libraries(types_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET types_tests
)

add_executable(tool_communication_tests test_tool_communication.cpp)
target_link_libraries(tool_communication_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET tool_communication_tests
)

add_executable(datatypes_tests test_datatypes.cpp)
target_link_libraries(datatypes_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET datatypes_tests
)

add_executable(motion_primitives_tests test_motion_primitives.cpp)
target_link_libraries(motion_primitives_tests PRIVATE ur_client_library::urcl GTest::gtest_main)
gtest_add_tests(TARGET motion_primitives_tests
)
