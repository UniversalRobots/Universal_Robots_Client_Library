^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ur_client_library
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.19.1 (2026-12-18)
-------------------
* [CI] Do not check links in vendored third-party code (`#655 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/655>`_)
* [CI] Add 10.16.0 to the CI matrix (`#656 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/656>`_)
* Throw UrException for missing fields in PolyScope X dashboard responses (`#654 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/654>`_)
* [CI] Use one Playwright browser with WebGL for the PolyScope X frontend (`#647 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/647>`_)
* [Tests] Fix race in ReverseInterfaceTest.disconnected_callbacks_are_called (`#651 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/651>`_)
* Contributors: Felix Exner

2.19.0 (2026-12-11)
-------------------
* Update cpp-httplib to version 0.70.0 (`#648 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/648>`_)
* Fix/avoid stack overflow on nested JSON (`#650 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/650>`_)
* Fix min PolyScope 5 version for robot properties (`#649 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/649>`_)
* Change event of create_release workflow to pull_request_target (`#612 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/612>`_)
* Don't set LostConnection on deliberately closed socket (`#593 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/593>`_)
* Fix writing of old data in RTDEWriter (`#644 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/644>`_)
* Fix shutdown race in Interfaces containing a TCPServer (`#632 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/632>`_)
* chore: update documented RTDE output fields (`#634 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/634>`_)
* Add model tests for g-series robots (`#642 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/642>`_)
* Remove ROS Kilted from workflows etc (`#638 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/638>`_)
* Add integration tests for V2 features (`#641 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/641>`_)
* Make setting a t0 voltage optional (`#640 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/640>`_)
* docs: clarify UR Client Library upgrade compatibility (`#637 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/637>`_)
* [CI] Run integration tests against PolyScope X 10.15.0 (`#602 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/602>`_)
* Add a scoped receive timeout to TCPSocket (`#628 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/628>`_)
* Fix VersionInformation ordering for a higher bugfix with a lower build (`#636 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/636>`_)
* Reduce CI runtime using ccache and path filters (`#635 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/635>`_)
* Add automated RTDE field updater (`#605 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/605>`_)
* [CI] Move wait_robot_booted before accessing PolyScope (`#633 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/633>`_)
* Enable unit tests to run in parallel (`#630 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/630>`_)
* Update ros industrial ci job (`#631 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/631>`_)
* Use configurable output bits in RTDE client test (`#626 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/626>`_)
* Allow more time for the trajectory cancel result in the spline test (`#629 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/629>`_)
* Pin integration test CI to ubuntu 24.04 (`#627 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/627>`_)
* Link to ROS_DOCUMENTATION instead of ROS2_DOCUMENTATION (`#625 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/625>`_)

* Contributors: Anupam Mishra, Felix Exner, KGW, Ranjith Guggilla, Rune Søe-Knudsen, URJala, github-actions[bot], guti

2.18.0 (2026-11-16)
-------------------
* Hardening the dashboard client (`#622 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/622>`_)
* Update Python version in pre-commit workflow (`#620 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/620>`_)
* Wait for target robot mode when switching modes (`#611 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/611>`_)
* Add an I/O connector overview to the documentation (`#619 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/619>`_)
* Add -a for extra docker run options for start_ursim.sh (`#618 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/618>`_)
* Add start_ursim.sh options to use custom docker registry and image (`#613 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/613>`_)
* Install the wait_robot_booted.py script (`#615 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/615>`_)
* Use the Robot API to verify protective stop in Robot API tests (`#607 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/607>`_)
* Contributors: Felix Exner, Rune Søe-Knudsen

2.17.0 (2026-11-02)
-------------------
* Optimize external_control URScript for easier maintenance. (`#608 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/608>`_)
* Fail the RTDE handshake when the robot sends no data after start (`#604 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/604>`_)
* wait_robot_booted: Wait for finished bootstrapper (`#606 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/606>`_)
* Reject sendStandardDigitalOutput() on CB7 robots (`#603 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/603>`_)
* Fix startup race currently showing on 10.14.0 (`#600 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/600>`_)
* [tool_voltage_test] Wait until script is completely transferred (`#601 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/601>`_)
* Add accessors for ControlBoxType and ToolFlangeType (`#599 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/599>`_)
* Do not check for RTDE recipe changes inside tests (`#597 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/597>`_)
* Contributors: David Karlsböck, Felix Exner, Rune Søe-Knudsen

2.16.0 (2026-10-15)
-------------------
* Add move IDs to trajectory streaming  (`#552 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/552>`_)
* Add support for the g-Series 48V T2 tool connector (`#592 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/592>`_)
* Allow disconnect to stop the G5 dashboard welcome read (`#588 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/588>`_)
* Support extended CB7 output fields in RTDE writer (`#591 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/591>`_)
* Clarify controlBoxTypeFromWire comment in code (`#590 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/590>`_)
* Added support for RTDEv3 and RTDE read_properties (`#587 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/587>`_)
* [docs] dashboard_client: Clarify upload and update API documentation (`#589 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/589>`_)
* Add an optional connect timeout for robot connections (`#585 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/585>`_)
* Use robot-reported RTDE field types and improved memory copy performance (`#560 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/560>`_)
* Add reverse_ip argument to ExampleRobotWrapper (`#586 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/586>`_)
* chore: update error_code_texts.h to UR ErrorCodes JSON v42.1.0 (`#583 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/583>`_)
* Add Doxygen config (`#584 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/584>`_)
* Added port argument to the primary client and improved security around reading the package length (`#582 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/pull/582>`_)
* Update error_code_texts.h to UR ErrorCodes JSON v42.0.0 (`#581 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/pull/581>`_)
* [Docs] Improve limit setup section in RT-guide (`#580 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/580>`_)
* Upload test results and artifacts also when tests fail (`#575 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/pull/575>`_)
* Add control box and tool flange types to the primary protocol's configuration data (`#578 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/pull/578>`_)
* Add support for g-series robots (`#577 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/577>`_)
* [ABI-BREAKING] Add hardware info message (`#574 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/574>`_)
* [start_ursim] Improve support for port forwarding (`#572 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/572>`_)
* [TCPServer] Initialize `written` output with 0 (`#573 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/573>`_)
  `TCPServer::writeUnchecked()` uses a `written` parameter to signal back
* Add workflow for creating releases (`#571 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/571>`_)
* Add a workflow that checks the PR title (`#567 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/567>`_)
* [CI] Fix check_error_codes workflow (`#568 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/568>`_)
* Contributors: Andrew C. Morrow, David Karlsböck, Felix Exner, Rune Søe-Knudsen, Shin, github-actions[bot]

2.15.2 (2026-09-14)
-------------------
* Remove Symlink to UR5 programs as it was not needed and blocked the bloom release tool (`#569 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/569>`_)
* Contributors: Felix Exner

2.15.1 (2026-09-10)
-------------------
* Tolerate null values in the PolyScope X program list (`#565 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/565>`_)
* Fix flaky spline interpolation test (`#556 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/556>`_)
* Error codes are now also followed by a description (`#564 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/564>`_)
* Contributors: Felix Exner, Michael Mair, URJala

2.15.0 (2026-09-03)
-------------------
* Robot api 10.14 (`#549 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/549>`_)
* Fix spline point velocity and acceleration precision (`#559 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/559>`_)
* MotionTarget helpers (`#558 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/558>`_)
* [CI] Support running PolyScope X robot in remote control mode in CI (`#553 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/553>`_)
* [CI] Update downstream branch for lyrical (`#555 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/555>`_)
* [CI] Add exclude rule for stackoverflow (`#557 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/557>`_)
* [CI] Separate standalone instruction executor test into its own file (`#554 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/554>`_)
* Contributors: Felix Exner, Hasan Amin, URJala

2.14.1 (2026-08-07)
-------------------
* fix: teardown blocks indefinitely when a reconnect thread is active and the robot is unreachable (`#519 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/519>`_)
* Harden script_reader against vulnerabilities (`#546 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/546>`_)
* Add missing keys to RTDEInvalidKeyException
* Fix OOB read vulnerability in bin parser (`#545 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/545>`_)
* [start_ursim] Offer updating g5 urcap (`#543 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/543>`_)
* Link urcl to rt on non-Apple Unix (`#540 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/540>`_)
* Fix dependencies for bats (`#542 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/542>`_)
* Bump actions/setup-python from 6 to 7 (`#541 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/541>`_)
* Contributors: Felix Exner, Rune Søe-Knudsen, Tobias Fischer, dependabot[bot]

2.14.0 (2026-07-17)
-------------------
* RTDE: Add target_base_wrench field (`#539 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/539>`_)
* Use tcp_nodelay on socket server (`#537 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/537>`_)
* Streaming API for trajectory forwarding (`#528 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/528>`_)
* background Enable FIFO scheduling by default for RTDE producer thread (`#536 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/536>`_)
* Update cpp-httplib to version 0.49.0 (`#534 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/534>`_)
* Update ici config with host-mounted urcap storage and test upload (`#532 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/532>`_)
* Bump actions/cache from 5 to 6 (`#533 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/533>`_)
* [tests] Enable running integration tests against a custom robot IP (`#531 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/531>`_)
* Fix RTDE control_step (`#529 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/529>`_)
* Enhance robot program state logging with clearer messages for running… (`#527 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/527>`_)
* Add 10.13 to test matrix (`#517 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/517>`_)
* Bump actions/checkout from 6 to 7 (`#525 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/525>`_)
* Contributors: Andrew C. Morrow, Felix Exner, Rune Søe-Knudsen, Sergi Romero, dependabot[bot]

2.13.0 (2026-06-17)
-------------------
* [ScriptCommandInterface] Add set_target_payload support to ScriptCommandInterface (`#515 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/515>`_)
* [Primary] sendScriptBlocking: Restart interface and resend script on readOnlyInterfaceException (`#522 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/522>`_)
* [DashboardClientX] Apply httplib timeouts; wire setReceiveTimeout() (`#518 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/518>`_)
* [Docs] Remove section about URCapX in development (`#521 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/521>`_)
* [Primary] Send script blocking return refactor (`#520 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/520>`_)
* Add missing robot types to helper functions (`#513 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/513>`_)
* [RTDE] Add new controller_step RTDE field (`#514 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/514>`_)
* [Primary] Primary client script execution feedback (`#484 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/484>`_)
* Add robotSeriesString function (`#510 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/510>`_)
* Contributors: Felix Exner, Sergi Romero, URJala, Vinicius de Oliveira, dependabot[bot]

2.12.0 (2026-05-19)
-------------------
* [CI] Make circular motion in example more compatible (`#508 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/508>`_)
* [CI], [bugfix] Added a test to check all robot model parametrizations (`#505 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/505>`_)
* [CI]Add cppreference link to ignore list (`#506 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/506>`_)
* [Instruction Executor], [wire-breaking] Allow joint and pose targets for all motion functions (`#491 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/491>`_)
* Add parsing masterboard data (`#492 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/492>`_)
* [Docs] Make default group tab point to PolyScope X (`#502 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/502>`_)
* [Fix] primary_configuration_timeout as configurable field in UrDriverConfiguration (`#489 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/489>`_)
* [CI] Add lyrical build and migrate rolling to resolute (`#499 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/499>`_)
* Contributors: Felix Exner, Litzia Carla Vilchez

2.11.0 (2026-05-05)
-------------------
* Remove programs.UR5 linking to /ursim/programs (`#500 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/500>`_)
* Fix data race (`#498 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/498>`_)
* Fix flaky reverse_interface test (`#497 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/497>`_)
* Add getKinematicsInfo accessor to PrimaryClient (`#496 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/496>`_)
* Make downloading and checking RTDE outputs from docs optional (`#493 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/493>`_)
* Add helper function to get robot series (`#488 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/488>`_)
* Make sure motion control returns to main thread before stopping (`#490 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/490>`_)
* Fix broken links (`#487 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/487>`_)
* Contributors: Felix Exner, Nick Franczak

2.10.0 (2026-04-17)
-------------------
* [primary] Add new fields to ConfigurationData object (`#485 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/485>`_)
* Fix traj point time precision (`#482 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/482>`_)
* Add parsing of safety mode messages to the primary interface (`#480 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/480>`_)
* Capitalize constexpr variables in direct torque example (`#481 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/481>`_)
* tool_communication.py: Add error handling for non-existing parent (`#477 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/477>`_)
* Fix rtde client shutdown (`#474 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/474>`_)
* Contributors: Felix Exner, URJala, dependabot[bot]

2.9.0 (2026-03-27)
------------------
* [RTDEClient] stop producer on destruction (`#472 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/472>`_)
* Primary Client power on improvements (`#473 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/473>`_)
* Move TCPServer disconnection log events from Info to Debug (`#471 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/471>`_)
* Refactor tool communication into standalone socat initialization script (`#470 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/470>`_)
* Contributors: Felix Exner, JohnN193, Rune Søe-Knudsen, Sergi Romero

2.8.0 (2026-03-20)
------------------
* Improve cleanup of trajectory buffer  (`#466 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/466>`_)
* Fix documentation of direct_torque example (`#467 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/467>`_)
* Direct torque friction scales support (`#445 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/445>`_)
* If no new commands are received, halt (`#440 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/440>`_)
* Add check to make sure that program name and save path is specified w… (`#447 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/447>`_)
  …hen downloading program.
* Update gtest to fix MacOS build warnings (`#464 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/464>`_)
* Fix windows compile warnings (`#451 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/451>`_)
  Fix windows compile warnings and from now all warnings are treated as errors.
* Fix setGravity comments to be correct directionality (`#462 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/462>`_)
* Robustify TCPServer implementation for thread safety and windows support (`#458 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/458>`_)
* Add implementation of creating ExampleRobotWrapper with recipe vectors (`#456 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/456>`_)
* Rename endian.h to portable_endian.h (`#442 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/442>`_)
* [primary] Print a warning on additional data in RobotState submessages (`#460 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/460>`_)
* Replace TEST with TEST_F to ensure teardown (`#459 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/459>`_)
* [start_ursim.sh] Do not remove trailing "e" for PolyScope X (`#461 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/461>`_)
* Add doxygen to new dashboard X calls (`#455 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/455>`_)
* Improve socket connection robustness in external_control.urscript (`#453 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/453>`_)
* Fix filesystem linking on GCC 8 and add RHEL CI workflow (`#454 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/454>`_)
* Fix flakyness in ReverseInterfaceTest.handle_program_state (`#430 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/430>`_)
* Added ScriptCommandInterface command setTcpOffset (`#444 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/444>`_)
* Refactor rtde parsing for RT and performance improvements (`#419 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/419>`_)
* Contributors: AdamPettinger, David Karlsböck, Felix Exner, Rune Søe-Knudsen, Sergi Romero, URJala, dependabot[bot]

2.7.0 (2026-02-18)
------------------
* Add more RobotAPI commands to PolyScope X Dashboard Client (`#435 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/435>`_)
* [RTDE client] Test reconnect (`#433 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/433>`_)
* [TCPServer] Close all filedescriptors on shutdown (`#432 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/432>`_)
* [primary interface] More robot messages (`#429 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/429>`_)
* Fix instruction executor idle (`#424 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/424>`_)
* [primary interface] Fix parsing of primary messages (`#426 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/426>`_)
* [primary interface] Add KeyMessage parsing (`#428 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/428>`_)
* Add test for VersionMessage (`#427 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/427>`_)
* Add two new RTDE fields (`#420 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/420>`_)
  Add fields
  - target_gravity
  - target_base_acceleration
* Allow updating robot gravity (`#415 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/415>`_)
* Do not disconnect dashboard_client on read timeout (`#414 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/414>`_)
* Added support for std::vector strings in UrDriver (`#408 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/408>`_)
* Contributors: AdamPettinger, Felix Exner, Pablo David Aranda Rodriguez, dependabot[bot]

2.6.1 (2025-12-01)
------------------
* Ignore lists.apple link in link check (`#411 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/411>`_)
* Bump actions/checkout from 5 to 6 (`#412 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/412>`_)
* [Doc] Remove beta statement for External Control URCapX (`#407 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/407>`_)
* Updated version check, as 5.23 has been released
* Initialize dashboard client for PolyScopeX version 10.11.0 and above (`#409 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/409>`_)
* Explicitly list PolyScope X compatibility (`#402 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/402>`_)
* Contributors: Felix Exner, Mads Holm Peters, dependabot[bot]

2.6.0 (2025-11-10)
------------------
* RTDEClient sendStart handle missed confirmation (`#403 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/403>`_)
* Add enum value for 3PE input active to UrRtdeSafetyStatusBits (`#401 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/401>`_)
* Save polyscope folder in local filesystem (`#399 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/399>`_)
* Succeed power on command on PolyScope 5 when robot is running (`#397 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/397>`_)
* Bump actions/upload-artifact from 4 to 5 (`#398 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/398>`_)
* Contributors: Andrew C. Morrow, Felix Exner, dependabot[bot]

2.5.0 (2025-10-24)
------------------
* Polyscopex dashboard client (`#392 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/392>`_)
* Use enable_external_ft_sensor on old software versions (`#395 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/395>`_)
* Rtde external ft (`#388 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/388>`_)
* Fixed auto reconnection to the RTDE server. (`#384 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/384>`_)
* Refactor Rtde client test (`#389 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/389>`_)
* Add release.yml for auto-generated changelogs (`#391 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/391>`_)
* Allow an empty input recipe to the RTDE client (`#318 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/318>`_)
* Contributors: Felix Exner, Mads Holm Peters, URJala

2.4.0 (2025-10-13)
------------------
* UR18 support (`#387 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/387>`_)
* Remove output_bit_register_0...63 and input_bit_register_0..63 from RTDE list (`#385 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/385>`_)
* Set force mode parameters from config (`#383 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/383>`_)
* Direct torque control (`#381 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/381>`_)
* Update RTDE list to include new fields (`#380 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/380>`_)
* Add const qualifier to get functions and changed map value retrieval to at() function (`#379 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/379>`_)
* Contributors: Dominic Reber, Felix Exner, Pablo David Aranda Rodriguez, URJala

2.3.0 (2025-09-15)
------------------
* Install endian header on Windows and Apple only (`#372 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/372>`_)
* Add support for UR8 LONG (`#375 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/375>`_)
* Change ubuntu manpage link from bionic to noble (`#374 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/374>`_)
* Bump actions/setup-python from 5 to 6 (`#373 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/373>`_)
* Add possibility to register multiple callbacks to ReverseInterface and TrajectoryPointInterface (`#359 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/359>`_)
* Contributors: Felix Exner, dependabot[bot]

2.2.0 (2025-07-21)
------------------
* Remove print statement when executing optimovel primitives (`#365 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/365>`_)
* Remove SDK version mapping (`#355 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/355>`_)
* Support optimove motions in InstructionExecutor (`#354 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/354>`_)
* Initialize ReverseInterface with a config struct (`#351 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/351>`_)
* Join thread_move instead of killing it (`#349 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/349>`_)
* Fix external_control urcapx version to 0.1.0 for PolyScope 10.7.0 (`#350 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/350>`_)
* Contributors: Felix Exner

2.1.0 (2025-06-18)
------------------
* Minimal support for building on macOS (`#341 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/341>`_)
* Install endian.h and add that to the target include directories on Windows and MacOS (`#345 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/345>`_)
* Add ScriptReader for script template parsing (`#343 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/343>`_)
* Add more tests for VersionInformation (`#344 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/344>`_)
* Fix driver branch for Jazzy downstream build (`#339 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/339>`_)
* Stop control, when UrDriver object is destroyed (`#338 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/338>`_)
* Add new robot types to URSim startup script (`#331 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/331>`_)
* Fix robot message type POPUP (`#335 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/335>`_)
* Disable checking links for two broken ones (`#333 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/333>`_)
* readme: load ROSin imgs from press_kit repository (`#334 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/334>`_)
* Added configuration data to packages parsed from the primary interface (`#327 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/327>`_)
* Correct message sum in test_tool_contact (`#324 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/324>`_)
* Fix the image sizes in architecture section (`#321 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/321>`_)
* Check links using lychee (`#319 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/319>`_)
* Update ROS distributions for industrial_ci (`#317 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/317>`_)
* Support PolyScopeX simulator for 10.8.0 (`#315 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/315>`_)
* Add an API reference page to the docs (`#314 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/314>`_)
* Update documentation (`#309 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/309>`_)

* Contributors: Andrew C. Morrow, Felix Exner, G.A. vd. Hoorn, Mads Holm Peters

2.0.0 (2025-04-16)
------------------
* Add functionality to send MoveP and MoveC instructions to the robot (`#303 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/303>`_)
* Fix naming issues (`#307 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/307>`_)
* Add more tests for start_ursim.sh (`#305 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/305>`_)
* [start_ursim.sh] Use direct web pages instead of GitHub API to download URCap (`#308 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/308>`_)
* Fix typo in freedrive example document (`#304 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/304>`_)
* Always download and install the latest URCap(X) if not present (`#301 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/301>`_)
* Document robot setup for PolyScope X (`#302 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/302>`_)
* Bump bats-core/bats-action from 3.0.0 to 3.0.1 (`#300 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/300>`_)
* Polyscope x integration tests (`#295 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/295>`_)
* Contributors: Felix Exner, dependabot[bot], xndcn

1.9.0 (2025-03-28)
------------------
* Make start_ursim.sh support polyscopex (`#294 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/294>`_)
* Reduce usage of dashboard client in tests and examples (`#296 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/296>`_)
* Try catch RTDE setup (`#285 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/285>`_)
* add missing headers (`#290 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/290>`_)
* PrimaryClient: Add methods to unlock protective stop and stop the program (`#292 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/292>`_)
* Set increased timeout in dashboard client test (`#293 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/293>`_)
* Do not print a warning when querying the dashboard server for a running program (`#287 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/287>`_)
* Primary client power on (`#289 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/289>`_)
* Contributors: Andrei Kholodnyi, Dominic Reber, Felix Exner

1.8.0 (2025-03-17)
------------------
* Remove unused variables (`#288 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/288>`_)
* Remove direct primary and secondary stream from UrDriver (`#283 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/283>`_)
* Configure gcovr to ignore negative hits as errors (`#284 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/284>`_)
* Add an explicit CMake option to turn on/off integration tests (`#282 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/282>`_)
* instruction_executor: Allow canceling an instruction (`#281 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/281>`_)
* instruction_executor: fix movel test (`#280 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/280>`_)
* Fix buffer order of acceleration and velocity (`#279 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/279>`_)
* Support compilation on Windows (`#229 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/229>`_)
* Contributors: Felix Exner, VDm

1.7.1 (2025-02-25)
------------------
* Fix trajectory result in trajectory forward mode when no trajectory is running (`#276 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/276>`_)
* Remove sending an idle command in quintic spline test (`#275 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/275>`_)
* In servo mode always allow targets close to current pose (`#273 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/273>`_)
* Contributors: Felix Exner

1.7.0 (2025-02-19)
------------------
* Make UrDriver tests run without ctest (`#270 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/270>`_)
* UrDriver: Send program in headless mode after creating trajectory and script_command servers (`#271 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/271>`_)
* Improve limit check (`#256 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/256>`_)
* Use colored log output and timestamps in default log handler (`#267 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/267>`_)
* Parametrize reconnection time for UrDriver (`#266 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/266>`_)
  Co-authored-by: Dominic Reber <71256590+domire8@users.noreply.github.com>
* Fix DashboardClient load program from subdir (`#269 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/269>`_)
* Increase dashboard timeout in ExampleRobotWrapper to 10s
* Disable internal deprecation warning
* Use a config struct for initializing UrDriver (`#264 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/pull/264>`_)
* Use ExampleRobotWrapper for initialization in all examples (`#265 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/265>`_)
* Enable nightly CI jobs (`#263 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/263>`_)
* Expose diagnostic error codes (`#225 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/225>`_)
* RTDEClient: pause and stop in destructor only if running (`#257 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/257>`_)
* Use coverage flags to distinguish between runs (`#261 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/261>`_)
* Fix branch name for integration tests run on push (`#262 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/262>`_)
* Add codecov/test-results-action (`#260 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/260>`_)
* Fix GH edit URL for trajectory_point_interface example (`#259 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/259>`_)
* Update URL check
* Show which example is running in run_examples.sh
* Add documentation for all examples (`#258 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/pull/258>`_)
* Update RT setup documentation to point to urcl docs
* Use EXPECT_NEAR vs EXPECT_EQ
* Fix typo in start_ursim.sh help
* Make CI capable to run with urcap
* Use ExampleRobotWrapper in integration tests (`#252 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/pull/252>`_)
* Add a wrapper to handle all robot setup (`#252 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/pull/252>`_)
* Allow clang-format to indent preprocessor directives (`#246 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/246>`_)
* docs: Clarify that the motion functions use script functions for execution (`#255 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/255>`_)
* Update link to sphinx-doc.org using https (`#247 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/247>`_)
* Use joint speed for extrapolation rather than differences (`#254 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/254>`_)
* Move setup instructions to ur_client_library (`#248 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/248>`_)
* Add more information about acceleration/velocity parametrization in trajectory examples (`#251 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/251>`_)
* Contributors: Felix Exner, Rune Søe-Knudsen, jessica-chen-ocado, Dominic Reber

1.6.0 (2025-01-23)
------------------
* Do not throw exception in DashboardClient::sendRequest (`#249 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/249>`_)
* Add instruction executor for high-level robot control (`#242 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/242>`_)
* Modernize cmake (`#244 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/244>`_)
* Update links to dashboard server documentation (`#243 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/243>`_)
* Trajectory point velocities and example (`#241 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/241>`_)
* Updated documentation (`#228 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/228>`_)
* Update ci (`#239 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/239>`_)
* Enable force mode compatibility with various move types (`#230 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/230>`_)
* Update package maintainers (`#238 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/238>`_)
* Bump codecov/codecov-action from 3 to 5 (`#234 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/234>`_)
* Remove the not regarding MIT license (`#237 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/237>`_)
* Bump pre-commit/action from 3.0.0 to 3.0.1 (`#236 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/236>`_)
* Bump actions/checkout from 1 to 4 (`#232 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/232>`_)
* Bump actions/setup-python from 4 to 5 (`#235 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/235>`_)
* Bump actions/upload-artifact from 3 to 4 (`#233 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/233>`_)
* Add dependabot configuration to update actions (`#231 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/231>`_)
* Contributors: Felix Exner, Rune Søe-Knudsen, dependabot[bot]

1.5.0 (2024-11-25)
------------------
* Adapt RTDE output recipe based on robot response (`#221 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/221>`_)
* CI: Fix flaky example runs (`#223 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/223>`_)
* Giving force mode parameters as arguments when calling startForceMode (`#208 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/208>`_)
* Add more arguments to start_ursim.sh (`#220 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/220>`_)
* Tcp socket improvements (`#222 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/222>`_)
* Added family photo to readme (`#219 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/219>`_)
* Add missing algorithm include (`#214 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/214>`_)
* Added missing RTDE data packages and fixed incorrect names (`#213 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/213>`_)
* Contributors: Felix Exner, Remi Siffert, URJala

1.4.0 (2024-09-10)
------------------
* Ensure that the targets are reachable within the robots limits (`#184 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/184>`_)
* Analog domain (`#211 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/211>`_)
* Fix clang compilation error (`#210 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/210>`_)
* Moved reset of speed slider to correct teardown function, so that it … (`#206 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/206>`_)
  …resets between each test.
* [doc] Fix syntax in example.rst (`#207 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/207>`_)
* [doc] Migrate documentation to sphinx (`#95 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/95>`_)
* Contributors: Felix Exner, Mads Holm Peters, Remi Siffert, URJala

1.3.7 (2024-06-03)
------------------
* [ci] Update CI
  * Run downstream tests for ICI
  * Correctly name jobs
  * Test Jazzy driver
* [start_ursim] Add program directory at correct location also when no model is provided
* [start_ursim] Always check ursim version for compatibility
* [start_ursim] Use a program folder per model
* [ci] Update distros for prerelease test
* Contributors: Felix Exner, Vincenzo Di Pentima

1.3.6 (2024-04-04)
------------------
* Changed spline interpolation to use the last commanded joint velocity… (`#195 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/195>`_)
* Contributors: Mads Holm Peters, Rune Søe-Knudsen

1.3.5 (2024-02-23)
------------------
* Add support for UR30 in start_ursim.sh (`#193 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/193>`_)
* Add header guard to datatypes.h (`#189 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/pull/189>`_)
* Remove duplicated entry in clang-format file (`#188 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/pull/188>`_)
* Wait after docker kill to prevent name conflicts (`#187 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/187>`_)
* Contributors: Felix Exner, Robert Wilbrandt

1.3.4 (2023-09-22)
------------------
* Make depreaction warning for keepalive_counter a warning instead of error (`#182 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/182>`_)
* Added watchdog configuration for the reverse socket (`#178 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/178>`_)
* Add support for ur20 in start_ursim script (`#179 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/179>`_)
* Use pre-commit for clang-format (`#175 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/175>`_)
* Make tcp_server retry binding the socket (`#176 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/176>`_)
* Contributors: Felix Exner, Mads Holm Peters

1.3.3 (2023-09-05)
------------------
* Add support for setting socket max num tries and reconnect timeout (`#172 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/172>`_)
* Unify socket open (`#174 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/174>`_)
* Added handling of spline interpolation with end point velocities (`#169 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/169>`_)
* Throws exception if the URScript file doesn't exists (`#173 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/173>`_)
* Added check to ensure receive timeout isn't overwritten (`#171 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/171>`_)
* Added RTDEClient constructor with vector recipes (`#143 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/143>`_)
* Only warn if system is not setup for FIFO scheduling (`#170 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/170>`_)
* Ensuring that the Timestamp is always in the output recipe (`#168 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/168>`_)
* CI: Add Iron to CI tests (`#167 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/167>`_)
* Add issue templates for bugs and features (`#166 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/166>`_)
* Updated license (`#164 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/164>`_)
* Bugfixes for spline interpolation (`#162 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/162>`_)
   * Add separate rounding in the conversion from float to int32
   * Add more debug printout for splines
   * Add Copying flight reports if CI fails
   * Update ursim mininum version in start_ursim.sh
* Fix the prerelease ci for Melodic (`#163 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/163>`_)
* Contributors: Dag-Are Trydal, Felix Exner, Felix Exner (fexner), Mads Holm Peters, Michael Eriksen, RobertWilbrandt, Rune Søe-Knudsen, urmahp, urrsk

1.3.2 (2023-07-13)
------------------
* Add a cmake option to activate address sanitizers (`#146 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/146>`_)
* Install start ursim (`#155 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/155>`_)
* Add spline interpolation on robot (`#151 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/151>`_)
* Add codecov.yml to exclude test and examples folders (`#152 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/152>`_)
* Make URSim log files available as artifacts also for the CI-industrial (`#153 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/153>`_)
* Remove Foxy from CI
* Add a script to run the examples instead of run-parts
* Add SaveLog command to the Dashboard client
* Make URSim log files available as artifacts
* Specifically set RTDE pipeline producer to FIFO scheduling (`#139 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/139>`_)
* Added support for force_mode, freedrive and tool contact (`#138 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/138>`_)
* Docs: Update link to ros_industrial_cmake_boilerplate
* Added tests for the comm classes (`#129 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/129>`_)
* Changed num_retries from static to an unsigned int (`#136 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/136>`_)
* Build downstream humble version from humble branch (`#132 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/132>`_)
* Contributors: Felix Exner, Mads Holm Peters, Rune Søe-Knudsen, Robert Wilbrandt

1.3.1 (2022-11-30)
------------------
* CI: Add a prerelease check that calls `bloom-generate` (`#134 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/134>`_)
* Contributors: Felix Exner

1.3.0 (2022-11-28)
------------------
* Dashboard commands, Docker Image and CI step for running the examples `#127 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/127>`_
* Added tests for the rtde interface clasess (`#125 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/125>`_)
* Fix unique_ptr type (`#124 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/124>`_)
* Fix 'BEGIN_REPLACE' - used in tool_communication (copy `#101 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/101>`_) (`#120 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/120>`_)
  (cherry picked from commit f7ce9f73181848f3957c660647fac0e5325862b9)
  Co-authored-by: rxjia <60809735+rxjia@users.noreply.github.com>
* Contributors: Felix Exner, Mads Holm Peters, RobertWilbrandt, Rune Søe-Knudsen, mergify[bot], urmarp, urrsk

1.2.0 (2022-10-04)
------------------
* Initialized receive timeout and changed exception to warning (`#118 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/118>`_)
* Added tests for the control interface classes (`#112 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/112>`_)
* Added note about Polyscope version requirement
* Added tcp_offset
* Added interface for forwarding script commands to the robot, that is … (`#111 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/111>`_)
* Fixed parsing of incomming packages when using rtde protocol v1 (`#114 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/114>`_)
  The received rtde packages should be parsed slightly different whether we use protocol v1 or v2.
* Add codecov step (`#116 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/116>`_)
* Added humble build
* Fixed downstream test instructions
* Update atomicops.h (`#117 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/117>`_)
  Fix the url in the comment regarding POSIX semaphores to fix error in the CI
* Make the read during boot depend on the frequency of the robot controller (`#102 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/102>`_)
* Ignore debian folder in check_links (`#100 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/100>`_)
  Otherwise this job raises an error in the release repository.
* Contributors: Felix Exner, Mads Holm Peters, Rune Søe-Knudsen, urmahp, urmarp

1.1.0 (2022-04-22)
------------------
* Support starting the driver, before the robot is booted (`#98 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/98>`_)
* Clear the queue when consumer reads from it (`#96 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/96>`_)
* Fix build with newer glibc
* Doxygen check (`#77 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/77>`_)
* Added target_frequency to RTDEClient (`#85 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/85>`_)
* Removed console_bridge dependency (`#74 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/74>`_)
* Added "On behalf of Universal Robots A/S" notice (`#81 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/81>`_)
  to all files that have been created by FZI
* Always install package.xml file (`#78 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/78>`_)
* register package with ament index
* Corrected smaller doxygen errors
* Added rosdoc_lite check
* Contributors: Cory Crean, Felix Exner, Jørn Bersvendsen, Mads Holm Peters, Martin Jansa, Stefan Scherzinger

1.0.0 (2021-06-18)
------------------
* Added Cartesian streaming interface `#75 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/75>`_
* Added trajectory forwarding interface `#72 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/72>`_
* Refactored Reverse interface `#70 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/70>`_ from fmauch/refactor_reverse_interface
* Added option for robot_ip as runtime argument for rtde_test (`#71 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/71>`_)
* Added reverse_ip parameter (`#52 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/52>`_)
* Move calibration check out of constructor. `#65 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/65>`_ from fmauch/calibration_check_optional
* Install the resources folder instead of the script file directly (`#62 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/62>`_)
* Use a non-blocking tcp server for the `ReverseInterface` and `ScriptSender`. `#46 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/46>`_ from fmauch/tcp_server
* Added LogHandler `#40 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/40>`_ from urmahp/logging_feature
* Fixed links in README (`#35 <https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/35>`_)
* Contributors: Felix Exner, G.A. vd. Hoorn, JS00000, Lennart Puck, Mads Holm Peters, Tristan Schnell

0.1.1 (2020-09-15)
------------------
* readme: missing whitespace
* Further elaborated license statements in README
* Install package.xml when built with catkin support
* Contributors: Felix Exner, G.A. vd. Hoorn

0.1.0 (2020-09-11)
------------------
* initial standalone release
