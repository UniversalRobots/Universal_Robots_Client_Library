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
#include <condition_variable>
#include <mutex>
#include <type_traits>
#include <vector>

#include <ur_client_library/rtde/rtde_writer.h>
#include <ur_client_library/comm/tcp_server.h>
#include <ur_client_library/comm/bin_parser.h>
#include <ur_client_library/helpers.h>

#include "rtde_test_helpers.h"

using namespace urcl;
using urcl::rtde_interface::DataType;

class RTDEWriterTest : public ::testing::Test
{
protected:
  using input_types = std::variant<uint8_t, bool, uint32_t, int32_t, double, vector6d_t>;

  void SetUp()
  {
    server_.reset(new comm::TCPServer(0));
    server_->setMessageCallback(std::bind(&RTDEWriterTest::messageCallback, this, std::placeholders::_1,
                                          std::placeholders::_2, std::placeholders::_3));
    server_->start();

    stream_.reset(new comm::URStream<rtde_interface::RTDEPackage>("127.0.0.1", server_->getPort()));
    stream_->connect();

    writer_.reset(new rtde_interface::RTDEWriter(stream_.get(), input_recipe_));
    writer_->setRecipeTypes(input_recipe_types_);
    writer_->init(1);
  }

  void TearDown()
  {
    // Clean up
    writer_.reset();
    stream_.reset();
    server_.reset();
  }

  void messageCallback([[maybe_unused]] const socket_t filedescriptor, char* buffer, int nbytesrecv)
  {
    std::lock_guard<std::mutex> lk(message_mutex_);
    const auto* bytes = reinterpret_cast<const uint8_t*>(buffer);
    received_bytes_.insert(received_bytes_.end(), bytes, bytes + nbytesrecv);
    // TCP callbacks may split or combine frames. Only acknowledge a fully parsed package.
    while (received_bytes_.size() >= 3)
    {
      const size_t frame_size = (static_cast<size_t>(received_bytes_[0]) << 8) | received_bytes_[1];
      ASSERT_GE(frame_size, 4u);
      if (received_bytes_.size() < frame_size)
      {
        return;
      }
      comm::BinParser bp(received_bytes_.data(), frame_size);
      uint16_t size;
      uint8_t type, recipe_id;
      bp.parse(size);
      bp.parse(type);
      bp.parse(recipe_id);
      EXPECT_EQ(type, 0x55);
      parseMessage(bp);
      EXPECT_TRUE(bp.empty());
      received_bytes_.erase(received_bytes_.begin(), received_bytes_.begin() + frame_size);
      message_callback_ = true;
      message_cv_.notify_one();
    }
  }

  bool waitForMessageCallback(int milliseconds = 100)
  {
    std::unique_lock<std::mutex> lk(message_mutex_);
    if (message_cv_.wait_for(lk, std::chrono::milliseconds(milliseconds), [this] { return message_callback_; }))
    {
      message_callback_ = false;
      return true;
    }
    else
    {
      return false;
    }
  }

  // Helper function to see if data field exists in the parsed message
  bool dataFieldExist(std::string name)
  {
    if (parsed_data_.find(name) != parsed_data_.end())
    {
      return true;
    }
    std::cout << "Failed to find data field " << name << " this should not happen! Have a look at the test case"
              << std::endl;
    return false;
  }

  void useProtocol3ConfigurableDigitalOutputs()
  {
    writer_->stop();
    writer_->setProtocolVersion(3);
    input_recipe_types_[4] = DataType::UINT32;
    input_recipe_types_[5] = DataType::UINT32;
    input_map_types_["configurable_digital_output_mask"] = uint32_t{};
    input_map_types_["configurable_digital_output"] = uint32_t{};
    writer_->setRecipeTypes(input_recipe_types_);
    writer_->init(1);
  }

  void useV2ToolFlange()
  {
    writer_->stop();
    writer_->setToolFlangeType(ToolFlangeType::V2);
    writer_->init(1);
  }

  std::vector<std::string> input_recipe_ = { "speed_slider_mask",
                                             "speed_slider_fraction",
                                             "standard_digital_output_mask",
                                             "standard_digital_output",
                                             "configurable_digital_output_mask",
                                             "configurable_digital_output",
                                             "tool_digital_output_mask",
                                             "tool_digital_output",
                                             "standard_analog_output_mask",
                                             "standard_analog_output_type",
                                             "standard_analog_output_0",
                                             "standard_analog_output_1",
                                             "input_bit_register_65",
                                             "input_int_register_25",
                                             "input_double_register_25",
                                             "external_force_torque" };
  // The data types the robot would report for the recipe above when acknowledging it
  std::vector<rtde_interface::DataType> input_recipe_types_ = {
    DataType::UINT32, DataType::DOUBLE, DataType::UINT8,  DataType::UINT8,   DataType::UINT8,  DataType::UINT8,
    DataType::UINT8,  DataType::UINT8,  DataType::UINT8,  DataType::UINT8,   DataType::DOUBLE, DataType::DOUBLE,
    DataType::BOOL,   DataType::INT32,  DataType::DOUBLE, DataType::VECTOR6D
  };
  std::unique_ptr<rtde_interface::RTDEWriter> writer_;
  std::unique_ptr<comm::TCPServer> server_;
  std::unique_ptr<comm::URStream<rtde_interface::RTDEPackage>> stream_;
  std::unordered_map<std::string, input_types> parsed_data_;

private:
  void parseMessage(comm::BinParser& bp)
  {
    for (auto& item : input_recipe_)
    {
      if (input_map_types_.find(item) != input_map_types_.end())
      {
        input_types entry = input_map_types_[item];
        std::visit([&bp](auto&& arg) { bp.parse(arg); }, entry);
        parsed_data_[item] = entry;
      }
    }
  }

  std::condition_variable message_cv_;
  std::mutex message_mutex_;
  bool message_callback_ = false;
  std::vector<uint8_t> received_bytes_;

  std::unordered_map<std::string, input_types> input_map_types_ = {
    { "speed_slider_mask", uint32_t() },
    { "speed_slider_fraction", double() },
    { "standard_digital_output_mask", uint8_t() },
    { "standard_digital_output", uint8_t() },
    { "configurable_digital_output_mask", uint8_t() },
    { "configurable_digital_output", uint8_t() },
    { "tool_digital_output_mask", uint8_t() },
    { "tool_digital_output", uint8_t() },
    { "standard_analog_output_mask", uint8_t() },
    { "standard_analog_output_type", uint8_t() },
    { "standard_analog_output_0", double() },
    { "standard_analog_output_1", double() },
    { "input_bit_register_65", bool() },
    { "input_int_register_24", int32_t() },
    { "input_int_register_25", int32_t() },
    { "input_double_register_25", double() },
    { "external_force_torque", vector6d_t() },
  };
};

// Use other port and create test fixture
TEST_F(RTDEWriterTest, send_speed_slider)
{
  uint32_t expected_speed_slider_mask = 1;
  double send_speed_slider_fraction = 0.5;

  EXPECT_TRUE(writer_->sendSpeedSlider(send_speed_slider_fraction));

  waitForMessageCallback(1000);

  ASSERT_TRUE(dataFieldExist("speed_slider_fraction"));
  ASSERT_TRUE(dataFieldExist("speed_slider_mask"));

  double received_speed_slider_fraction = std::get<double>(parsed_data_["speed_slider_fraction"]);
  uint32_t received_speed_slider_mask = std::get<uint32_t>(parsed_data_["speed_slider_mask"]);

  EXPECT_EQ(send_speed_slider_fraction, received_speed_slider_fraction);
  EXPECT_EQ(expected_speed_slider_mask, received_speed_slider_mask);

  // Setting speed slider fraction below 0 or above 1, should return false
  EXPECT_FALSE(writer_->sendSpeedSlider(-1));
  EXPECT_FALSE(writer_->sendSpeedSlider(2));
}

TEST_F(RTDEWriterTest, masks_do_not_leak_into_the_following_package)
{
  // A mask tells the robot which of the fields in a package it should actually act on, so a mask
  // left over from a previous send would make the robot re-apply a value the caller didn't ask for.
  ASSERT_TRUE(writer_->sendSpeedSlider(0.5));
  ASSERT_TRUE(waitForMessageCallback(1000));
  ASSERT_EQ(std::get<uint32_t>(parsed_data_["speed_slider_mask"]), 1);

  ASSERT_TRUE(writer_->sendStandardDigitalOutput(2, true));
  ASSERT_TRUE(waitForMessageCallback(1000));

  // Parsing the second package at all only works if resetting the mask kept its data type, since
  // the type decides how many bytes the field takes up on the wire.
  EXPECT_EQ(std::get<uint32_t>(parsed_data_["speed_slider_mask"]), 0);
  EXPECT_EQ(std::get<uint8_t>(parsed_data_["standard_digital_output_mask"]), 4);
}

TEST_F(RTDEWriterTest, partial_packages_send_zeros_for_unset_fields)
{
  ASSERT_TRUE(writer_->sendSpeedSlider(0.5));
  ASSERT_TRUE(waitForMessageCallback(1000));

  rtde_interface::DataPackage package(input_recipe_);
  ASSERT_TRUE(package.setData("input_double_register_25", 0.75));
  ASSERT_TRUE(writer_->sendPackage(package));
  ASSERT_TRUE(waitForMessageCallback(1000));

  EXPECT_DOUBLE_EQ(std::get<double>(parsed_data_.at("input_double_register_25")), 0.75);
  EXPECT_DOUBLE_EQ(std::get<double>(parsed_data_.at("speed_slider_fraction")), 0.0);
  EXPECT_EQ(std::get<uint32_t>(parsed_data_.at("speed_slider_mask")), 0u);
  EXPECT_EQ(std::get<uint8_t>(parsed_data_.at("standard_digital_output_mask")), 0u);
  EXPECT_FALSE(std::get<bool>(parsed_data_.at("input_bit_register_65")));
  EXPECT_EQ(std::get<int32_t>(parsed_data_.at("input_int_register_25")), 0);
  EXPECT_EQ(std::get<vector6d_t>(parsed_data_.at("external_force_torque")), vector6d_t{});
  EXPECT_FALSE(package.isTyped());
}

TEST_F(RTDEWriterTest, fields_keep_their_value_when_other_fields_are_written)
{
  // Regression test for https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/643
  // with the recipe and the write sequence from the issue. The writer double-buffers its data. A
  // register written once must keep its value in every following package, regardless of which
  // buffer the next write lands in.
  writer_->stop();
  input_recipe_ = { "input_int_register_24", "input_int_register_25" };
  writer_->setInputRecipe(input_recipe_);
  writer_->setRecipeTypes({ DataType::INT32, DataType::INT32 });
  writer_->init(1);

  ASSERT_TRUE(writer_->sendInputIntRegister(24, 908));
  ASSERT_TRUE(waitForMessageCallback(1000));
  ASSERT_EQ(std::get<int32_t>(parsed_data_.at("input_int_register_24")), 908);
  ASSERT_EQ(std::get<int32_t>(parsed_data_.at("input_int_register_25")), 0);

  for (int32_t i = 1; i <= 4; ++i)
  {
    ASSERT_TRUE(writer_->sendInputIntRegister(25, i));
    ASSERT_TRUE(waitForMessageCallback(1000));
    EXPECT_EQ(std::get<int32_t>(parsed_data_.at("input_int_register_24")), 908) << "after write " << i;
    EXPECT_EQ(std::get<int32_t>(parsed_data_.at("input_int_register_25")), i) << "after write " << i;
  }
}

TEST_F(RTDEWriterTest, masks_are_cleared_while_values_are_kept)
{
  // Related to https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/643: a
  // mask applies only to the package of the call that set it, while the masked value stays.
  ASSERT_TRUE(writer_->sendInputIntRegister(25, 908));
  ASSERT_TRUE(waitForMessageCallback(1000));
  ASSERT_TRUE(writer_->sendSpeedSlider(0.5));
  ASSERT_TRUE(waitForMessageCallback(1000));
  ASSERT_EQ(std::get<uint32_t>(parsed_data_.at("speed_slider_mask")), 1u);
  ASSERT_TRUE(writer_->sendInputBitRegister(65, true));
  ASSERT_TRUE(waitForMessageCallback(1000));
  EXPECT_EQ(std::get<uint32_t>(parsed_data_.at("speed_slider_mask")), 0u);
  EXPECT_DOUBLE_EQ(std::get<double>(parsed_data_.at("speed_slider_fraction")), 0.5);
  EXPECT_TRUE(std::get<bool>(parsed_data_.at("input_bit_register_65")));
  EXPECT_EQ(std::get<int32_t>(parsed_data_.at("input_int_register_25")), 908);
}

TEST_F(RTDEWriterTest, data_does_not_leak_across_a_restart)
{
  // init() starts a new session with a zero package, also when the types are not applied again.
  // Neither a mask nor a value written before the restart may be sent after it. init() always
  // selects the same buffer for storing. After an odd number of sends, that is the buffer that was
  // sent last, with its masks still set. After an even number, it is the other buffer. So test both.
  for (const bool even_number_of_sends : { false, true })
  {
    SCOPED_TRACE(even_number_of_sends ? "even number of sends" : "odd number of sends");
    if (even_number_of_sends)
    {
      ASSERT_TRUE(writer_->sendInputDoubleRegister(25, 0.75));
      ASSERT_TRUE(waitForMessageCallback(1000));
    }
    ASSERT_TRUE(writer_->sendSpeedSlider(0.5));
    ASSERT_TRUE(waitForMessageCallback(1000));
    ASSERT_EQ(std::get<uint32_t>(parsed_data_.at("speed_slider_mask")), 1u);

    writer_->stop();
    writer_->init(1);

    ASSERT_TRUE(writer_->sendInputIntRegister(25, 1));
    ASSERT_TRUE(waitForMessageCallback(1000));
    EXPECT_EQ(std::get<int32_t>(parsed_data_.at("input_int_register_25")), 1);
    EXPECT_EQ(std::get<uint32_t>(parsed_data_.at("speed_slider_mask")), 0u);
    EXPECT_DOUBLE_EQ(std::get<double>(parsed_data_.at("speed_slider_fraction")), 0.0);
    EXPECT_DOUBLE_EQ(std::get<double>(parsed_data_.at("input_double_register_25")), 0.0);

    // Restart once more, so that the next case starts from a fresh session.
    writer_->stop();
    writer_->init(1);
  }
}

TEST_F(RTDEWriterTest, send_standard_digital_output)
{
  uint8_t expected_standard_digital_output_mask = 4;
  uint8_t pin = 2;
  bool send_pin_value = true;
  EXPECT_TRUE(writer_->sendStandardDigitalOutput(pin, send_pin_value));

  waitForMessageCallback(1000);

  ASSERT_TRUE(dataFieldExist("standard_digital_output"));
  ASSERT_TRUE(dataFieldExist("standard_digital_output_mask"));

  bool received_pin_value = std::get<uint8_t>(parsed_data_["standard_digital_output"]) != 0;
  uint8_t received_standard_digital_output_mask = std::get<uint8_t>(parsed_data_["standard_digital_output_mask"]);

  EXPECT_EQ(send_pin_value, received_pin_value);
  EXPECT_EQ(expected_standard_digital_output_mask, received_standard_digital_output_mask);

  // Changing pins above 7, should return false.
  pin = 8;
  EXPECT_FALSE(writer_->sendStandardDigitalOutput(pin, send_pin_value));

  // Set pin to value false
  pin = 2;
  EXPECT_TRUE(writer_->sendStandardDigitalOutput(pin, false));
  waitForMessageCallback(1000);
  received_pin_value = std::get<uint8_t>(parsed_data_["standard_digital_output"]) != 0;
  received_standard_digital_output_mask = std::get<uint8_t>(parsed_data_["standard_digital_output_mask"]);
  EXPECT_EQ(received_pin_value, false);
  EXPECT_EQ(expected_standard_digital_output_mask, received_standard_digital_output_mask);
}

TEST_F(RTDEWriterTest, standard_digital_output_is_not_available_on_cb7)
{
  writer_->stop();
  writer_->setControlBoxType(ControlBoxType::CB7);
  writer_->init(1);

  EXPECT_FALSE(writer_->sendStandardDigitalOutput(2, true));
  EXPECT_FALSE(waitForMessageCallback());
}

TEST_F(RTDEWriterTest, send_configurable_digital_output)
{
  uint8_t expected_configurable_digital_output_mask = 8;
  uint8_t pin = 3;
  bool send_pin_value = true;
  EXPECT_TRUE(writer_->sendConfigurableDigitalOutput(pin, send_pin_value));

  waitForMessageCallback(1000);

  ASSERT_TRUE(dataFieldExist("configurable_digital_output"));
  ASSERT_TRUE(dataFieldExist("configurable_digital_output_mask"));

  bool received_pin_value = std::get<uint8_t>(parsed_data_["configurable_digital_output"]) != 0;
  uint8_t received_configurable_digital_output_mask = std::get<uint8_t>(parsed_data_["configurable_digital_output_"
                                                                                     "mask"]);

  EXPECT_EQ(send_pin_value, received_pin_value);
  EXPECT_EQ(expected_configurable_digital_output_mask, received_configurable_digital_output_mask);

  // Changing pins above 7, should return false.
  pin = 8;
  EXPECT_FALSE(writer_->sendConfigurableDigitalOutput(pin, send_pin_value));

  // Set pin to value false
  pin = 2;
  expected_configurable_digital_output_mask = 0b0000100;
  EXPECT_TRUE(writer_->sendConfigurableDigitalOutput(pin, false));
  waitForMessageCallback(1000);
  received_pin_value = std::get<uint8_t>(parsed_data_["configurable_digital_output"]) != 0;
  received_configurable_digital_output_mask = std::get<uint8_t>(parsed_data_["configurable_digital_output_mask"]);
  EXPECT_EQ(received_pin_value, false);
  EXPECT_EQ(expected_configurable_digital_output_mask, received_configurable_digital_output_mask);
}

TEST_F(RTDEWriterTest, send_protocol_v3_configurable_digital_output)
{
  useProtocol3ConfigurableDigitalOutputs();

  const uint8_t pin = 15;
  ASSERT_TRUE(writer_->sendConfigurableDigitalOutput(pin, true));
  ASSERT_TRUE(waitForMessageCallback(1000));

  ASSERT_TRUE(dataFieldExist("configurable_digital_output"));
  ASSERT_TRUE(dataFieldExist("configurable_digital_output_mask"));
  EXPECT_EQ(std::get<uint32_t>(parsed_data_["configurable_digital_output"]), uint32_t{ 1 } << pin);
  EXPECT_EQ(std::get<uint32_t>(parsed_data_["configurable_digital_output_mask"]), uint32_t{ 1 } << pin);
  EXPECT_FALSE(writer_->sendConfigurableDigitalOutput(16, true));
}

TEST_F(RTDEWriterTest, send_tool_digital_output)
{
  uint8_t expected_tool_digital_output_mask = 1;
  uint8_t pin = 0;
  bool send_pin_value = true;
  EXPECT_TRUE(writer_->sendToolDigitalOutput(pin, send_pin_value));

  waitForMessageCallback(1000);

  ASSERT_TRUE(dataFieldExist("tool_digital_output"));
  ASSERT_TRUE(dataFieldExist("tool_digital_output_mask"));

  bool received_pin_value = std::get<uint8_t>(parsed_data_["tool_digital_output"]) != 0;
  uint8_t received_tool_digital_output_mask = std::get<uint8_t>(parsed_data_["tool_digital_output_mask"]);

  EXPECT_EQ(send_pin_value, received_pin_value);
  EXPECT_EQ(expected_tool_digital_output_mask, received_tool_digital_output_mask);

  // An unknown flange conservatively supports only tool outputs 0 and 1.
  pin = 2;
  EXPECT_FALSE(writer_->sendToolDigitalOutput(pin, send_pin_value));
}

TEST_F(RTDEWriterTest, send_v2_tool_flange_digital_output)
{
  useV2ToolFlange();

  const uint8_t pin = 5;
  const uint8_t expected_tool_digital_output_mask = uint8_t{ 1 } << pin;
  ASSERT_TRUE(writer_->sendToolDigitalOutput(pin, true));
  ASSERT_TRUE(waitForMessageCallback(1000));

  ASSERT_TRUE(dataFieldExist("tool_digital_output"));
  ASSERT_TRUE(dataFieldExist("tool_digital_output_mask"));
  EXPECT_NE(std::get<uint8_t>(parsed_data_["tool_digital_output"]) & expected_tool_digital_output_mask, 0);
  EXPECT_EQ(std::get<uint8_t>(parsed_data_["tool_digital_output_mask"]), expected_tool_digital_output_mask);

  const uint8_t first_extended_pin = 2;
  ASSERT_TRUE(writer_->sendToolDigitalOutput(first_extended_pin, false));
  ASSERT_TRUE(waitForMessageCallback(1000));
  EXPECT_EQ(std::get<uint8_t>(parsed_data_["tool_digital_output"]) & (uint8_t{ 1 } << first_extended_pin), 0);
  EXPECT_EQ(std::get<uint8_t>(parsed_data_["tool_digital_output_mask"]), uint8_t{ 1 } << first_extended_pin);

  EXPECT_FALSE(writer_->sendToolDigitalOutput(6, true));
}

TEST_F(RTDEWriterTest, send_standard_analog_output_unknown_domain)
{
  uint8_t expected_standard_analog_output_mask = 1;

  uint8_t pin = 0;
  double send_analog_output = 1;
  EXPECT_TRUE(writer_->sendStandardAnalogOutput(pin, send_analog_output));

  waitForMessageCallback(1000);

  ASSERT_TRUE(dataFieldExist("standard_analog_output_0"));
  ASSERT_TRUE(dataFieldExist("standard_analog_output_1"));
  ASSERT_TRUE(dataFieldExist("standard_analog_output_mask"));
  ASSERT_TRUE(dataFieldExist("standard_analog_output_type"));

  double received_analog_output = std::get<double>(parsed_data_["standard_analog_output_0"]);
  uint8_t received_standard_analog_output_mask = std::get<uint8_t>(parsed_data_["standard_analog_output_mask"]);
  uint8_t received_standard_analog_output_type = std::get<uint8_t>(parsed_data_["standard_analog_output_type"]);

  EXPECT_EQ(send_analog_output, received_analog_output);
  EXPECT_EQ(expected_standard_analog_output_mask, received_standard_analog_output_mask);
  // The test server sets this to 0 if not given
  EXPECT_EQ(0, received_standard_analog_output_type);
}

TEST_F(RTDEWriterTest, send_standard_analog_output_voltage)
{
  uint8_t pin = 0;
  AnalogOutputType type = AnalogOutputType::VOLTAGE;
  double send_analog_output = 1;

  uint8_t expected_standard_analog_output_mask = 1;
  uint8_t expected_standard_analog_output_type = 1;

  EXPECT_TRUE(writer_->sendStandardAnalogOutput(pin, send_analog_output, type));

  waitForMessageCallback(1000);

  double received_analog_output = std::get<double>(parsed_data_["standard_analog_output_0"]);
  uint8_t received_standard_analog_output_mask = std::get<uint8_t>(parsed_data_["standard_analog_output_mask"]);
  uint8_t received_standard_analog_output_type = std::get<uint8_t>(parsed_data_["standard_analog_output_type"]);

  EXPECT_EQ(send_analog_output, received_analog_output);
  EXPECT_EQ(expected_standard_analog_output_mask, received_standard_analog_output_mask);
  EXPECT_EQ(expected_standard_analog_output_type, received_standard_analog_output_type);

  pin = 1;
  expected_standard_analog_output_mask = 2;
  expected_standard_analog_output_type = 2;

  EXPECT_TRUE(writer_->sendStandardAnalogOutput(pin, send_analog_output, type));

  waitForMessageCallback(1000);

  received_analog_output = std::get<double>(parsed_data_["standard_analog_output_1"]);
  received_standard_analog_output_mask = std::get<uint8_t>(parsed_data_["standard_analog_output_mask"]);
  received_standard_analog_output_type = std::get<uint8_t>(parsed_data_["standard_analog_output_type"]);

  EXPECT_EQ(send_analog_output, received_analog_output);
  EXPECT_EQ(expected_standard_analog_output_mask, received_standard_analog_output_mask);
  EXPECT_EQ(expected_standard_analog_output_type, received_standard_analog_output_type);
}

TEST_F(RTDEWriterTest, send_standard_analog_output_current)
{
  uint8_t pin = 0;
  AnalogOutputType type = AnalogOutputType::CURRENT;
  double send_analog_output = 1;

  uint8_t expected_standard_analog_output_mask = 1;
  uint8_t expected_standard_analog_output_type = 0;

  EXPECT_TRUE(writer_->sendStandardAnalogOutput(pin, send_analog_output, type));

  waitForMessageCallback(1000);

  double received_analog_output = std::get<double>(parsed_data_["standard_analog_output_0"]);
  uint8_t received_standard_analog_output_mask = std::get<uint8_t>(parsed_data_["standard_analog_output_mask"]);
  uint8_t received_standard_analog_output_type = std::get<uint8_t>(parsed_data_["standard_analog_output_type"]);

  EXPECT_EQ(send_analog_output, received_analog_output);
  EXPECT_EQ(expected_standard_analog_output_mask, received_standard_analog_output_mask);
  EXPECT_EQ(expected_standard_analog_output_type, received_standard_analog_output_type);

  pin = 1;
  expected_standard_analog_output_mask = 2;
  expected_standard_analog_output_type = 0;

  EXPECT_TRUE(writer_->sendStandardAnalogOutput(pin, send_analog_output, type));

  waitForMessageCallback(1000);

  received_analog_output = std::get<double>(parsed_data_["standard_analog_output_1"]);
  received_standard_analog_output_mask = std::get<uint8_t>(parsed_data_["standard_analog_output_mask"]);
  received_standard_analog_output_type = std::get<uint8_t>(parsed_data_["standard_analog_output_type"]);

  EXPECT_EQ(send_analog_output, received_analog_output);
  EXPECT_EQ(expected_standard_analog_output_mask, received_standard_analog_output_mask);
  EXPECT_EQ(expected_standard_analog_output_type, received_standard_analog_output_type);
}

TEST_F(RTDEWriterTest, send_standard_analog_output_illegal_input_fails)
{
  uint8_t pin = 0;
  double send_analog_output = 1;

  // Pin should be either 0 or 1
  pin = 2;
  EXPECT_FALSE(writer_->sendStandardAnalogOutput(pin, send_analog_output));

  // Setting analog output below 0 or above 1, should return false
  pin = 1;
  EXPECT_FALSE(writer_->sendStandardAnalogOutput(pin, 1.1));
  EXPECT_FALSE(writer_->sendStandardAnalogOutput(pin, -0.1));
}

TEST_F(RTDEWriterTest, send_input_bit_register)
{
  uint32_t register_id = 65;
  bool send_register_value = true;
  EXPECT_TRUE(writer_->sendInputBitRegister(register_id, send_register_value));

  waitForMessageCallback(1000);

  ASSERT_TRUE(dataFieldExist("input_bit_register_65"));

  bool received_register_value = std::get<bool>(parsed_data_["input_bit_register_65"]);

  EXPECT_EQ(send_register_value, received_register_value);

  // Changing registers below 64 and above 127, should return false.
  register_id = 63;
  EXPECT_FALSE(writer_->sendInputBitRegister(register_id, send_register_value));
  register_id = 128;
  EXPECT_FALSE(writer_->sendInputBitRegister(register_id, send_register_value));
}

TEST_F(RTDEWriterTest, send_input_int_register)
{
  uint32_t register_id = 25;
  int32_t send_register_value = 21;
  EXPECT_TRUE(writer_->sendInputIntRegister(register_id, send_register_value));

  waitForMessageCallback(1000);

  ASSERT_TRUE(dataFieldExist("input_int_register_25"));

  int32_t received_register_value = std::get<int32_t>(parsed_data_["input_int_register_25"]);

  EXPECT_EQ(send_register_value, received_register_value);

  // Changing registers below 23 and above 48, should return false.
  register_id = 23;
  EXPECT_FALSE(writer_->sendInputIntRegister(register_id, send_register_value));
  register_id = 48;
  EXPECT_FALSE(writer_->sendInputIntRegister(register_id, send_register_value));
}

TEST_F(RTDEWriterTest, send_input_double_register)
{
  uint32_t register_id = 25;
  double send_register_value = 2.1;
  EXPECT_TRUE(writer_->sendInputDoubleRegister(register_id, send_register_value));

  waitForMessageCallback(1000);

  ASSERT_TRUE(dataFieldExist("input_double_register_25"));

  double received_register_value = std::get<double>(parsed_data_["input_double_register_25"]);

  EXPECT_EQ(send_register_value, received_register_value);

  // Changing registers below 23 and above 48, should return false.
  register_id = 23;
  EXPECT_FALSE(writer_->sendInputDoubleRegister(register_id, send_register_value));
  register_id = 48;
  EXPECT_FALSE(writer_->sendInputDoubleRegister(register_id, send_register_value));
}

TEST_F(RTDEWriterTest, send_external_force_torque)
{
  vector6d_t send_external_force_torque = { 1.0, 2.0, 3.0, 4.0, 5.0, 6.0 };
  EXPECT_TRUE(writer_->sendExternalForceTorque(send_external_force_torque));

  waitForMessageCallback(1000);

  ASSERT_TRUE(dataFieldExist("external_force_torque"));

  vector6d_t received_external_force_torque = std::get<vector6d_t>(parsed_data_["external_force_torque"]);

  EXPECT_EQ(send_external_force_torque[0], received_external_force_torque[0]);
  EXPECT_EQ(send_external_force_torque[1], received_external_force_torque[1]);
  EXPECT_EQ(send_external_force_torque[2], received_external_force_torque[2]);
  EXPECT_EQ(send_external_force_torque[3], received_external_force_torque[3]);
  EXPECT_EQ(send_external_force_torque[4], received_external_force_torque[4]);
  EXPECT_EQ(send_external_force_torque[5], received_external_force_torque[5]);
}

TEST_F(RTDEWriterTest, send_data_package)
{
  const uint32_t send_speed_slider_mask = 1;
  const double send_speed_slider_fraction = 0.7;
  const bool standard_digital_output_value = true;
  const uint8_t standard_digital_output_mask = 0b00000001;  // pin 1

  rtde_interface::DataPackage data_package(input_recipe_);
  ASSERT_TRUE(data_package.setData("speed_slider_fraction", send_speed_slider_fraction));
  ASSERT_TRUE(data_package.setData("speed_slider_mask", send_speed_slider_mask));
  ASSERT_TRUE(
      data_package.setData("standard_digital_output", static_cast<uint8_t>(standard_digital_output_value ? 255 : 0)));
  ASSERT_TRUE(data_package.setData("standard_digital_output_mask", standard_digital_output_mask));

  EXPECT_TRUE(writer_->sendPackage(data_package));

  waitForMessageCallback(1000);

  ASSERT_TRUE(dataFieldExist("speed_slider_fraction"));
  ASSERT_TRUE(dataFieldExist("speed_slider_mask"));
  ASSERT_TRUE(dataFieldExist("standard_digital_output"));
  ASSERT_TRUE(dataFieldExist("standard_digital_output_mask"));

  double received_speed_slider_fraction = std::get<double>(parsed_data_["speed_slider_fraction"]);
  uint32_t received_speed_slider_mask = std::get<uint32_t>(parsed_data_["speed_slider_mask"]);
  bool received_standard_digital_output_value = std::get<uint8_t>(parsed_data_["standard_digital_output"]) != 0;
  uint8_t received_standard_digital_output_mask = std::get<uint8_t>(parsed_data_["standard_digital_output_mask"]);

  EXPECT_EQ(send_speed_slider_fraction, received_speed_slider_fraction);
  EXPECT_EQ(send_speed_slider_mask, received_speed_slider_mask);
  EXPECT_EQ(standard_digital_output_value, received_standard_digital_output_value);
  EXPECT_EQ(standard_digital_output_mask, received_standard_digital_output_mask);
}

// The fields an application leaves alone are sent as zeros, so a package means the same thing no
// matter which values happened to be sent before it.
TEST_F(RTDEWriterTest, unset_fields_are_sent_as_zeros)
{
  ASSERT_TRUE(writer_->sendSpeedSlider(0.7));
  ASSERT_TRUE(waitForMessageCallback(1000));
  ASSERT_TRUE(dataFieldExist("speed_slider_fraction"));
  ASSERT_EQ(std::get<double>(parsed_data_["speed_slider_fraction"]), 0.7);

  rtde_interface::DataPackage data_package(input_recipe_);
  ASSERT_TRUE(data_package.setData("standard_analog_output_0", 0.4));
  ASSERT_TRUE(writer_->sendPackage(data_package));
  ASSERT_TRUE(waitForMessageCallback(1000));

  ASSERT_TRUE(dataFieldExist("standard_analog_output_0"));
  EXPECT_EQ(std::get<double>(parsed_data_["standard_analog_output_0"]), 0.4);
  ASSERT_TRUE(dataFieldExist("speed_slider_fraction"));
  EXPECT_EQ(std::get<double>(parsed_data_["speed_slider_fraction"]), 0.0);
}

// A package the robot's types have been applied to already has the send buffer's layout, which is
// the path a real-time loop takes. It has to put the same thing on the wire as the partial flow.
TEST_F(RTDEWriterTest, send_data_package_typed_by_the_robot)
{
  rtde_interface::DataPackage data_package(input_recipe_);
  data_package.setTypes(input_recipe_types_);
  ASSERT_TRUE(data_package.setData("standard_analog_output_0", 0.4));

  EXPECT_TRUE(writer_->sendPackage(data_package));
  ASSERT_TRUE(waitForMessageCallback(1000));

  ASSERT_TRUE(dataFieldExist("standard_analog_output_0"));
  EXPECT_EQ(std::get<double>(parsed_data_["standard_analog_output_0"]), 0.4);
  ASSERT_TRUE(dataFieldExist("speed_slider_fraction"));
  EXPECT_EQ(std::get<double>(parsed_data_["speed_slider_fraction"]), 0.0);
}

// Values sitting in the store buffer must not leak into a newly created package; emptyCopy()
// builds from zeros_, not from the live values.
TEST_F(RTDEWriterTest, create_data_package_is_typed_and_zeroed)
{
  ASSERT_TRUE(writer_->sendSpeedSlider(0.7));
  ASSERT_TRUE(waitForMessageCallback(1000));

  rtde_interface::DataPackage data_package = writer_->createDataPackage();
  EXPECT_TRUE(data_package.isTyped());
  double speed_slider_fraction = 1.0;
  ASSERT_TRUE(data_package.getData("speed_slider_fraction", speed_slider_fraction));
  EXPECT_DOUBLE_EQ(speed_slider_fraction, 0.0);
}

// Once the package carries the robot's types, a mismatch is reported by setData() itself.
TEST_F(RTDEWriterTest, create_data_package_rejects_a_wrong_type_immediately)
{
  rtde_interface::DataPackage data_package = writer_->createDataPackage();
  EXPECT_FALSE(data_package.setData("speed_slider_mask", static_cast<uint8_t>(1)));
}

TEST_F(RTDEWriterTest, send_data_package_created_by_the_writer)
{
  rtde_interface::DataPackage data_package = writer_->createDataPackage();
  ASSERT_TRUE(data_package.setData("standard_analog_output_0", 0.4));

  EXPECT_TRUE(writer_->sendPackage(data_package));
  ASSERT_TRUE(waitForMessageCallback(1000));

  ASSERT_TRUE(dataFieldExist("standard_analog_output_0"));
  EXPECT_EQ(std::get<double>(parsed_data_["standard_analog_output_0"]), 0.4);
  ASSERT_TRUE(dataFieldExist("speed_slider_fraction"));
  EXPECT_EQ(std::get<double>(parsed_data_["speed_slider_fraction"]), 0.0);
}

TEST_F(RTDEWriterTest, create_data_package_before_types_are_known_throws)
{
  rtde_interface::RTDEWriter writer(stream_.get(), input_recipe_);
  EXPECT_THROW(writer.createDataPackage(), UrException);
}

// A running writer with untyped buffers would let a helper type only its own fields and report
// success, while the partially typed package serializes to nothing.
TEST_F(RTDEWriterTest, init_without_recipe_types_throws)
{
  writer_->stop();
  rtde_interface::RTDEWriter writer(stream_.get(), input_recipe_);
  EXPECT_THROW(writer.init(1), UrException);

  EXPECT_FALSE(writer.sendSpeedSlider(0.5));
  EXPECT_THROW(writer.createDataPackage(), UrException);
  EXPECT_FALSE(waitForMessageCallback(100));
  EXPECT_TRUE(parsed_data_.empty());
}

// Without a writer thread nothing is sent, so accepting an update would report a success that
// never reaches the robot.
TEST_F(RTDEWriterTest, sends_are_rejected_while_stopped)
{
  writer_->stop();

  auto package = urcl::test::typedPackage(input_recipe_, input_recipe_types_);
  ASSERT_TRUE(package.setData("speed_slider_fraction", 0.9));
  EXPECT_FALSE(writer_->sendPackage(package));
  EXPECT_FALSE(writer_->sendSpeedSlider(0.5));
  EXPECT_FALSE(writer_->sendStandardDigitalOutput(2, true));
  EXPECT_FALSE(writer_->sendConfigurableDigitalOutput(2, true));
  EXPECT_FALSE(writer_->sendToolDigitalOutput(1, true));
  EXPECT_FALSE(writer_->sendStandardAnalogOutput(0, 0.5));
  EXPECT_FALSE(writer_->sendInputBitRegister(65, true));
  EXPECT_FALSE(writer_->sendInputIntRegister(25, 7));
  EXPECT_FALSE(writer_->sendInputDoubleRegister(25, 1.5));
  EXPECT_FALSE(writer_->sendExternalForceTorque({ 1, 2, 3, 4, 5, 6 }));
  EXPECT_FALSE(waitForMessageCallback(100));

  // The rejected calls must not have left values behind for the next send to transmit.
  writer_->init(1);
  ASSERT_TRUE(writer_->sendStandardDigitalOutput(3, true));
  ASSERT_TRUE(waitForMessageCallback(1000));
  ASSERT_TRUE(dataFieldExist("speed_slider_fraction"));
  EXPECT_EQ(std::get<double>(parsed_data_["speed_slider_fraction"]), 0.0);
  ASSERT_TRUE(dataFieldExist("input_int_register_25"));
  EXPECT_EQ(std::get<int32_t>(parsed_data_["input_int_register_25"]), 0);
  ASSERT_TRUE(dataFieldExist("input_double_register_25"));
  EXPECT_EQ(std::get<double>(parsed_data_["input_double_register_25"]), 0.0);
}

TEST_F(RTDEWriterTest, invalid_recipe_types_while_stopped_allow_valid_setup_and_init)
{
  writer_->stop();
  writer_->setInputRecipe(input_recipe_);
  ASSERT_FALSE(input_recipe_types_.empty());
  const std::vector<DataType> too_few(input_recipe_types_.begin(), input_recipe_types_.end() - 1);
  auto too_many = input_recipe_types_;
  too_many.push_back(DataType::DOUBLE);

  EXPECT_THROW(writer_->setRecipeTypes(too_few), UrException);
  EXPECT_THROW(writer_->setRecipeTypes(too_many), UrException);
  ASSERT_NO_THROW(writer_->setRecipeTypes(input_recipe_types_));
  ASSERT_NO_THROW(writer_->init(1));

  auto package = writer_->createDataPackage();
  EXPECT_TRUE(package.isTyped());
  const auto expected = urcl::test::typedPackage(input_recipe_, input_recipe_types_);
  EXPECT_EQ(package.layoutHash(), expected.layoutHash());
  for (const auto& field : input_recipe_)
  {
    EXPECT_EQ(package.getDataType(field), expected.getDataType(field)) << field;
  }
  writer_->stop();
}

TEST_F(RTDEWriterTest, typing_and_retyping_initialize_both_send_buffers)
{
  // Compare parsed fields, not TCP callbacks or raw receive chunks. Each send below is
  // acknowledged before another is queued, since the writer may coalesce pending writes.
  const auto expect_package = [this](const rtde_interface::DataPackage& expected) {
    ASSERT_EQ(parsed_data_.size(), input_recipe_.size());
    for (const auto& field : input_recipe_)
    {
      ASSERT_TRUE(dataFieldExist(field));
      std::visit(
          [&](const auto& received) {
            std::decay_t<decltype(received)> value{};
            ASSERT_TRUE(expected.getData(field, value));
            EXPECT_EQ(received, value) << field;
          },
          parsed_data_.at(field));
    }
  };
  const std::vector<std::string> byte_masks{ "standard_digital_output_mask", "configurable_digital_output_mask",
                                             "tool_digital_output_mask", "standard_analog_output_mask" };
  std::vector<rtde_interface::DataPackage> packages{ writer_->createDataPackage(), writer_->createDataPackage() };
  for (size_t i = 0; i < packages.size(); ++i)
  {
    SCOPED_TRACE(i);
    auto& package = packages[i];
    const double value = i == 0 ? 0.25 : 0.75;
    ASSERT_TRUE(package.setData("speed_slider_mask", uint32_t{ 1 }));
    for (const auto& mask : byte_masks)
    {
      ASSERT_TRUE(package.setData(mask, uint8_t{ 1 }));
    }
    ASSERT_TRUE(package.setData("speed_slider_fraction", value));
    ASSERT_TRUE(package.setData("standard_digital_output", uint8_t{ 0xa5 }));
    ASSERT_TRUE(package.setData("configurable_digital_output", uint8_t{ 0x5a }));
    ASSERT_TRUE(package.setData("tool_digital_output", uint8_t{ 3 }));
    ASSERT_TRUE(package.setData("standard_analog_output_type", uint8_t{ 3 }));
    ASSERT_TRUE(package.setData("standard_analog_output_0", value));
    ASSERT_TRUE(package.setData("standard_analog_output_1", value));
    ASSERT_TRUE(package.setData("input_bit_register_65", true));
    ASSERT_TRUE(package.setData("input_int_register_25", int32_t{ -42 }));
    ASSERT_TRUE(package.setData("input_double_register_25", value));
    ASSERT_TRUE(package.setData("external_force_torque", vector6d_t{ value, -2, 3, -4, 5, -6 }));
    ASSERT_TRUE(writer_->sendPackage(package));
    ASSERT_TRUE(waitForMessageCallback(1000));
    ASSERT_NO_FATAL_FAILURE(expect_package(package));
  }

  // Reuse both buffers without overwriting the whole package. Masks must have been reset, while
  // every non-mask value keeps what the last package sent, whichever buffer the write lands in.
  // See https://github.com/UniversalRobots/Universal_Robots_Client_Library/issues/643
  auto expected_package = packages.back();
  ASSERT_TRUE(expected_package.resetData("speed_slider_mask"));
  for (const auto& mask : byte_masks)
  {
    ASSERT_TRUE(expected_package.resetData(mask));
  }
  for (size_t i = 0; i < packages.size(); ++i)
  {
    SCOPED_TRACE(i);
    const int32_t value = i == 0 ? -123 : 456;
    ASSERT_TRUE(expected_package.setData("input_int_register_25", value));
    ASSERT_TRUE(writer_->sendInputIntRegister(25, value));
    ASSERT_TRUE(waitForMessageCallback(1000));
    ASSERT_NO_FATAL_FAILURE(expect_package(expected_package));
  }

  writer_->stop();
  // Change the layout while stopped, then restore the fixture's wire types. No sends occur
  // under the temporary recipe types, which the fixture is not configured to parse.
  writer_->setRecipeTypes(std::vector<rtde_interface::DataType>(input_recipe_.size(), DataType::UINT8));
  writer_->setRecipeTypes(input_recipe_types_);
  writer_->init(1);
  for (const double value : { -1.25, 2.5 })
  {
    SCOPED_TRACE(value);
    auto expected = urcl::test::typedPackage(input_recipe_, input_recipe_types_);
    ASSERT_TRUE(expected.setData("input_double_register_25", value));
    ASSERT_TRUE(writer_->sendInputDoubleRegister(25, value));
    ASSERT_TRUE(waitForMessageCallback(1000));
    // Both buffers must have their old data and masks cleared, not just the current store.
    ASSERT_NO_FATAL_FAILURE(expect_package(expected));
  }
}

// A package has to be built from the recipe that was registered, since the fallback copies
// position by position and cannot map a subset onto a larger recipe.
TEST_F(RTDEWriterTest, send_data_package_built_from_a_partial_recipe_fails)
{
  rtde_interface::DataPackage data_package({ "speed_slider_mask", "speed_slider_fraction" });
  ASSERT_TRUE(data_package.setData("speed_slider_fraction", 0.7));

  EXPECT_FALSE(writer_->sendPackage(data_package));
}

// The robot is the authority on a field's type, so writing one with the wrong type has to be
// reported rather than serialized into a package the robot would misread.
TEST_F(RTDEWriterTest, send_data_package_with_wrong_field_type_fails)
{
  rtde_interface::DataPackage data_package(input_recipe_);
  // The robot reports speed_slider_mask as UINT32
  ASSERT_TRUE(data_package.setData("speed_slider_mask", static_cast<uint8_t>(1)));

  EXPECT_FALSE(writer_->sendPackage(data_package));
}

// A rejected package must not write the fields that did match into the store buffer, or a later
// specialized send would transmit those leftover values.
TEST_F(RTDEWriterTest, failed_send_package_does_not_overwrite_the_store_buffer)
{
  rtde_interface::DataPackage data_package(input_recipe_);
  ASSERT_TRUE(data_package.setData("speed_slider_fraction", 0.9));
  ASSERT_TRUE(data_package.setData("speed_slider_mask", static_cast<uint8_t>(1)));

  EXPECT_FALSE(writer_->sendPackage(data_package));

  ASSERT_TRUE(writer_->sendStandardDigitalOutput(2, true));
  ASSERT_TRUE(waitForMessageCallback(1000));

  ASSERT_TRUE(dataFieldExist("speed_slider_fraction"));
  EXPECT_EQ(std::get<double>(parsed_data_["speed_slider_fraction"]), 0.0);
}

TEST_F(RTDEWriterTest, send_data_package_with_unknown_field_fails)
{
  rtde_interface::DataPackage data_package({ "not_a_field_the_robot_knows" });
  ASSERT_TRUE(data_package.setData("not_a_field_the_robot_knows", 1.0));

  EXPECT_FALSE(writer_->sendPackage(data_package));
}

// Until the robot has reported the data types of the input recipe, there is nothing to serialize
// against.
TEST_F(RTDEWriterTest, send_data_package_before_types_are_known_fails)
{
  rtde_interface::RTDEWriter writer(stream_.get(), input_recipe_);
  rtde_interface::DataPackage data_package(input_recipe_);
  ASSERT_TRUE(data_package.setData("speed_slider_fraction", 0.5));

  EXPECT_FALSE(writer.sendPackage(data_package));
}

TEST_F(RTDEWriterTest, init_while_running_throws)
{
  EXPECT_THROW(writer_->init(1), UrException);
}

TEST_F(RTDEWriterTest, set_recipe_while_running_throws)
{
  EXPECT_THROW(writer_->setInputRecipe(input_recipe_), UrException);
}

TEST_F(RTDEWriterTest, setup_mutators_throw_while_running_and_work_after_stop)
{
  EXPECT_THROW(writer_->setRecipeTypes(input_recipe_types_), UrException);
  EXPECT_THROW(writer_->setProtocolVersion(1), UrException);
  EXPECT_THROW(writer_->setToolFlangeType(ToolFlangeType::V2), UrException);
  EXPECT_THROW(writer_->setControlBoxType(ControlBoxType::CB7), UrException);

  writer_->stop();

  EXPECT_NO_THROW(writer_->setRecipeTypes(input_recipe_types_));
  EXPECT_NO_THROW(writer_->setProtocolVersion(1));
  EXPECT_NO_THROW(writer_->setToolFlangeType(ToolFlangeType::V2));
  EXPECT_NO_THROW(writer_->setControlBoxType(ControlBoxType::CB7));
}

TEST_F(RTDEWriterTest, create_data_package_after_stop_throws)
{
  writer_->stop();
  EXPECT_THROW(writer_->createDataPackage(), UrException);
}

TEST_F(RTDEWriterTest, set_input_recipe_after_stop_succeeds)
{
  writer_->stop();

  const std::vector<std::string> new_recipe{ "speed_slider_mask", "speed_slider_fraction" };
  const std::vector<rtde_interface::DataType> new_types{ DataType::UINT32, DataType::DOUBLE };
  EXPECT_NO_THROW(writer_->setInputRecipe(new_recipe));
  EXPECT_NO_THROW(writer_->setRecipeTypes(new_types));
  EXPECT_NO_THROW(writer_->init(1));

  rtde_interface::DataPackage data_package = writer_->createDataPackage();
  EXPECT_TRUE(data_package.isTyped());
  EXPECT_EQ(data_package.getDataType("speed_slider_fraction"), rtde_interface::DataType::DOUBLE);
  ASSERT_TRUE(data_package.setData("speed_slider_fraction", 0.4));
  EXPECT_FALSE(data_package.getDataType("standard_digital_output").has_value());
}

TEST_F(RTDEWriterTest, get_protocol_version_returns_the_set_value)
{
  writer_->stop();
  writer_->setProtocolVersion(1);
  EXPECT_EQ(writer_->getProtocolVersion(), 1);
  writer_->setProtocolVersion(2);
  EXPECT_EQ(writer_->getProtocolVersion(), 2);
  writer_->setProtocolVersion(3);
  EXPECT_EQ(writer_->getProtocolVersion(), 3);
}

TEST_F(RTDEWriterTest, get_tool_flange_type_returns_the_set_value)
{
  writer_->stop();
  EXPECT_EQ(writer_->getToolFlangeType(), ToolFlangeType::UNKNOWN);
  writer_->setToolFlangeType(ToolFlangeType::V1);
  EXPECT_EQ(writer_->getToolFlangeType(), ToolFlangeType::V1);
  writer_->setToolFlangeType(ToolFlangeType::V2);
  EXPECT_EQ(writer_->getToolFlangeType(), ToolFlangeType::V2);
}

TEST_F(RTDEWriterTest, get_control_box_type_returns_the_set_value)
{
  writer_->stop();
  EXPECT_EQ(writer_->getControlBoxType(), ControlBoxType::UNKNOWN);
  writer_->setControlBoxType(ControlBoxType::CB5);
  EXPECT_EQ(writer_->getControlBoxType(), ControlBoxType::CB5);
  writer_->setControlBoxType(ControlBoxType::CB7);
  EXPECT_EQ(writer_->getControlBoxType(), ControlBoxType::CB7);
}

TEST(rtde_writer, serializes_protocol_version_1_without_a_recipe_id)
{
  comm::TCPServer server(0);
  std::mutex mutex;
  std::condition_variable cv;
  bool received = false;
  std::vector<uint8_t> payload;
  server.setMessageCallback([&](const socket_t, char* buffer, int nbytesrecv) {
    std::lock_guard<std::mutex> lock(mutex);
    const auto* bytes = reinterpret_cast<const uint8_t*>(buffer);
    payload.insert(payload.end(), bytes, bytes + nbytesrecv);
    // TCP may split one frame over several callbacks, so the bytes are only reported once the
    // length in the two-byte header says the frame is complete.
    if (payload.size() >= sizeof(rtde_interface::PackageHeader::_package_size_type))
    {
      const size_t frame_size = (static_cast<size_t>(payload[0]) << 8) | payload[1];
      if (payload.size() >= frame_size)
      {
        received = true;
        cv.notify_one();
      }
    }
  });
  server.start();

  comm::URStream<rtde_interface::RTDEPackage> stream("127.0.0.1", server.getPort());
  ASSERT_TRUE(stream.connect());

  const std::vector<std::string> recipe{ "speed_slider_mask" };
  const std::vector<rtde_interface::DataType> types{ DataType::UINT32 };
  rtde_interface::RTDEWriter writer(&stream, recipe);
  writer.setRecipeTypes(types);
  writer.setProtocolVersion(1);
  writer.init(1);

  rtde_interface::DataPackage package = writer.createDataPackage();
  ASSERT_TRUE(package.setData("speed_slider_mask", static_cast<uint32_t>(0x12345678)));
  ASSERT_TRUE(writer.sendPackage(package));

  {
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds(1), [&] { return received; }));
  }
  writer.stop();

  ASSERT_GE(payload.size(), 7u);
  EXPECT_EQ(payload[0], 0x00);
  EXPECT_EQ(payload[1], 0x07);
  EXPECT_EQ(payload[2], 0x55);
  EXPECT_EQ(payload[3], 0x12);
  EXPECT_EQ(payload[4], 0x34);
  EXPECT_EQ(payload[5], 0x56);
  EXPECT_EQ(payload[6], 0x78);
}

int main(int argc, char* argv[])
{
  ::testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
