// this is for emacs file handling -*- mode: c++; indent-tabs-mode: nil -*-

// -- BEGIN LICENSE BLOCK ----------------------------------------------
// Copyright 2019 FZI Forschungszentrum Informatik
// Created on behalf of Universal Robots A/S
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
// -- END LICENSE BLOCK ------------------------------------------------

//----------------------------------------------------------------------
/*!\file
 *
 * \author  Tristan Schnell schnell@fzi.de
 * \date    2019-07-25
 *
 */
//----------------------------------------------------------------------

#include "ur_client_library/rtde/rtde_writer.h"
#include <mutex>
#include "ur_client_library/exceptions.h"
#include "ur_client_library/log.h"

namespace urcl
{
namespace rtde_interface
{
const std::vector<std::string> RTDEWriter::PREALLOCATED_INPUT_BIT_REGISTER_KEYS =
    RTDEWriter::initializePreallocatedKeys("input_bit_register_", 128);
const std::vector<std::string> RTDEWriter::PREALLOCATED_INPUT_INT_REGISTER_KEYS =
    RTDEWriter::initializePreallocatedKeys("input_int_register_", 48);
const std::vector<std::string> RTDEWriter::PREALLOCATED_INPUT_DOUBLE_REGISTER_KEYS =
    RTDEWriter::initializePreallocatedKeys("input_double_register_", 48);

const std::vector<std::string> RTDEWriter::initializePreallocatedKeys(const std::string& prefix, const size_t size)
{
  std::vector<std::string> keys(size);
  for (size_t i = 0; i < size; ++i)
  {
    keys[i] = prefix + std::to_string(i);
  }
  return keys;
}

RTDEWriter::RTDEWriter(comm::URStream<RTDEPackage>* stream, const std::vector<std::string>& recipe)
  : stream_(stream), recipe_id_(0), running_(false)
{
  setInputRecipe(recipe);
}

void RTDEWriter::setInputRecipe(const std::vector<std::string>& recipe)
{
  std::lock_guard<std::mutex> lock_guard(store_mutex_);
  if (running_)
  {
    throw UrException("Requesting to change the input recipe while the RTDEWriter is running. The writer has to be "
                      "stopped before setting the recipe.");
  }
  recipe_ = recipe;
  used_masks_.clear();
  for (const auto& field : recipe)
  {
    if (field.size() >= 5 && field.compare(field.size() - 5, 5, "_mask") == 0)
    {
      used_masks_.push_back(field);
    }
  }
  // All storage the send path needs is allocated here. The buffers stay unusable until the robot
  // has reported the data types of the recipe's fields, which setRecipeTypes() then applies without
  // allocating again.
  data_buffer0_ = std::make_shared<DataPackage>(recipe_);
  data_buffer1_ = std::make_shared<DataPackage>(recipe_);
  data_buffer0_->setProtocolVersion(protocol_version_);
  data_buffer1_->setProtocolVersion(protocol_version_);

  current_store_buffer_ = data_buffer0_;
  current_send_buffer_ = data_buffer1_;
}

void RTDEWriter::setProtocolVersion(uint16_t protocol_version)
{
  std::lock_guard<std::mutex> lock_guard(store_mutex_);
  if (running_)
  {
    throw UrException("Cannot change the RTDE protocol version while the writer is running.");
  }
  protocol_version_ = protocol_version;
  if (data_buffer0_ != nullptr)
  {
    data_buffer0_->setProtocolVersion(protocol_version);
  }
  if (data_buffer1_ != nullptr)
  {
    data_buffer1_->setProtocolVersion(protocol_version);
  }
}

uint16_t RTDEWriter::getProtocolVersion() const
{
  std::lock_guard<std::mutex> lock_guard(store_mutex_);
  return protocol_version_;
}

void RTDEWriter::setToolFlangeType(const ToolFlangeType tool_flange_type)
{
  std::lock_guard<std::mutex> lock_guard(store_mutex_);
  if (running_)
  {
    throw UrException("Cannot change the tool-flange type while the writer is running.");
  }
  tool_flange_type_ = tool_flange_type;
}

void RTDEWriter::setControlBoxType(const ControlBoxType control_box_type)
{
  std::lock_guard<std::mutex> lock_guard(store_mutex_);
  if (running_)
  {
    throw UrException("Cannot change the control-box type while the writer is running.");
  }
  control_box_type_ = control_box_type;
}

ToolFlangeType RTDEWriter::getToolFlangeType() const
{
  std::lock_guard<std::mutex> lock_guard(store_mutex_);
  return tool_flange_type_;
}

ControlBoxType RTDEWriter::getControlBoxType() const
{
  std::lock_guard<std::mutex> lock_guard(store_mutex_);
  return control_box_type_;
}

void RTDEWriter::setRecipeTypes(const std::vector<DataType>& types)
{
  std::lock_guard<std::mutex> lock_guard(store_mutex_);
  if (running_)
  {
    throw UrException("Cannot apply RTDE recipe types while the writer is running.");
  }
  data_buffer0_->setTypes(types);
  data_buffer1_->setTypes(types);
}

void RTDEWriter::init(uint8_t recipe_id)
{
  if (running_)
  {
    throw UrException("Requesting to init a RTDEWriter while it is running. The writer has to be "
                      "stopped before initializing it.");
  }
  {
    std::lock_guard<std::mutex> lock_guard(store_mutex_);
    if (running_)
    {
      throw UrException("Requesting to init a RTDEWriter while it is running. The writer has to be "
                        "stopped before initializing it.");
    }
    if (!data_buffer0_->isTyped() || !data_buffer1_->isTyped())
    {
      throw UrException("Cannot start the RTDEWriter before the data types the robot acknowledged for the input "
                        "recipe have been applied with setRecipeTypes().");
    }
    data_buffer0_->setRecipeID(recipe_id);
    data_buffer1_->setRecipeID(recipe_id);
    data_buffer0_->initEmpty();
    data_buffer1_->initEmpty();
    current_store_buffer_ = data_buffer0_;
    current_send_buffer_ = data_buffer1_;
    recipe_id_ = recipe_id;
    new_data_available_ = false;
    running_ = true;
    try
    {
      writer_thread_ = std::thread(&RTDEWriter::run, this);
    }
    catch (...)
    {
      running_ = false;
      throw;
    }
  }
}

void RTDEWriter::run()
{
  uint8_t buffer[4096];
  size_t size;
  size_t written;
  while (running_)
  {
    std::unique_lock<std::mutex> lock(store_mutex_);
    data_available_cv_.wait(lock, [this] { return new_data_available_.load() || !running_.load(); });
    {
      if (new_data_available_.load() && running_.load())
      {
        std::swap(current_store_buffer_, current_send_buffer_);
        // The new store buffer still holds the data from two sends ago. Bring it up to date, so
        // that every field keeps its last written value. Masks only apply to the package that
        // set them, so they are cleared in the new store buffer.
        current_store_buffer_->copyFrom(*current_send_buffer_);
        resetMasks(current_store_buffer_);
        new_data_available_ = false;
        lock.unlock();
        size = current_send_buffer_->serializePackage(buffer);
        stream_->write(buffer, size, written);
      }
      else
      {
        lock.unlock();
      }
    }
  }
  URCL_LOG_DEBUG("Write thread ended.");
}

void RTDEWriter::stop()
{
  {
    std::lock_guard<std::mutex> lock(store_mutex_);
    running_ = false;
    data_available_cv_.notify_one();
  }
  if (writer_thread_.joinable())
  {
    writer_thread_.join();
  }
}

bool RTDEWriter::sendPackage(const DataPackage& package)
{
  std::lock_guard<std::mutex> guard(store_mutex_);
  if (!running_ || !current_store_buffer_->copyFrom(package))
  {
    return false;
  }
  markStorageToBeSent();
  return true;
}

DataPackage RTDEWriter::createDataPackage()
{
  std::lock_guard<std::mutex> guard(store_mutex_);
  if (current_store_buffer_ == nullptr || !running_ || !current_store_buffer_->isTyped())
  {
    throw UrException("Cannot create an RTDE input data package before the robot has acknowledged the input recipe. "
                      "That happens during the RTDE handshake, so call this after RTDEClient::init().");
  }
  return current_store_buffer_->emptyCopy();
}

bool RTDEWriter::sendSpeedSlider(double speed_slider_fraction)
{
  if (speed_slider_fraction > 1.0 || speed_slider_fraction < 0.0)
  {
    std::stringstream ss;
    ss << "Speed slider fraction should be between 0 and 1. The speed slider fraction is "
       << static_cast<int>(speed_slider_fraction);
    URCL_LOG_ERROR(ss.str().c_str());
    return false;
  }

  static const std::string key = "speed_slider_fraction";
  static const std::string mask_key = "speed_slider_mask";
  std::lock_guard<std::mutex> guard(store_mutex_);
  if (!running_)
  {
    return false;
  }
  uint32_t mask = 1;
  bool success = true;
  success = current_store_buffer_->setData(mask_key, mask);
  success = success && current_store_buffer_->setData(key, speed_slider_fraction);
  if (success)
  {
    markStorageToBeSent();
  }

  return success;
}

bool RTDEWriter::sendStandardDigitalOutput(uint8_t output_pin, bool value)
{
  static const std::string key_mask = "standard_digital_output_mask";
  static const std::string key_output = "standard_digital_output";
  std::lock_guard<std::mutex> guard(store_mutex_);
  if (control_box_type_ == ControlBoxType::CB7)
  {
    URCL_LOG_ERROR("Standard digital output is not available with control-box type %s. Use configurable digital output "
                   "instead.",
                   controlBoxTypeString(control_box_type_).c_str());
    return false;
  }

  if (output_pin > 7)
  {
    std::stringstream ss;
    ss << "Standard digital output pins goes from 0 to 7. The output pin to change is " << static_cast<int>(output_pin);
    URCL_LOG_ERROR(ss.str().c_str());
    return false;
  }

  if (!running_)
  {
    return false;
  }
  uint8_t mask = pinToMask(output_pin);
  bool success = true;
  uint8_t digital_output;
  if (value)
  {
    digital_output = 255;
  }
  else
  {
    digital_output = 0;
  }
  success = current_store_buffer_->setData(key_mask, mask);
  success = success && current_store_buffer_->setData(key_output, digital_output);
  if (success)
  {
    markStorageToBeSent();
  }

  return success;
}

bool RTDEWriter::sendConfigurableDigitalOutput(uint8_t output_pin, bool value)
{
  static const std::string key_mask = "configurable_digital_output_mask";
  static const std::string key_output = "configurable_digital_output";
  std::lock_guard<std::mutex> guard(store_mutex_);
  if (!running_)
  {
    return false;
  }

  const std::optional<DataType> type = current_store_buffer_->getDataType(key_mask);
  if (!type.has_value())
  {
    URCL_LOG_ERROR("Configurable digital output mask is not available with the negotiated RTDE recipe");
    return false;
  }
  bool success = false;
  if (type == DataType::UINT8 && output_pin <= 7)
  {
    const uint8_t mask = pinToMask(output_pin);
    success = current_store_buffer_->setData(key_mask, mask);
    success = success && current_store_buffer_->setData(key_output, value ? mask : uint8_t{ 0 });
  }
  else if (type == DataType::UINT32 && output_pin <= 15)
  {
    const uint32_t mask = uint32_t{ 1 } << output_pin;
    success = current_store_buffer_->setData(key_mask, mask);
    success = success && current_store_buffer_->setData(key_output, value ? mask : uint32_t{ 0 });
  }
  else
  {
    std::stringstream ss;
    ss << "Configurable digital output pin " << static_cast<int>(output_pin)
       << " is not available with the negotiated RTDE recipe";
    URCL_LOG_ERROR("%s", ss.str().c_str());
    return false;
  }
  if (success)
  {
    markStorageToBeSent();
  }

  return success;
}

bool RTDEWriter::sendToolDigitalOutput(uint8_t output_pin, bool value)
{
  static const std::string key_mask = "tool_digital_output_mask";
  static const std::string key_output = "tool_digital_output";
  std::lock_guard<std::mutex> guard(store_mutex_);
  if (!running_)
  {
    return false;
  }
  const uint8_t maximum_pin = tool_flange_type_ == ToolFlangeType::V2 ? 5 : 1;
  if (output_pin > maximum_pin)
  {
    std::stringstream ss;
    ss << "Tool digital output pins go from 0 to " << static_cast<int>(maximum_pin) << " with tool-flange type "
       << toolFlangeTypeString(tool_flange_type_) << ". The output pin to change is " << static_cast<int>(output_pin);
    URCL_LOG_ERROR("%s", ss.str().c_str());
    return false;
  }
  uint8_t mask = pinToMask(output_pin);
  bool success = true;
  uint8_t digital_output;
  if (value)
  {
    digital_output = 255;
  }
  else
  {
    digital_output = 0;
  }
  success = current_store_buffer_->setData(key_mask, mask);
  success = success && current_store_buffer_->setData(key_output, digital_output);
  if (success)
  {
    markStorageToBeSent();
  }

  return success;
}

bool RTDEWriter::sendStandardAnalogOutput(uint8_t output_pin, double value, const AnalogOutputType type)
{
  if (output_pin > 1)
  {
    std::stringstream ss;
    ss << "Standard analog output goes from 0 to 1. The output pin to change is " << static_cast<int>(output_pin);
    URCL_LOG_ERROR(ss.str().c_str());
    return false;
  }
  if (value > 1.0 || value < 0.0)
  {
    std::stringstream ss;
    ss << "Analog output value should be between 0 and 1. The value is " << static_cast<double>(value);
    URCL_LOG_ERROR(ss.str().c_str());
    return false;
  }

  std::lock_guard<std::mutex> guard(store_mutex_);
  if (!running_)
  {
    return false;
  }
  uint8_t mask = pinToMask(output_pin);

  bool success = true;
  static const std::string key_mask = "standard_analog_output_mask";
  success = current_store_buffer_->setData(key_mask, mask);
  if (type != AnalogOutputType::SET_ON_TEACH_PENDANT)
  {
    static const std::string key_type = "standard_analog_output_type";
    uint8_t output_type = static_cast<uint8_t>(toUnderlying(type) << output_pin);
    success = success && current_store_buffer_->setData(key_type, output_type);
  }
  static const std::string key_output_0 = "standard_analog_output_0";
  success = success && current_store_buffer_->setData(key_output_0, value);
  static const std::string key_output_1 = "standard_analog_output_1";
  success = success && current_store_buffer_->setData(key_output_1, value);
  if (success)
  {
    markStorageToBeSent();
  }

  return success;
}

uint8_t RTDEWriter::pinToMask(uint8_t pin)
{
  if (pin > 7)
  {
    return 0;
  }

  return 1 << pin;
}

bool RTDEWriter::sendInputBitRegister(uint32_t register_id, bool value)
{
  if (register_id < 64 || register_id > 127)
  {
    std::stringstream ss;
    ss << "Input bit register goes from 64 to 127. The register id to change is " << static_cast<int>(register_id);
    URCL_LOG_ERROR(ss.str().c_str());
    return false;
  }

  std::lock_guard<std::mutex> guard(store_mutex_);
  if (!running_)
  {
    return false;
  }
  bool success = current_store_buffer_->setData(PREALLOCATED_INPUT_BIT_REGISTER_KEYS[register_id], value);
  if (success)
  {
    markStorageToBeSent();
  }

  return success;
}

bool RTDEWriter::sendInputIntRegister(uint32_t register_id, int32_t value)
{
  if (register_id < 24 || register_id > 47)
  {
    std::stringstream ss;
    ss << "Input int register goes from 24 to 47. The register id to change is " << static_cast<int>(register_id);
    URCL_LOG_ERROR(ss.str().c_str());
    return false;
  }

  std::lock_guard<std::mutex> guard(store_mutex_);
  if (!running_)
  {
    return false;
  }
  bool success = current_store_buffer_->setData(PREALLOCATED_INPUT_INT_REGISTER_KEYS[register_id], value);
  if (success)
  {
    markStorageToBeSent();
  }

  return success;
}

bool RTDEWriter::sendInputDoubleRegister(uint32_t register_id, double value)
{
  if (register_id < 24 || register_id > 47)
  {
    std::stringstream ss;
    ss << "Input double register goes from 24 to 47. The register id to change is " << static_cast<int>(register_id);
    URCL_LOG_ERROR(ss.str().c_str());
    return false;
  }

  std::lock_guard<std::mutex> guard(store_mutex_);
  if (!running_)
  {
    return false;
  }
  bool success = current_store_buffer_->setData(PREALLOCATED_INPUT_DOUBLE_REGISTER_KEYS[register_id], value);
  if (success)
  {
    markStorageToBeSent();
  }

  return success;
}

bool RTDEWriter::sendExternalForceTorque(const vector6d_t& external_force_torque)
{
  static const std::string key = "external_force_torque";
  std::lock_guard<std::mutex> guard(store_mutex_);
  if (!running_)
  {
    return false;
  }
  bool success = current_store_buffer_->setData(key, external_force_torque);
  if (success)
  {
    markStorageToBeSent();
  }
  return success;
}

void RTDEWriter::resetMasks(const std::shared_ptr<DataPackage>& buffer)
{
  for (const auto& mask_name : used_masks_)
  {
    buffer->resetData(mask_name);
  }
}

void RTDEWriter::markStorageToBeSent()
{
  new_data_available_ = true;
  data_available_cv_.notify_one();
}

}  // namespace rtde_interface
}  // namespace urcl
