//    Copyright 2026 Les Fermes Debout
//
//    Licensed under the Apache License, Version 2.0 (the "License");
//    you may not use this file except in compliance with the License.
//    You may obtain a copy of the License at
//
//        http://www.apache.org/licenses/LICENSE-2.0
//
//    Unless required by applicable law or agreed to in writing, software
//    distributed under the License is distributed on an "AS IS" BASIS,
//    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//    See the License for the specific language governing permissions and
//    limitations under the License.

#include "canopen_proxy_driver/io_channels.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace ros2_canopen
{
namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

IoType parse_type(const std::string & name)
{
  static const std::map<std::string, IoType> types{
    {"u8", IoType::U8},   {"u16", IoType::U16}, {"u32", IoType::U32}, {"i8", IoType::I8},
    {"i16", IoType::I16}, {"i32", IoType::I32}, {"u64", IoType::U64}};
  const auto it = types.find(name);
  if (it == types.end()) throw std::runtime_error("type must be u8|u16|u32|u64|i8|i16|i32");
  return it->second;
}

std::pair<double, double> range(IoType type)
{
  switch (type)
  {
    case IoType::U8:
      return {0, std::numeric_limits<uint8_t>::max()};
    case IoType::U16:
      return {0, std::numeric_limits<uint16_t>::max()};
    case IoType::U32:
      return {0, std::numeric_limits<uint32_t>::max()};
    case IoType::I8:
      return {std::numeric_limits<int8_t>::min(), std::numeric_limits<int8_t>::max()};
    case IoType::I16:
      return {std::numeric_limits<int16_t>::min(), std::numeric_limits<int16_t>::max()};
    default:
      return {std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max()};
  }
}
}  // namespace

IoChannels::IoChannels(std::shared_ptr<LelyDriverBridge> driver, const YAML::Node & channels)
: driver_(std::move(driver))
{
  for (const auto & entry : channels)
  {
    IoChannelConfig c;
    c.name = entry.first.as<std::string>();
    const auto & p = entry.second;
    try
    {
      c.index = p["index"].as<uint16_t>();
      c.sub_index = static_cast<uint8_t>(p["sub_index"] ? p["sub_index"].as<uint16_t>() : 0);
      c.bit = p["bit"] ? p["bit"].as<int>() : -1;
      c.type = parse_type(p["type"] ? p["type"].as<std::string>() : std::string("u8"));
      c.scale = p["scale"] ? p["scale"].as<double>() : 1.0;
      c.offset = p["offset"] ? p["offset"].as<double>() : 0.0;
      c.shift = p["shift"] ? p["shift"].as<int>() : 0;
      if (c.shift != 0 && (c.type != IoType::U64 || c.shift != 32))
      {
        throw std::runtime_error("shift is 0 or 32, on a u64 only");
      }
      if (!(c.scale != 0.0) || c.bit < -1 || c.bit > 31)
      {
        throw std::runtime_error("scale must be non-zero and bit within 0..31");
      }
      const bool from_device = driver_->is_pdo_mapped(c.index, c.sub_index, true);
      c.output = driver_->is_pdo_mapped(c.index, c.sub_index, false);
      if (from_device == c.output)
      {
        throw std::runtime_error("the object must be in exactly one PDO of the device");
      }
      if (c.output && c.type == IoType::U64)
      {
        throw std::runtime_error("a u64 object is an input");
      }
      if (c.output)
      {
        if (!p["fallback"])
          throw std::runtime_error("an output needs a fallback (a value or hold)");
        c.hold = p["fallback"].as<std::string>() == "hold";
        if (!c.hold) c.fallback = p["fallback"].as<double>();
      }
    }
    catch (const std::exception & e)
    {
      throw std::runtime_error("channel " + c.name + ": " + e.what());
    }
    if (c.output)
    {
      output_of_[c.name] = outputs_.size();
      const auto it = std::find_if(
        objects_.begin(), objects_.end(),
        [&c](const Object & o) { return o.index == c.index && o.sub_index == c.sub_index; });
      object_of_.push_back(static_cast<size_t>(it - objects_.begin()));
      if (it == objects_.end()) objects_.push_back({c.index, c.sub_index, c.type, 0});
      outputs_.push_back(c);
    }
    else
    {
      input_of_[c.name] = inputs_.size();
      inputs_.push_back(c);
    }
  }
  commands_.assign(outputs_.size(), kNaN);
  values_.assign(inputs_.size(), kNaN);
  step_commands_ = commands_;
  step_values_ = values_;
}

void IoChannels::step()
{
  const bool present = driver_->is_present();
  const bool armed = driver_->is_armed();
  // Into members sized once: the copies never allocate on the CANopen thread.
  auto & values = step_values_;
  auto & commands = step_commands_;
  for (size_t k = 0; k < inputs_.size(); ++k) values[k] = present ? read(inputs_[k]) : kNaN;
  {
    std::scoped_lock lock(mutex_);
    values_ = values;
    commands = commands_;
  }
  // Composed and sent every SYNC, disarmed too: a device back from a loss gets
  // its fallbacks, never the commands of before.
  for (size_t k = 0; k < outputs_.size(); ++k)
  {
    const auto & c = outputs_[k];
    const bool commanded = armed && std::isfinite(commands[k]);
    if (!commanded && c.hold) continue;
    const double value = commanded ? commands[k] : c.fallback;
    auto & o = objects_[object_of_[k]];
    if (c.bit >= 0)
    {
      const int64_t mask = int64_t{1} << c.bit;
      o.raw = value > 0.5 ? (o.raw | mask) : (o.raw & ~mask);
    }
    else
    {
      const auto [low, high] = range(c.type);
      o.raw = static_cast<int64_t>(std::clamp(std::round((value - c.offset) / c.scale), low, high));
    }
  }
  for (const auto & o : objects_) write(o);
}

double IoChannels::read(const IoChannelConfig & c) const
{
  int64_t raw = 0;
  switch (c.type)
  {
    case IoType::U8:
      raw = driver_->universal_get_value<uint8_t>(c.index, c.sub_index);
      break;
    case IoType::U16:
      raw = driver_->universal_get_value<uint16_t>(c.index, c.sub_index);
      break;
    case IoType::U32:
      raw = driver_->universal_get_value<uint32_t>(c.index, c.sub_index);
      break;
    case IoType::I8:
      raw = driver_->universal_get_value<int8_t>(c.index, c.sub_index);
      break;
    case IoType::I16:
      raw = driver_->universal_get_value<int16_t>(c.index, c.sub_index);
      break;
    case IoType::U64:
      raw = static_cast<int64_t>(
        (driver_->universal_get_value<uint64_t>(c.index, c.sub_index) >> c.shift) & 0xFFFFFFFFu);
      break;
    default:
      raw = driver_->universal_get_value<int32_t>(c.index, c.sub_index);
  }
  if (c.bit >= 0) return static_cast<double>((raw >> c.bit) & 1);
  return static_cast<double>(raw) * c.scale + c.offset;
}

void IoChannels::write(const Object & o)
{
  switch (o.type)
  {
    case IoType::U8:
      driver_->universal_set_value<uint8_t>(o.index, o.sub_index, static_cast<uint8_t>(o.raw));
      break;
    case IoType::U16:
      driver_->universal_set_value<uint16_t>(o.index, o.sub_index, static_cast<uint16_t>(o.raw));
      break;
    case IoType::U32:
      driver_->universal_set_value<uint32_t>(o.index, o.sub_index, static_cast<uint32_t>(o.raw));
      break;
    case IoType::I8:
      driver_->universal_set_value<int8_t>(o.index, o.sub_index, static_cast<int8_t>(o.raw));
      break;
    case IoType::I16:
      driver_->universal_set_value<int16_t>(o.index, o.sub_index, static_cast<int16_t>(o.raw));
      break;
    default:
      driver_->universal_set_value<int32_t>(o.index, o.sub_index, static_cast<int32_t>(o.raw));
  }
}

bool IoChannels::set_output(const std::string & name, double value)
{
  const auto it = output_of_.find(name);
  if (it == output_of_.end()) return false;
  std::scoped_lock lock(mutex_);
  commands_[it->second] = value;
  return true;
}

double IoChannels::input(const std::string & name) const
{
  const auto it = input_of_.find(name);
  if (it == input_of_.end()) return kNaN;
  std::scoped_lock lock(mutex_);
  return values_[it->second];
}

bool IoChannels::has_input(const std::string & name) const { return input_of_.count(name) > 0; }

bool IoChannels::has_output(const std::string & name) const { return output_of_.count(name) > 0; }

}  // namespace ros2_canopen
