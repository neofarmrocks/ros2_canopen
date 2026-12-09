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

#ifndef CANOPEN_PROXY_DRIVER__IO_CHANNELS_HPP_
#define CANOPEN_PROXY_DRIVER__IO_CHANNELS_HPP_

#include <yaml-cpp/yaml.h>

#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "canopen_base_driver/lely_driver_bridge.hpp"

namespace ros2_canopen
{

enum class IoType : uint8_t
{
  U8,
  U16,
  U32,
  I8,
  I16,
  I32,
  U64  ///< input only, read 32 bits at a time (shift)
};

/// One named channel over a PDO-mapped object: an input when the device
/// transmits the object, an output when it receives it.
struct IoChannelConfig
{
  std::string name;
  uint16_t index{0};
  uint8_t sub_index{0};
  IoType type{IoType::U8};
  /// One bit of the object, read and written as 0 or 1; -1 for the whole
  /// object, then value = raw * scale + offset.
  int bit{-1};
  double scale{1.0};
  double offset{0.0};
  /// u64 only: the bit the 32 bits read start at, 0 or 32 (a double holds 53).
  int shift{0};
  bool output{false};
  /// Output only: hold keeps the last value written, otherwise fallback is
  /// written while the device is disarmed or the channel uncommanded (NaN).
  bool hold{false};
  double fallback{0.0};
};

/// Named io channels of one node (CiA 401 or any other profile), stepped once
/// per SYNC on the CANopen thread: inputs read from the PDOs the device sends,
/// outputs composed into the PDOs it receives. An output follows its command
/// only while the device is armed: a device back from a loss gets its
/// fallbacks, never the commands of before, until it is re-armed. An input
/// reads NaN while the device is absent.
///
/// Config (the node's `channels` map in bus.yml):
///   <name>: {index: 0x6200, sub_index: 1, type: u8, bit: 0, fallback: 0}
///   <name>: {index: 0x6411, sub_index: 1, type: i16, scale: 0.5, fallback: hold}
///   <name>: {index: 0x2180, type: u64, shift: 32}   # the upper half of an input
/// An output needs a fallback (a value, or hold).
class IoChannels
{
public:
  /// \throws std::runtime_error on a bad entry or an object in no PDO
  IoChannels(std::shared_ptr<LelyDriverBridge> driver, const YAML::Node & channels);

  /// One SYNC: inputs in, outputs out. CANopen thread only.
  void step();

  /// Control thread. NaN: no command, the fallback applies. False if no such output.
  bool set_output(const std::string & name, double value);
  /// Control thread. NaN while absent, or for no such input.
  double input(const std::string & name) const;
  bool has_input(const std::string & name) const;
  bool has_output(const std::string & name) const;
  bool has_outputs() const { return !outputs_.empty(); }

private:
  /// An object the outputs write, and the value last composed for it.
  struct Object
  {
    uint16_t index;
    uint8_t sub_index;
    IoType type;
    int64_t raw{0};
  };

  double read(const IoChannelConfig & c) const;
  void write(const Object & o);

  std::shared_ptr<LelyDriverBridge> driver_;
  std::vector<IoChannelConfig> inputs_;
  std::vector<IoChannelConfig> outputs_;
  std::map<std::string, size_t> input_of_;
  std::map<std::string, size_t> output_of_;
  std::vector<Object> objects_;        ///< CANopen thread only
  std::vector<size_t> object_of_;      ///< per output, its object in objects_
  std::vector<double> step_commands_;  ///< CANopen thread copies
  std::vector<double> step_values_;

  mutable std::mutex mutex_;  ///< guards commands_ and values_
  std::vector<double> commands_;
  std::vector<double> values_;
};

}  // namespace ros2_canopen

#endif  // CANOPEN_PROXY_DRIVER__IO_CHANNELS_HPP_
