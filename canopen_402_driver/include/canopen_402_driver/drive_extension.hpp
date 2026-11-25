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

#ifndef CANOPEN_402_DRIVER__DRIVE_EXTENSION_HPP_
#define CANOPEN_402_DRIVER__DRIVE_EXTENSION_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <string>
#include <vector>

namespace ros2_canopen
{

/// State and command channels one extension may serve, each.
inline constexpr size_t kExtensionChannels = 2;
/// Controlword bits an extension may set: mode-specific 4-6 and 9, manufacturer
/// 11-15. Never the power state bits (0-3), fault reset (7) or halt (8).
inline constexpr uint16_t kExtensionModeBits = 0xFA70;

/// The drive as an extension sees it at one SYNC.
struct DriveView
{
  bool present{false};
  bool armed{false};
  bool enable{false};  ///< wanted, after the motor's own gates (STO)
  uint16_t statusword{0};
  /// Its command channels, in commands() order; NaN when uncommanded.
  std::array<double, kExtensionChannels> commands{
    std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN()};
  /// Their rising edges (through 0.5), counted as they are commanded: a request
  /// is a count that changed, which a missed SYNC delays and never loses. The
  /// first count seen is a baseline, not a request.
  std::array<uint32_t, kExtensionChannels> command_rises{};
};

/// What an extension changes of one SYNC.
struct DriveOverride
{
  /// Controlword bits sent in Operation Enabled, within kExtensionModeBits.
  uint16_t mode_bits{0};
  /// Its state channels, in states() order.
  std::array<double, kExtensionChannels> states{};
};

enum class ExtensionLogLevel : uint8_t
{
  Info,
  Warn,
  Error
};

/// Behaviour of one drive model beyond CiA 402, run in a manufacturer mode
/// (0x6060 < 0) by a synced motor: loaded with pluginlib from the node's
/// `extension: {plugin, params}`. Stepped once per SYNC on the CANopen thread,
/// after the mode switch and the command watch, before the axis; never blocks.
class DriveExtension
{
public:
  using Log = std::function<void(ExtensionLogLevel, const std::string &)>;

  DriveExtension() = default;
  DriveExtension(const DriveExtension &) = delete;
  DriveExtension & operator=(const DriveExtension &) = delete;
  DriveExtension(DriveExtension &&) = delete;
  DriveExtension & operator=(DriveExtension &&) = delete;
  virtual ~DriveExtension() = default;

  /// Once, before the first step. params as written in the bus description.
  /// \throws std::invalid_argument on a bad parameter
  virtual void configure(
    double sync_period, const std::map<std::string, std::string> & params, Log log) = 0;
  /// Joint interfaces it serves, at most kExtensionChannels each.
  virtual std::vector<std::string> states() const { return {}; }
  virtual std::vector<std::string> commands() const { return {}; }
  /// The 0x6060 value of the manufacturer mode it runs the drive in (< 0).
  virtual int8_t mode() const = 0;
  virtual void step(const DriveView & in, DriveOverride & out) = 0;
};

}  // namespace ros2_canopen

#endif  // CANOPEN_402_DRIVER__DRIVE_EXTENSION_HPP_
