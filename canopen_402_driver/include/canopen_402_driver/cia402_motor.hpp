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

#ifndef CANOPEN_402_DRIVER__CIA402_MOTOR_HPP_
#define CANOPEN_402_DRIVER__CIA402_MOTOR_HPP_

#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "canopen_402_driver/base.hpp"
#include "canopen_base_driver/diagnostic_collector.hpp"

namespace ros2_canopen
{

/// What NodeCanopen402Driver needs from the motor of one channel. Motor402
/// polls the drive from a timer; SyncedMotor402 steps it on every SYNC
/// (cia402_engine: synced).
class Cia402Motor : public MotorBase
{
public:
  virtual ~Cia402Motor() = default;

  /// Timer-driven exchange with the drive; a synced motor does nothing here.
  virtual void handleRead() = 0;
  virtual void handleWrite() = 0;
  virtual void handleDiag() = 0;

  /// The device link is armed (present, and re-armed after a loss).
  virtual void setArmed(bool armed) = 0;

  virtual bool handleInit() = 0;
  virtual bool handleHalt() = 0;
  virtual bool handleRecover() = 0;
  virtual bool handleEnable() = 0;
  virtual bool handleDisable() = 0;

  /// Home on the current position so that it then reads offset (device units),
  /// and wait for the outcome. Unsupported by default.
  virtual bool handleHome(double /*offset*/) { return false; }
  /// Outcome of the last homing request (cia402::HomingResult), 0 before any.
  virtual uint8_t homingResult() const { return 0; }

  /// Ask for a mode without waiting for it (cia402_engine synced). Unsupported
  /// by default: enterModeAndWait blocks.
  virtual bool requestMode(uint16_t /*mode*/) { return false; }

  /// The last statusword (0x6041) sampled; 0 when unsupported.
  virtual uint16_t statusword() const { return 0; }

  /// The fault codes read by SDO since the drive entered Fault, 0 while unread:
  /// 0x603F, and the manufacturer object (fault_code_object). None by default.
  struct FaultCodes
  {
    uint32_t cia{0};
    uint32_t manufacturer{0};
  };
  virtual FaultCodes faultCodes() const { return {}; }

  /// Joint interfaces beyond the CiA 402 ones, by name: the drive objects it
  /// serves (sto, torque_limit) and its extension's. None by default.
  virtual std::vector<std::string> stateChannels() const { return {}; }
  virtual std::vector<std::string> commandChannels() const { return {}; }
  /// NaN for a state it does not serve.
  virtual double channelState(const std::string & /*name*/) const
  {
    return std::numeric_limits<double>::quiet_NaN();
  }
  /// False for a command it does not serve. NaN: uncommanded.
  virtual bool setChannelCommand(const std::string & /*name*/, double /*value*/) { return false; }

  /// Device units.
  virtual double get_position() const = 0;
  virtual double get_speed() const = 0;
  virtual double get_effort() const = 0;

  virtual void set_diagnostic_status_msgs(
    std::shared_ptr<DiagnosticsCollector> status, bool enable) = 0;
};

}  // namespace ros2_canopen

#endif  // CANOPEN_402_DRIVER__CIA402_MOTOR_HPP_
