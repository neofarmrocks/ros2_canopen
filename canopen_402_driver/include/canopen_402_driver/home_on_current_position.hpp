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

#ifndef CANOPEN_402_DRIVER__HOME_ON_CURRENT_POSITION_HPP_
#define CANOPEN_402_DRIVER__HOME_ON_CURRENT_POSITION_HPP_

#include <cstdint>

#include "canopen_402_driver/cia402_axis.hpp"

namespace ros2_canopen::cia402
{

/// Outcome of the last homing request; kept until the next request.
enum class HomingResult : uint8_t
{
  Idle = 0,  ///< no request yet
  Running = 1,
  Attained = 2,  ///< statusword bit 12
  Error = 3,     ///< bit 13, an SDO write failed, or the drive left Operation Enabled
  Timeout = 4,   ///< the SDO writes, the mode switch or the homing ran over budget
  Refused = 5,   ///< requested while not Operation Enabled
};

/// What one step sees, sampled once per SYNC.
struct HomingInput
{
  uint16_t statusword{0};       ///< 0x6041
  int8_t mode_display{0};       ///< 0x6061
  uint32_t request_count{0};    ///< bumped once per homing request
  bool objects_written{false};  ///< the SDO writes confirmed (cleared by the bus on submit)
  bool objects_failed{false};   ///< an SDO write failed (cleared by the bus on submit)
};

/// What the bus sends for this step.
struct HomingOutput
{
  bool active{false};         ///< the bus sends mode and bit 4 from here
  int8_t mode{0};             ///< 0x6060 while active
  bool start_bit{false};      ///< controlword bit 4
  bool write_objects{false};  ///< submit the 0x607C / 0x6098 writes now (one step)
  bool write_save{false};     ///< submit the 0x1010:3 "save" write now (one step)
  HomingResult result{HomingResult::Idle};
  uint32_t done_count{0};  ///< finished requests, refused ones included
};

/// Home on the current position (method 35 or 37), stepped once per SYNC.
///
/// Phases: Idle -> Write -> ToHoming -> Started -> Release [-> Save] -> Idle. The
/// home offset and method go out by SDO first, then mode 6, then a rising
/// edge on bit 4. Every exit passes through Release, which drops bit 4 and
/// asks for return_mode, so the drive never stays in mode 6 or with bit 4
/// set. Budgets are SYNC cycles counted from a phase's first step: a phase
/// runs for its budget and times out on the next step. A request while not
/// Idle is consumed and ignored. Never waits, never allocates.
/// With save_cycles > 0, an attained homing then stores the drive's parameters
/// (0x1010:3, Save, outside mode 6) and reads Running until that write is
/// confirmed: Attained only once the zero survives a power cycle.
/// A bit 12 left from an earlier homing reads as Attained if the edge lands a
/// SYNC late; accepted for ROS 1 parity, the caller checks the position.
class HomeOnCurrentPosition
{
public:
  /// \param mode_switch_cycles budget for the SDO writes, the switch to mode 6 and the return
  /// \param homing_cycles budget from the rising edge to bit 12 or 13
  /// \param return_mode 0x6060 after homing (1, profile position)
  /// \param save_cycles budget for the 0x1010 write after an attained homing; 0 = no save
  HomeOnCurrentPosition(
    uint32_t mode_switch_cycles, uint32_t homing_cycles, int8_t return_mode,
    uint32_t save_cycles = 0);

  HomingOutput step(const HomingInput & in);

  /// True when no homing runs: the next request would start one.
  bool idle() const { return phase_ == Phase::Idle; }

  /// The mode a later homing hands the drive back in; while idle only.
  void set_return_mode(int8_t mode) { return_mode_ = mode; }

private:
  enum class Phase : uint8_t
  {
    Idle,
    Write,
    ToHoming,
    Started,
    Release,
    Save
  };

  void enter(Phase phase);
  void finish(HomingResult result);
  void end(HomingResult result);  ///< back to Idle with result; done_count++

  uint32_t mode_switch_cycles_;
  uint32_t homing_cycles_;
  int8_t return_mode_;
  uint32_t save_cycles_;
  bool save_pending_{false};  ///< attained, the save follows Release
  Phase phase_{Phase::Idle};
  uint32_t cycles_{0};
  uint32_t last_request_count_{0};
  HomingResult result_{HomingResult::Idle};
  uint32_t done_count_{0};
};

/// The home requests of a device, from DeviceCommand::home_count: which reach
/// HomeOnCurrentPosition and which the bus refuses before it. Every request is
/// answered: several edges between two SYNCs start at most one homing and the
/// others count as refused, so the done count stays one for one with home_count.
class HomeRequests
{
public:
  /// \param base the home_count when the bus opened: one left by an earlier
  ///   session is not a request
  explicit HomeRequests(uint32_t base = 0) : base_(base), last_count_(base) {}

  /// \param blocked the bus refuses a homing now (not allowed, grouped, disarmed,
  ///   a controller commands the axis)
  /// \param running a homing still runs: a new request is refused too
  /// \return requests forwarded so far, for HomingInput::request_count
  uint32_t step(uint32_t home_count, bool blocked, bool running);

  /// The last request was refused by the bus. A duplicate during a homing counts
  /// as refused but does not read so: the result shown stays the running homing's.
  bool refused() const { return refused_; }

  /// DeviceStatus::homing_done_count. \param homing_done HomingOutput::done_count
  uint32_t done_count(uint32_t homing_done) const { return base_ + refused_count_ + homing_done; }

private:
  uint32_t base_;
  uint32_t last_count_;
  uint32_t forwarded_{0};
  uint32_t refused_count_{0};
  bool refused_{false};
};

}  // namespace ros2_canopen::cia402

#endif  // CANOPEN_402_DRIVER__HOME_ON_CURRENT_POSITION_HPP_
