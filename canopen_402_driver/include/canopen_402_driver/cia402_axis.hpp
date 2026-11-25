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

#ifndef CANOPEN_402_DRIVER__CIA402_AXIS_HPP_
#define CANOPEN_402_DRIVER__CIA402_AXIS_HPP_

#include <cstddef>
#include <cstdint>

namespace ros2_canopen::cia402
{

/// CiA 402 power states, decoded from the statusword (0x6041).
enum class Cia402State : uint8_t
{
  NotReadyToSwitchOn = 0,
  SwitchOnDisabled = 1,
  ReadyToSwitchOn = 2,
  SwitchedOn = 3,
  OperationEnabled = 4,
  QuickStopActive = 5,
  FaultReactionActive = 6,
  Fault = 7,
  Unknown = 8,
};

/// Operation mode of a device.
enum class Cia402Mode : uint8_t
{
  Position,        ///< profile position (0x6060 = 1)
  Velocity,        ///< profile velocity (0x6060 = 3)
  Torque,          ///< profile torque (0x6060 = 4)
  CyclicPosition,  ///< cyclic synchronous position (0x6060 = 8)
  CyclicVelocity,  ///< cyclic synchronous velocity (0x6060 = 9)
  CyclicTorque,    ///< cyclic synchronous torque (0x6060 = 10)
  /// Interpolated position (0x6060 = 7): streamed like csp, into the interpolation
  /// data record (0x60C1:1), with controlword bit 4 (enable interpolation).
  InterpolatedPosition,
  /// A manufacturer mode (0x6060 < 0) run by a DriveExtension: the mode byte and
  /// the mode-specific controlword bits come from the extension, the command is
  /// ignored and the drive guards its own following error.
  Manufacturer,
};

/// The modes of operation (0x6060) value of a mode.
int8_t mode_byte(Cia402Mode mode);

/// The mode commands a velocity (0x60FF): profile or cyclic synchronous velocity.
constexpr bool velocity_mode(Cia402Mode mode)
{
  return mode == Cia402Mode::Velocity || mode == Cia402Mode::CyclicVelocity;
}

/// The bus streams a position every SYNC and the drive does not ramp: csp or ip.
constexpr bool streamed_position_mode(Cia402Mode mode)
{
  return mode == Cia402Mode::CyclicPosition || mode == Cia402Mode::InterpolatedPosition;
}

/// The mode commands a torque (0x6071): profile or cyclic synchronous torque.
constexpr bool torque_mode(Cia402Mode mode)
{
  return mode == Cia402Mode::Torque || mode == Cia402Mode::CyclicTorque;
}

/// Decode the power state; mode-specific and manufacturer bits are ignored.
Cia402State decode_statusword(uint16_t sw);

/// What one step sees, sampled once per SYNC.
struct Cia402Input
{
  uint16_t statusword{0};
  int8_t mode_display{0};  ///< 0x6061; only read after a set_mode
  int32_t actual_position{0};
  bool armed{false};   ///< present and armed (DeviceLink)
  bool enable{false};  ///< Operation Enabled is wanted
  /// With enable false: quick stop (ramp) before the power goes, for stop_cycles
  /// at most. Set when the bus is being deactivated or closed.
  bool quick_stop{false};
  uint32_t fault_reset_count{0};  ///< bumped once per fault-reset request
  bool has_target{false};  ///< the command is finite (NaN: hold, or 0 in velocity and torque)
  int32_t target_position{0};
  int32_t target_velocity{0};  ///< velocity modes, counts per second
  int16_t target_torque{0};    ///< torque modes, per mille of the rated torque (0x6076)
  bool homing{false};          ///< the bus is homing the drive: hold, no set-point
  bool external_stop{false};   ///< a coupled group stopped: quick stop, reads as fault
  uint16_t mode_bits{0};       ///< Manufacturer: mode-specific controlword bits
};

/// What the bus writes to the drive for this step, plus derived status.
struct Cia402Output
{
  uint16_t controlword{0};
  int8_t mode{1};  ///< 0x6060
  int32_t target_position{0};
  int32_t target_velocity{0};  ///< 0x60FF, velocity modes; 0 outside Operation Enabled
  int16_t target_torque{0};    ///< 0x6071, torque modes; 0 outside Operation Enabled
  Cia402State state{Cia402State::Unknown};
  bool enabled{false};
  bool fault{false};
  bool transition_timeout{false};
  bool target_reached{false};
  bool step_limited{false};  ///< CSP/CSV: this step's target change was capped by max_step
  /// PP/CSP: the drive raised statusword bit 13 (0x6065/0x6066 window) while
  /// operating; latched, quick stop, also reported as fault, until a fault reset.
  bool following_error{false};
  /// CSP or IP with max_step: entered Operation Enabled with a finite command more than
  /// one step from the actual position; the axis holds until the command comes back.
  bool holding_far_command{false};
  /// A fault reset was sent and the drive is still in Fault after
  /// enable_timeout_cycles: it refuses to acknowledge (seen on an ACU leader whose
  /// system bus slave fault latched until a power cycle). Cleared when the drive
  /// leaves Fault or on the next reset request.
  bool reset_refused{false};
  /// A set_mode the drive does not display yet (0x6061): the axis holds, no
  /// set-point, velocity and torque 0.
  bool switching_mode{false};
};

/// CSP target per SYNC from the control thread's commands. The controller
/// manager and the SYNC are not phase-locked: a SYNC can find no new command,
/// and the next one then carries two steps, a stop-and-jump the drive follows
/// (~5 mm at 0.5 m/s on an ACU bench). A SYNC without a
/// new command repeats the last step once; more hold that point. The next
/// command is then one step away, and Cia402Axis's max_step caps any jump.
class CspCommandStream
{
public:
  /// \param write_count bumped by every control-thread write that reached the bus
  int32_t target(bool has_target, int32_t target_position, uint32_t write_count);

private:
  bool have_{false};
  uint32_t last_write_count_{0};
  int32_t last_target_{0};
  int32_t step_{0};
};

/// Stops a drive whose effort exceeds a limit (ROS 1 torque_against_limit, checked
/// there every 0.1 s): contact, an end stop, a jammed tool. Stepped once per SYNC.
class TorqueGuard
{
public:
  /// \param trip_cycles SYNCs in a row the effort must exceed the limit; 0 or 1: one
  explicit TorqueGuard(uint32_t trip_cycles) : trip_cycles_(trip_cycles > 0 ? trip_cycles : 1) {}

  /// \param operating the drive is in Operation Enabled: only then is it watched
  /// \param limit largest |effort| allowed; NaN: no limit
  /// \param fault_reset_count as Cia402Input: a new request clears the trip
  /// \return tripped: latched until a fault reset, for Cia402Input::external_stop
  bool step(bool operating, double effort, double limit, uint32_t fault_reset_count);

private:
  uint32_t trip_cycles_;
  uint32_t over_cycles_{0};
  uint32_t last_fault_reset_count_{0};
  bool tripped_{false};
};

/// Drops a velocity or torque command the control thread stopped renewing: the
/// bus replays the last one every SYNC, so a stalled control thread would leave
/// the drive running on it while the master heartbeat goes on. Stepped once per
/// SYNC, only while the device runs such a mode.
class CommandWatch
{
public:
  /// \param stale_cycles SYNCs in a row without a new write before a command is stale
  explicit CommandWatch(uint32_t stale_cycles) : stale_cycles_(stale_cycles) {}

  /// \param write_count DeviceCommand::write_count: unchanged, no write since the last SYNC
  /// \return the command is finite and stale: to be dropped until the next write
  bool step(uint32_t write_count, bool has_target);

  /// A mode switch: the count starts again.
  void reset() { cycles_ = 0; }

private:
  uint32_t stale_cycles_;
  uint32_t cycles_{0};
  uint32_t last_write_count_{0};
};

/// Holds a mode switch back while the axis moves: the mode left first runs
/// without a command (a velocity drive ramps to 0, a position drive holds).
/// Bounded: a drive that keeps moving is switched anyway. Stepped once per SYNC.
class ModeSwitchGate
{
public:
  enum class Step : uint8_t
  {
    None,          ///< no switch wanted
    Wait,          ///< wanted, the axis still moves: no command to the mode left
    Switch,        ///< switch now
    SwitchMoving,  ///< switch now, though the axis never stopped within the budget
  };

  /// \param wait_cycles SYNCs a moving axis may hold the switch back
  explicit ModeSwitchGate(uint32_t wait_cycles) : wait_cycles_(wait_cycles) {}

  /// \param wanted another mode is asked for and may be taken now
  /// \param moving the drive is powered and its velocity reads above standstill
  Step step(bool wanted, bool moving);

private:
  uint32_t wait_cycles_;
  uint32_t cycles_{0};
};

/// CiA 402 driver for one drive in a profile (PP, PV, PT), cyclic synchronous
/// (CSP, CSV, CST) or interpolated position (IP) mode, stepped once per SYNC.
/// Homing (mode 6) is run beside it by HomeOnCurrentPosition: the axis only holds
/// while Cia402Input::homing.
///
/// The controlword is recomputed and re-sent on every SYNC, so a lost frame
/// is retried by construction. A climb to Operation Enabled that exceeds its
/// budget latches transition_timeout and stops climbing until enable drops or
/// a fault reset is requested. A fault is never reset without a request.
/// In PP and CSP (not IP, where bit 13 is reserved), statusword bit 13 (following
/// error) seen while operating latches a quick stop, for a drive that only warns
/// there and never faults (the ACU); following_error_stop false leaves it to the drive.
class Cia402Axis
{
public:
  /// \param enable_timeout_cycles SYNC cycles allowed to reach Operation Enabled
  /// \param pp_handshake use the new-setpoint (bit 4) / acknowledge (bit 12) handshake
  /// \param mode the device's mode
  /// \param max_step largest target change per step, 0 for no limit (the drive does
  ///   not ramp in the cyclic modes): CSP in counts, CSV in counts per second; the
  ///   CSV velocity starts from 0 on entering Operation Enabled and ramps to 0 on NaN
  /// \param manufacturer_mode Manufacturer only: its 0x6060 value, from the extension
  /// \param stop_cycles SYNCs a Cia402Input::quick_stop may hold the quick stop
  ///   before disable voltage; 0: disable voltage at once
  /// \param following_error_stop statusword bit 13 latches a quick stop (pp, csp)
  Cia402Axis(
    uint32_t enable_timeout_cycles, bool pp_handshake, Cia402Mode mode = Cia402Mode::Position,
    int32_t max_step = 0, int8_t manufacturer_mode = 0, uint32_t stop_cycles = 0,
    bool following_error_stop = true);

  /// Change the mode of a running axis; the power state and its latches are kept.
  /// The new mode byte is sent from the next step, and the axis holds as it does
  /// during a homing until the drive displays it: no command of the new mode
  /// reaches a drive still in the old one. The motion state starts again as on
  /// entering Operation Enabled (target on the actual position, velocity from 0).
  /// \param max_step as in the constructor, for the new mode
  void set_mode(Cia402Mode mode, int32_t max_step);

  /// A finite target held across the end of a homing is in the old frame: it
  /// counts as no target until the command changes or goes NaN.
  Cia402Output step(const Cia402Input & raw);

private:
  uint16_t profile_position(const Cia402Input & in);
  uint16_t cyclic_position(const Cia402Input & in, Cia402Output & out);
  int32_t cyclic_velocity(const Cia402Input & in, Cia402Output & out);

  uint32_t enable_timeout_cycles_;
  bool pp_handshake_;
  Cia402Mode mode_;
  int32_t max_step_;
  int8_t mode_byte_;
  uint32_t stop_cycles_;
  bool following_error_stop_;
  uint32_t stop_cycles_left_{0};
  uint32_t climb_cycles_{0};
  bool timeout_latched_{false};
  bool following_error_latched_{false};
  bool enable_requested_{false};
  uint32_t last_fault_reset_count_{0};
  uint32_t reset_wait_cycles_{0};  ///< SYNCs in Fault since the last reset sent, 0 = none
  bool reset_refused_{false};
  bool in_operation_enabled_{false};
  bool catching_{false};  ///< CSP: finite on entry and never within one step since
  bool ack_pending_{false};
  int32_t last_sent_target_{0};
  int32_t last_sent_velocity_{0};  ///< CSV
  bool was_homing_{false};
  bool switch_pending_{false};  ///< set_mode not displayed by the drive yet
  /// The finite target held when a homing ended: old frame, ignored until it changes.
  bool stale_target_latched_{false};
  int32_t stale_target_{0};
};

}  // namespace ros2_canopen::cia402

#endif  // CANOPEN_402_DRIVER__CIA402_AXIS_HPP_
