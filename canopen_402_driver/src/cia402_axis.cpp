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

#include "canopen_402_driver/cia402_axis.hpp"

#include <algorithm>
#include <cmath>

namespace ros2_canopen::cia402
{

namespace
{
constexpr uint16_t kDisableVoltage = 0x0000;
constexpr uint16_t kQuickStop = 0x0002;
constexpr uint16_t kShutdown = 0x0006;
constexpr uint16_t kSwitchOn = 0x0007;
constexpr uint16_t kEnableOperation = 0x000F;
constexpr uint16_t kFaultReset = 0x0080;
constexpr uint16_t kNewSetpoint = 1U << 4;
constexpr uint16_t kEnableInterpolation = 1U << 4;  // ip mode
constexpr uint16_t kChangeSetImmediately = 1U << 5;
constexpr uint16_t kTargetReached = 1U << 10;
constexpr uint16_t kSetpointAck = 1U << 12;
constexpr uint16_t kFollowingError = 1U << 13;  // PP/CSP; "homing error" in mode 6
}  // namespace

int8_t mode_byte(Cia402Mode mode)
{
  switch (mode)
  {
    case Cia402Mode::Position:
      return 1;
    case Cia402Mode::Velocity:
      return 3;
    case Cia402Mode::Torque:
      return 4;
    case Cia402Mode::CyclicPosition:
      return 8;
    case Cia402Mode::CyclicVelocity:
      return 9;
    case Cia402Mode::CyclicTorque:
      return 10;
    case Cia402Mode::InterpolatedPosition:
      return 7;
    case Cia402Mode::Manufacturer:
      return 0;  // the extension's
  }
  return 1;
}

Cia402State decode_statusword(uint16_t sw)
{
  if ((sw & 0x4F) == 0x00)
  {
    return Cia402State::NotReadyToSwitchOn;
  }
  if ((sw & 0x4F) == 0x40)
  {
    return Cia402State::SwitchOnDisabled;
  }
  if ((sw & 0x6F) == 0x21)
  {
    return Cia402State::ReadyToSwitchOn;
  }
  if ((sw & 0x6F) == 0x23)
  {
    return Cia402State::SwitchedOn;
  }
  if ((sw & 0x6F) == 0x27)
  {
    return Cia402State::OperationEnabled;
  }
  if ((sw & 0x6F) == 0x07)
  {
    return Cia402State::QuickStopActive;
  }
  if ((sw & 0x4F) == 0x0F)
  {
    return Cia402State::FaultReactionActive;
  }
  if ((sw & 0x4F) == 0x08)
  {
    return Cia402State::Fault;
  }
  return Cia402State::Unknown;
}

Cia402Axis::Cia402Axis(
  uint32_t enable_timeout_cycles, bool pp_handshake, Cia402Mode mode, int32_t max_step,
  int8_t manufacturer_mode, uint32_t stop_cycles, bool following_error_stop)
: enable_timeout_cycles_(enable_timeout_cycles),
  pp_handshake_(pp_handshake),
  mode_(mode),
  max_step_(max_step),
  mode_byte_(mode == Cia402Mode::Manufacturer ? manufacturer_mode : mode_byte(mode)),
  stop_cycles_(stop_cycles),
  following_error_stop_(following_error_stop)
{
}

void Cia402Axis::set_mode(Cia402Mode mode, int32_t max_step)
{
  mode_ = mode;
  mode_byte_ = mode_byte(mode);
  max_step_ = max_step;
  switch_pending_ = true;
  // The hold in step() restarts the motion state; a latched stale target was a
  // position of the old mode.
  stale_target_latched_ = false;
}

Cia402Output Cia402Axis::step(const Cia402Input & raw)
{
  // Only a position is in the old frame: a velocity or torque command is not, and
  // its target_position never changes, which would latch it for good.
  const bool position_command = mode_ == Cia402Mode::Position || streamed_position_mode(mode_);
  if (was_homing_ && !raw.homing && raw.has_target && position_command)
  {
    stale_target_latched_ = true;
    stale_target_ = raw.target_position;
  }
  was_homing_ = raw.homing;
  if (!raw.has_target || raw.target_position != stale_target_)
  {
    stale_target_latched_ = false;
  }
  Cia402Input in = raw;
  in.has_target = raw.has_target && !stale_target_latched_;
  // A mode switch holds like a homing, without its stale-target rule: the
  // command of the new mode is the starting controller's.
  if (switch_pending_ && in.mode_display == mode_byte_)
  {
    switch_pending_ = false;
  }
  in.homing = raw.homing || switch_pending_;

  Cia402Output out;
  out.mode = mode_byte_;
  out.state = decode_statusword(in.statusword);
  out.fault = out.state == Cia402State::Fault || out.state == Cia402State::FaultReactionActive;
  out.enabled = out.state == Cia402State::OperationEnabled;

  const bool reset_requested = in.fault_reset_count != last_fault_reset_count_;
  last_fault_reset_count_ = in.fault_reset_count;
  if (reset_requested || (enable_requested_ && !in.enable))
  {
    timeout_latched_ = false;
  }
  enable_requested_ = in.enable;
  // Only a fault reset clears it: re-enabling must not resume a lost axis.
  if (reset_requested)
  {
    following_error_latched_ = false;
  }
  // Bit 13 is a following error in PP and CSP only (PV: max slippage, IP/CSV/CST/PT:
  // reserved). A manufacturer mode guards its own following error, and so does a
  // drive whose model says it faults there.
  const bool following_error_mode =
    following_error_stop_ && (mode_ == Cia402Mode::Position || mode_ == Cia402Mode::CyclicPosition);
  if (
    following_error_mode && !in.homing && in.armed && in.enable &&
    out.state == Cia402State::OperationEnabled && (in.statusword & kFollowingError) != 0)
  {
    following_error_latched_ = true;
  }
  out.following_error = following_error_latched_;
  const bool drive_fault = out.fault;
  out.fault = out.fault || following_error_latched_ || in.external_stop;

  const bool operating = in.armed && in.enable && !timeout_latched_ && !out.fault &&
                         out.state == Cia402State::OperationEnabled;
  if (!operating || in.homing)
  {
    // Outside Operation Enabled, and while the bus homes the drive, the target
    // follows the drive, so nothing stale is in the RPDO when PP resumes: a
    // target kept from before the homing would move the axis in the new frame.
    in_operation_enabled_ = false;
    ack_pending_ = false;
    last_sent_target_ = in.actual_position;
  }
  out.target_position = last_sent_target_;

  // A bus going down ramps a powered drive before cutting it: disable voltage on a
  // moving axis lets it coast. Bounded: a drive that stays in Quick Stop Active
  // (0x605A = 5 or 6) still loses its power.
  if (in.enable || !in.quick_stop)
  {
    stop_cycles_left_ = stop_cycles_;
  }
  const bool stopping =
    in.armed && !in.enable && in.quick_stop && stop_cycles_left_ > 0 &&
    (out.state == Cia402State::OperationEnabled || out.state == Cia402State::QuickStopActive);
  if (stopping)
  {
    --stop_cycles_left_;
    climb_cycles_ = 0;
    out.controlword = kQuickStop;
  }
  else if (!in.armed || !in.enable || timeout_latched_)
  {
    climb_cycles_ = 0;
    out.controlword = kDisableVoltage;
  }
  else if ((following_error_latched_ || in.external_stop) && !drive_fault)
  {
    // Ramp down on 0x6085 (P.1179), held until the reset; then the climb
    // restarts from wherever the quick stop left the drive.
    climb_cycles_ = 0;
    out.controlword = kQuickStop;
  }
  else if (out.fault)
  {
    climb_cycles_ = 0;
    out.controlword =
      (reset_requested && out.state == Cia402State::Fault) ? kFaultReset : kDisableVoltage;
  }
  else if (operating)
  {
    climb_cycles_ = 0;
    if (in.homing)
    {
      // No set-point bits: the bus adds bit 4 as the homing start.
      out.controlword = kEnableOperation;
    }
    else if (mode_ == Cia402Mode::Velocity)
    {
      // No command (NaN) stops a velocity drive; outside here it gets 0 too.
      out.controlword = kEnableOperation;
      out.target_velocity = in.has_target ? in.target_velocity : 0;
    }
    else if (mode_ == Cia402Mode::CyclicVelocity)
    {
      out.controlword = kEnableOperation;
      out.target_velocity = cyclic_velocity(in, out);
    }
    else if (torque_mode(mode_))
    {
      // No command (NaN) is no torque: a load the drive's brake does not hold falls.
      out.controlword = kEnableOperation;
      out.target_torque = in.has_target ? in.target_torque : int16_t{0};
    }
    else if (mode_ == Cia402Mode::Manufacturer)
    {
      // The drive runs on its own (a follower on its master); no set-point, the
      // target tracks actual.
      out.controlword = kEnableOperation | in.mode_bits;
      last_sent_target_ = in.actual_position;
      out.target_position = last_sent_target_;
    }
    else if (streamed_position_mode(mode_))
    {
      out.controlword = cyclic_position(in, out);
      if (mode_ == Cia402Mode::InterpolatedPosition)
      {
        out.controlword |= kEnableInterpolation;
      }
      out.target_position = last_sent_target_;
    }
    else
    {
      out.controlword = profile_position(in);
      out.target_position = last_sent_target_;
    }
  }
  else
  {
    switch (out.state)
    {
      case Cia402State::SwitchOnDisabled:
        out.controlword = kShutdown;
        break;
      case Cia402State::ReadyToSwitchOn:
        out.controlword = kSwitchOn;
        break;
      case Cia402State::SwitchedOn:
        out.controlword = kEnableOperation;
        break;
      default:
        out.controlword = kDisableVoltage;
        break;
    }
    if (++climb_cycles_ > enable_timeout_cycles_)
    {
      timeout_latched_ = true;
      climb_cycles_ = 0;
      out.controlword = kDisableVoltage;
    }
  }

  // A reset that leaves the drive in Fault is refused, not slow: the ACU answers
  // within a few ms. Only a power cycle clears some (F2101).
  if (out.controlword == kFaultReset)
  {
    reset_wait_cycles_ = 1;
    reset_refused_ = false;
  }
  else if (!drive_fault)
  {
    reset_wait_cycles_ = 0;
    reset_refused_ = false;
  }
  else if (reset_wait_cycles_ > 0)
  {
    ++reset_wait_cycles_;
    if (reset_wait_cycles_ > enable_timeout_cycles_)
    {
      reset_wait_cycles_ = 0;
      reset_refused_ = true;
    }
  }
  out.reset_refused = reset_refused_;
  out.transition_timeout = timeout_latched_;
  // Bit 10 of a drive between two modes belongs to neither.
  out.target_reached =
    operating && (in.statusword & kTargetReached) != 0 && !ack_pending_ && !switch_pending_;
  out.switching_mode = switch_pending_;
  return out;
}

uint16_t Cia402Axis::cyclic_position(const Cia402Input & in, Cia402Output & out)
{
  // Entry: the first target in Operation Enabled is the actual position, so
  // the drive starts where it stands; NaN keeps the last target (hold).
  if (!in_operation_enabled_)
  {
    in_operation_enabled_ = true;
    last_sent_target_ = in.actual_position;
    // Only a command already there on entry is suspect; one that arrives
    // after it (NaN until then) is new intent and ramps as usual.
    catching_ = max_step_ > 0 && in.has_target;
  }
  if (in.has_target)
  {
    int64_t delta = static_cast<int64_t>(in.target_position) - last_sent_target_;
    // A command left far away by a stop mid-motion (fault, STO, loss: the
    // trajectory ran on) would otherwise drive the axis there at max_step
    // after a recover. Hold until the controller commands near the axis again.
    if (catching_ && (delta > max_step_ || delta < -max_step_))
    {
      out.holding_far_command = true;
      return kEnableOperation;
    }
    catching_ = false;
    if (max_step_ > 0 && (delta > max_step_ || delta < -max_step_))
    {
      delta = std::clamp<int64_t>(delta, -max_step_, max_step_);
      out.step_limited = true;
    }
    last_sent_target_ = static_cast<int32_t>(last_sent_target_ + delta);
  }
  return kEnableOperation;
}

int32_t Cia402Axis::cyclic_velocity(const Cia402Input & in, Cia402Output & out)
{
  // Entry from standstill: the drive does not ramp in CSV, so neither a command
  // left from before the stop nor a NaN (0) may step the velocity in one SYNC.
  if (!in_operation_enabled_)
  {
    in_operation_enabled_ = true;
    last_sent_velocity_ = 0;
  }
  int64_t delta = int64_t{in.has_target ? in.target_velocity : 0} - last_sent_velocity_;
  if (max_step_ > 0 && (delta > max_step_ || delta < -max_step_))
  {
    delta = std::clamp<int64_t>(delta, -max_step_, max_step_);
    out.step_limited = true;
  }
  last_sent_velocity_ = static_cast<int32_t>(last_sent_velocity_ + delta);
  return last_sent_velocity_;
}

uint16_t Cia402Axis::profile_position(const Cia402Input & in)
{
  if (!in_operation_enabled_)
  {
    in_operation_enabled_ = true;
    last_sent_target_ = in.actual_position;
  }
  if (!pp_handshake_)
  {
    if (in.has_target)
    {
      last_sent_target_ = in.target_position;
    }
    return kEnableOperation;
  }
  const bool acknowledged = (in.statusword & kSetpointAck) != 0;
  const bool new_setpoint =
    !ack_pending_ && !acknowledged && in.has_target && in.target_position != last_sent_target_;
  if (ack_pending_ && acknowledged)
  {
    ack_pending_ = false;
  }
  else if (new_setpoint)
  {
    last_sent_target_ = in.target_position;
    ack_pending_ = true;
  }
  return ack_pending_ ? (kEnableOperation | kNewSetpoint | kChangeSetImmediately)
                      : kEnableOperation;
}

bool TorqueGuard::step(bool operating, double effort, double limit, uint32_t fault_reset_count)
{
  if (fault_reset_count != last_fault_reset_count_)
  {
    last_fault_reset_count_ = fault_reset_count;
    tripped_ = false;
    over_cycles_ = 0;
  }
  // NaN compares false: no limit, or no effort read yet, never trips.
  over_cycles_ = operating && std::abs(effort) > limit ? over_cycles_ + 1 : 0;
  if (over_cycles_ >= trip_cycles_)
  {
    tripped_ = true;
  }
  return tripped_;
}

bool CommandWatch::step(uint32_t write_count, bool has_target)
{
  cycles_ = write_count != last_write_count_ ? 0 : std::min(cycles_ + 1, stale_cycles_);
  last_write_count_ = write_count;
  return has_target && cycles_ >= stale_cycles_;
}

ModeSwitchGate::Step ModeSwitchGate::step(bool wanted, bool moving)
{
  if (!wanted)
  {
    cycles_ = 0;
    return Step::None;
  }
  if (moving && cycles_ < wait_cycles_)
  {
    ++cycles_;
    return Step::Wait;
  }
  cycles_ = 0;
  return moving ? Step::SwitchMoving : Step::Switch;
}

int32_t CspCommandStream::target(bool has_target, int32_t target_position, uint32_t write_count)
{
  if (!has_target)
  {
    have_ = false;
    return target_position;
  }
  if (write_count != last_write_count_ || !have_)
  {
    // Per write: two writes between SYNCs must not double the repeated step.
    const int64_t writes = write_count - last_write_count_;  // uint32_t wraps
    step_ = have_ && writes > 0
              ? static_cast<int32_t>((int64_t{target_position} - last_target_) / writes)
              : 0;
    last_write_count_ = write_count;
    last_target_ = target_position;
    have_ = true;
    return target_position;
  }
  return last_target_ + step_;
}

}  // namespace ros2_canopen::cia402
