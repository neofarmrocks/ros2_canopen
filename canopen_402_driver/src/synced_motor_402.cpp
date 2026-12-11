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

#include "canopen_402_driver/synced_motor_402.hpp"

#include "rclcpp/logging.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace ros2_canopen
{

namespace
{
constexpr uint16_t kControlword = 0x6040;
constexpr uint16_t kStatusword = 0x6041;
constexpr uint16_t kModesOfOperation = 0x6060;
constexpr uint16_t kModesOfOperationDisplay = 0x6061;
constexpr uint16_t kPositionActual = 0x6064;
constexpr uint16_t kVelocityActual = 0x606C;
constexpr uint16_t kTorqueActual = 0x6077;
constexpr uint16_t kTargetTorque = 0x6071;
constexpr uint16_t kTargetPosition = 0x607A;
constexpr uint16_t kTargetVelocity = 0x60FF;
constexpr uint16_t kInterpolationData = 0x60C1;
constexpr uint16_t kHomeOffset = 0x607C;
constexpr uint16_t kHomingMethod = 0x6098;
constexpr uint16_t kErrorCode = 0x603F;
constexpr uint16_t kStoreParameters = 0x1010;
constexpr uint8_t kSaveAll = 3;
constexpr uint32_t kSaveSignature = 0x65766173;  // "save"
constexpr int8_t kHomingMode = 6;
constexpr uint16_t kHomingStart = 1 << 4;
constexpr std::chrono::milliseconds kSdoTimeout{1000};
constexpr std::chrono::milliseconds kSaveTimeout{5000};
constexpr char kStoChannel[] = "sto";
constexpr char kTorqueLimitChannel[] = "torque_limit";

std::optional<cia402::Cia402Mode> to_mode(uint16_t mode)
{
  switch (mode)
  {
    case MotorBase::Profiled_Position:
      return cia402::Cia402Mode::Position;
    case MotorBase::Profiled_Velocity:
      return cia402::Cia402Mode::Velocity;
    case MotorBase::Profiled_Torque:
      return cia402::Cia402Mode::Torque;
    case MotorBase::Interpolated_Position:
      return cia402::Cia402Mode::InterpolatedPosition;
    case MotorBase::Cyclic_Synchronous_Position:
      return cia402::Cia402Mode::CyclicPosition;
    case MotorBase::Cyclic_Synchronous_Velocity:
      return cia402::Cia402Mode::CyclicVelocity;
    case MotorBase::Cyclic_Synchronous_Torque:
      return cia402::Cia402Mode::CyclicTorque;
    default:
      return std::nullopt;
  }
}

/// The target object (index, subindex) of a mode.
std::pair<uint16_t, uint8_t> target_object(cia402::Cia402Mode mode)
{
  if (mode == cia402::Cia402Mode::InterpolatedPosition) return {kInterpolationData, 1};
  if (cia402::velocity_mode(mode)) return {kTargetVelocity, 0};
  if (cia402::torque_mode(mode)) return {kTargetTorque, 0};
  return {kTargetPosition, 0};
}

/// The step cap applies to the modes the drive does not ramp.
int32_t max_step_for(cia402::Cia402Mode mode, int32_t max_step)
{
  const bool capped =
    cia402::streamed_position_mode(mode) || mode == cia402::Cia402Mode::CyclicVelocity;
  return capped ? max_step : 0;
}

std::string hex(uint16_t index)
{
  char text[8];
  std::snprintf(text, sizeof(text), "0x%04X", index);
  return text;
}

template <typename T>
T saturate(double value)
{
  const double low = static_cast<double>(std::numeric_limits<T>::min());
  const double high = static_cast<double>(std::numeric_limits<T>::max());
  return static_cast<T>(std::lround(std::clamp(value, low, high)));
}
}  // namespace

SyncedMotor402::SyncedMotor402(
  std::shared_ptr<LelyDriverBridge> driver, const SyncedMotorConfig & config, uint8_t channel)
: driver_(std::move(driver)),
  config_(config),
  channel_offset_(static_cast<uint16_t>(channel) * 0x800),
  axis_(config.enable_timeout_cycles, config.pp_handshake),
  command_watch_(config.command_timeout_cycles)
{
  const auto & extension = config.extension;
  const auto mode =
    extension ? std::optional(cia402::Cia402Mode::Manufacturer) : to_mode(config.initial_mode);
  if (!mode)
  {
    throw std::runtime_error(
      "cia402_engine synced: mode " + std::to_string(config.initial_mode) + " not supported");
  }
  // Read and written on the CANopen thread: an SDO there would wait on itself.
  for (const auto object : {kStatusword, kModesOfOperationDisplay, kPositionActual})
  {
    if (!mapped_from_device(object))
    {
      throw std::runtime_error(
        "cia402_engine synced: object " + hex(index(object)) + " must be in a TPDO of the device");
    }
  }
  for (const auto object : {kControlword, kModesOfOperation})
  {
    if (!mapped_to_device(object))
    {
      throw std::runtime_error(
        "cia402_engine synced: object " + hex(index(object)) + " must be in an RPDO of the device");
    }
  }
  if (!extension && !isModeSupported(config.initial_mode))
  {
    throw std::runtime_error(
      "cia402_engine synced: the target of mode " + std::to_string(config.initial_mode) +
      " must be in an RPDO of the device");
  }
  mode_ = *mode;
  if (extension)
  {
    const auto fail = [](const std::string & what)
    { throw std::runtime_error("extension: " + what); };
    if (extension->mode() >= 0) fail("its mode must be a manufacturer one (0x6060 < 0)");
    extension_states_ = extension->states();
    extension_commands_ = extension->commands();
    if (
      extension_states_.size() > kExtensionChannels ||
      extension_commands_.size() > kExtensionChannels)
    {
      fail("at most " + std::to_string(kExtensionChannels) + " states and commands");
    }
    // A homing returns to the mode it started from, which the drive must know.
    if (config.homing_method != 0) fail("no homing in a manufacturer mode");
  }
  axis_ = cia402::Cia402Axis(
    config.enable_timeout_cycles, config.pp_handshake, mode_, max_step_for(mode_, config.max_step),
    extension ? extension->mode() : 0, config.stop_cycles, config.following_error_stop);
  std::tie(target_index_, target_sub_) = target_object(mode_);
  // A manufacturer mode gets the actual position as its target, if mapped at all.
  write_target_ = !extension || mapped_to_device(target_index_, target_sub_);
  switch_gate_ = cia402::ModeSwitchGate(config.mode_switch_wait_cycles);
  torque_guard_ = cia402::TorqueGuard(config.torque_limit_cycles);
  if (config.sto.index != 0 && config.sto.mask == 0)
  {
    throw std::runtime_error("sto: needs a mask");
  }
  const auto & limit = config.torque_limit_object;
  if (limit.index != 0 && (limit.rated_torque == 0 || limit.full_scale == 0 || limit.max > 0xFFFF))
  {
    throw std::runtime_error(
      "torque_limit_object: needs a rated_torque (mN·m), a full_scale and a max of 16 bits");
  }
  sto_ = cia402::StoMonitor(config.sto);
  limit_writer_ = cia402::TorqueLimitWriter(limit);
  homing_ = cia402::HomeOnCurrentPosition(
    config.homing_mode_switch_cycles, config.homing_timeout_cycles, cia402::mode_byte(mode_),
    config.homing_save_cycles);
  if (config.group)
  {
    MotorGroup & group = *config.group->group;
    group_states_ = group.states();
    if (group_states_.size() > kGroupStates)
    {
      throw std::runtime_error(
        "group: at most " + std::to_string(kGroupStates) + " state channels");
    }
    MemberLink link;
    link.mode = operating_mode_byte();
    link.counts_per_unit = config.counts_per_unit;
    link.request = [this]()
    {
      std::scoped_lock lock(mutex_);
      return MemberRequest{request_.target, request_.write_count};
    };
    link.write = [this](uint16_t object, uint8_t sub_index, uint32_t value, uint8_t bytes)
    { submit_group_write(object, sub_index, value, bytes); };
    group.join(config.group_member, link);
    group_ = &group;
    locks_mode_ = group.locks_mode();
  }
}

SyncedMotor402::~SyncedMotor402()
{
  if (group_) group_->leave(config_.group_member);
}

bool SyncedMotor402::mapped_from_device(uint16_t base, uint8_t sub) const
{
  return driver_->is_pdo_mapped(index(base), sub, true);
}

bool SyncedMotor402::mapped_to_device(uint16_t base, uint8_t sub) const
{
  return driver_->is_pdo_mapped(index(base), sub, false);
}

void SyncedMotor402::step()
{
  const bool armed = driver_->is_armed();
  Request r;
  {
    std::scoped_lock lock(mutex_);
    if (!armed)
    {
      // A loss drops the enable request and the target: a re-armed drive waits
      // for an init, and then for a new command.
      request_.enable = false;
      request_.quick_stop = false;
      request_.target = std::numeric_limits<double>::quiet_NaN();
    }
    r = request_;
  }

  cia402::Cia402Input in;
  in.statusword = driver_->universal_get_value<uint16_t>(index(kStatusword), 0);
  in.mode_display = driver_->universal_get_value<int8_t>(index(kModesOfOperationDisplay), 0);
  in.actual_position = driver_->universal_get_value<int32_t>(index(kPositionActual), 0);
  const int32_t velocity = mapped_from_device(kVelocityActual)
                             ? driver_->universal_get_value<int32_t>(index(kVelocityActual), 0)
                             : 0;
  const int16_t effort = mapped_from_device(kTorqueActual)
                           ? driver_->universal_get_value<int16_t>(index(kTorqueActual), 0)
                           : 0;
  const auto state = cia402::decode_statusword(in.statusword);
  const bool operating = armed && state == cia402::Cia402State::OperationEnabled;
  step_drive_objects(driver_->is_present(), r.torque_limit);
  step_fault_code(
    driver_->is_present() &&
    (state == cia402::Cia402State::Fault || state == cia402::Cia402State::FaultReactionActive));
  if (sto_.take_fault_reset(r.enable, armed)) ++sto_fault_resets_;
  // The resets the STO asked for count as requested ones from here on.
  uint32_t fault_resets = r.fault_reset_count + sto_fault_resets_;
  bool homing_allowed = true;
  if (group_)
  {
    // The group may run this motor on another member's command, hold its
    // fault resets and forbid a homing; restrict() keeps the last two holds.
    const MemberCommand own{{r.target, r.write_count}, fault_resets, true};
    MemberCommand command = own;
    group_->before(config_.group_member, command);
    command = restrict(own, command);
    r.target = command.request.target;
    r.write_count = command.request.write_count;
    fault_resets = command.fault_reset_count;
    homing_allowed = command.homing_allowed;
  }

  // Not during a homing, which hands the drive back in the mode it started
  // from, and not on a moving axis: the mode left first runs without a
  // command (a velocity drive ramps to 0, a position drive holds), and the
  // switch waits for standstill. Bench, ACU: switched at 0.02 m/s, the
  // drive was pulled back 1.2 mm onto the new controller's first target.
  const auto gate = switch_gate_.step(
    r.mode >= 0 && r.mode != applied_mode_ && homing_.idle(),
    operating && std::abs(velocity) > config_.standstill_velocity);
  if (gate == cia402::ModeSwitchGate::Step::SwitchMoving)
  {
    RCLCPP_WARN(
      rclcpp::get_logger("canopen_402_driver"),
      "Still moving %u SYNC cycles after a mode switch was asked: switching anyway",
      config_.mode_switch_wait_cycles);
  }
  if (
    gate == cia402::ModeSwitchGate::Step::Switch ||
    gate == cia402::ModeSwitchGate::Step::SwitchMoving)
  {
    // requestMode and enterModeAndWait checked it is supported.
    mode_ = *to_mode(static_cast<uint16_t>(r.mode));
    axis_.set_mode(mode_, max_step_for(mode_, config_.max_step));
    std::tie(target_index_, target_sub_) = target_object(mode_);
    applied_mode_ = r.mode;
    command_watch_.reset();
    if (homing_.idle()) homing_.set_return_mode(cia402::mode_byte(mode_));
  }
  in.armed = armed;
  // No climb under STO: the drive could not enable and would time out.
  in.enable = r.enable && !sto_.active();
  in.quick_stop = r.quick_stop;
  in.fault_reset_count = fault_resets;
  // While the mode left stops, the command is already the next mode's.
  in.has_target = std::isfinite(r.target) && gate != cia402::ModeSwitchGate::Step::Wait;
  // A velocity or a torque is replayed every SYNC: one the control loop stopped
  // renewing is dropped until the next write.
  if (
    config_.command_timeout_cycles > 0 &&
    (cia402::velocity_mode(mode_) || cia402::torque_mode(mode_)))
  {
    const bool stale = command_watch_.step(r.write_count, in.has_target);
    if (stale && !command_stale_)
    {
      RCLCPP_WARN(
        rclcpp::get_logger("canopen_402_driver"),
        "No new command for %u SYNC cycles: velocity or torque dropped until the next one",
        config_.command_timeout_cycles);
    }
    command_stale_ = stale;
    if (stale) in.has_target = false;
  }
  if (config_.extension) step_extension(in, r);
  const int32_t target = in.has_target ? saturate<int32_t>(r.target) : 0;
  in.target_position = cia402::streamed_position_mode(mode_)
                         ? csp_.target(in.has_target, target, r.write_count)
                         : target;
  in.target_velocity = target;
  // A torque command is bounded by the limit rather than stopped by it.
  const double torque_limit =
    config_.torque_limit > 0 ? config_.torque_limit : std::numeric_limits<double>::quiet_NaN();
  in.target_torque =
    in.has_target
      ? saturate<int16_t>(
          config_.torque_limit > 0 ? std::clamp(r.target, -torque_limit, torque_limit) : r.target)
      : 0;
  const bool torque_tripped = torque_guard_.step(operating, effort, torque_limit, fault_resets);
  if (torque_tripped && !torque_tripped_)
  {
    RCLCPP_ERROR(
      rclcpp::get_logger("canopen_402_driver"),
      "Effort %d above its limit %d (0x6077): quick stop until a fault reset", effort,
      config_.torque_limit);
  }
  torque_tripped_ = torque_tripped;
  in.external_stop = torque_tripped;

  // Homing on the current position, refused without a method, on a disarmed
  // device and while a controller commands the axis (a finite target from the
  // old frame would move it afterwards). The axis holds meanwhile.
  cia402::HomingInput hin;
  hin.statusword = in.statusword;
  hin.mode_display = in.mode_display;
  hin.request_count = home_requests_.step(
    r.home_count,
    config_.homing_method == 0 || !armed || std::isfinite(r.target) || !homing_allowed,
    !homing_.idle());
  hin.objects_written = objects_written_;
  hin.objects_failed = objects_failed_;
  const auto hout = homing_.step(hin);
  if (hout.write_objects) submit_home_objects(r.home_offset);
  if (hout.write_save) submit_save();
  // A disarmed device gets neither mode 6 nor bit 4, whatever the homing holds.
  const bool homing = hout.active && armed;
  // A drive still in mode 6 gets no set-point either: bit 4 would start a homing.
  in.homing = homing || (driver_->is_present() && in.mode_display == kHomingMode);

  if (group_) step_group(in, velocity, effort);

  cia402::Cia402Output out = axis_.step(in);
  following_error_ = out.following_error;
  if (homing)
  {
    out.mode = hout.mode;
    if (hout.start_bit) out.controlword |= kHomingStart;
    out.target_reached = false;  // bit 10 is "homing stopped" in mode 6
  }

  driver_->universal_set_value<uint16_t>(index(kControlword), 0, out.controlword);
  driver_->universal_set_value<int8_t>(index(kModesOfOperation), 0, out.mode);
  if (write_target_ && cia402::torque_mode(mode_))
  {
    driver_->universal_set_value<int16_t>(index(target_index_), target_sub_, out.target_torque);
  }
  else if (write_target_)
  {
    driver_->universal_set_value<int32_t>(
      index(target_index_), target_sub_,
      cia402::velocity_mode(mode_) ? out.target_velocity : out.target_position);
  }

  {
    std::scoped_lock lock(mutex_);
    feedback_.position = in.actual_position;
    feedback_.velocity = velocity;
    feedback_.effort = effort;
    feedback_.mode_display = in.mode_display;
    feedback_.statusword = in.statusword;
    feedback_.armed = armed;
    feedback_.applied_mode = applied_mode_;
    feedback_.operating_mode = operating_mode_byte();
    feedback_.out = out;
    feedback_.homing_result =
      static_cast<uint8_t>(home_requests_.refused() ? cia402::HomingResult::Refused : hout.result);
    feedback_.homing_done = home_requests_.done_count(hout.done_count);
    feedback_.sto = sto_.active();
    ++feedback_.steps;
  }
  stepped_.notify_all();
}

bool SyncedMotor402::setTarget(double val)
{
  std::scoped_lock lock(mutex_);
  request_.target = val;
  ++request_.write_count;
  return true;
}

bool SyncedMotor402::isModeSupported(uint16_t mode)
{
  // A manufacturer mode is the motor's only one.
  if (config_.extension) return false;
  const auto m = to_mode(mode);
  if (!m) return false;
  const auto [object, sub] = target_object(*m);
  return mapped_to_device(object, sub);
}

bool SyncedMotor402::enterModeAndWait(uint16_t mode)
{
  // A group member keeps its mode: the others run on its targets.
  if (!isModeSupported(mode) || (locks_mode_ && mode != config_.initial_mode)) return false;
  {
    std::scoped_lock lock(mutex_);
    request_.mode = mode;
  }
  return wait(
    [mode](const Feedback & f)
    { return f.applied_mode == mode && f.mode_display == mode && !f.out.switching_mode; });
}

uint16_t SyncedMotor402::getMode()
{
  std::scoped_lock lock(mutex_);
  // A homing borrows mode 6 and hands the drive back: the caller keeps
  // commanding the operating mode, so a target held across the homing reaches
  // the stale-target rule instead of being dropped and replayed after it.
  if (feedback_.mode_display == kHomingMode) return static_cast<uint16_t>(feedback_.operating_mode);
  return static_cast<uint16_t>(feedback_.mode_display);
}

bool SyncedMotor402::enable(bool fault_reset)
{
  if (!driver_->is_armed()) return false;
  {
    std::scoped_lock lock(mutex_);
    request_.enable = true;
    request_.quick_stop = false;
    if (fault_reset) ++request_.fault_reset_count;
  }
  bool enabled = false;
  wait(
    [&enabled](const Feedback & f)
    {
      enabled = f.out.enabled;
      return enabled || !f.armed || f.out.transition_timeout || f.out.reset_refused ||
             f.out.following_error;
    });
  return enabled;
}

bool SyncedMotor402::handleInit() { return enable(true); }
bool SyncedMotor402::handleRecover() { return enable(true); }
bool SyncedMotor402::handleEnable() { return enable(false); }

bool SyncedMotor402::handleHalt()
{
  std::scoped_lock lock(mutex_);
  request_.enable = false;
  request_.quick_stop = true;
  return true;
}

bool SyncedMotor402::handleDisable()
{
  std::scoped_lock lock(mutex_);
  request_.enable = false;
  request_.quick_stop = false;
  return true;
}

bool SyncedMotor402::wait(
  const std::function<bool(const Feedback &)> & done,
  std::optional<std::chrono::milliseconds> timeout)
{
  std::unique_lock lock(mutex_);
  // Two steps at least: the first may have sampled the drive before the request.
  const uint64_t first = feedback_.steps + 2;
  return stepped_.wait_for(
    lock, timeout.value_or(config_.wait_timeout),
    [&] { return feedback_.steps >= first && done(feedback_); });
}

bool SyncedMotor402::handleHome(double offset)
{
  if (config_.homing_method == 0) return false;
  uint32_t request = 0;
  {
    std::scoped_lock lock(mutex_);
    request_.home_offset = saturate<int32_t>(offset);
    request = ++request_.home_count;
  }
  // Requests are answered one for one, refused ones included.
  const bool answered = wait(
    [request](const Feedback & f) { return f.homing_done >= request; },
    config_.homing_wait_timeout);
  std::scoped_lock lock(mutex_);
  return answered &&
         feedback_.homing_result == static_cast<uint8_t>(cia402::HomingResult::Attained);
}

uint8_t SyncedMotor402::homingResult() const
{
  std::scoped_lock lock(mutex_);
  return feedback_.homing_result;
}

void SyncedMotor402::submit_home_objects(int32_t offset)
{
  objects_written_ = false;
  objects_failed_ = false;
  const uint32_t generation = ++sdo_generation_;
  const auto failed = [this, generation](std::error_code)
  {
    if (generation == sdo_generation_) objects_failed_ = true;
  };
  const auto method_done =
    [this, generation, failed](uint8_t, uint16_t, uint8_t, std::error_code ec)
  {
    if (ec)
      failed(ec);
    else if (generation == sdo_generation_)
      objects_written_ = true;
  };
  const auto offset_done =
    [this, generation, failed, method_done](uint8_t, uint16_t, uint8_t, std::error_code ec)
  {
    if (ec) return failed(ec);
    if (generation != sdo_generation_) return;
    std::error_code e;
    driver_->SubmitWrite(
      index(kHomingMethod), 0, config_.homing_method, method_done, kSdoTimeout, e);
    if (e) failed(e);
  };
  std::error_code ec;
  try
  {
    driver_->SubmitWrite(index(kHomeOffset), 0, offset, offset_done, kSdoTimeout, ec);
  }
  catch (const std::exception &)
  {
    ec = std::make_error_code(std::errc::not_enough_memory);
  }
  if (ec) failed(ec);
}

void SyncedMotor402::submit_save()
{
  objects_written_ = false;
  objects_failed_ = false;
  const uint32_t generation = ++sdo_generation_;
  const auto done = [this, generation](uint8_t, uint16_t, uint8_t, std::error_code ec)
  {
    if (generation != sdo_generation_) return;
    if (ec)
      objects_failed_ = true;
    else
      objects_written_ = true;
  };
  std::error_code ec;
  try
  {
    driver_->SubmitWrite(kStoreParameters, kSaveAll, kSaveSignature, done, kSaveTimeout, ec);
  }
  catch (const std::exception &)
  {
    ec = std::make_error_code(std::errc::not_enough_memory);
  }
  if (ec) objects_failed_ = true;
}

void SyncedMotor402::step_drive_objects(bool present, double torque_limit)
{
  const auto logger = rclcpp::get_logger("canopen_402_driver");
  if (sto_.poll(present))
  {
    const auto & c = config_.sto;
    const auto done =
      [this, logger, c](uint8_t, uint16_t, uint8_t, std::error_code ec, std::vector<uint8_t> bytes)
    {
      if (!ec && (bytes.empty() || bytes.size() > 4))
      {
        ec = std::make_error_code(std::errc::message_size);
      }
      uint32_t raw = 0;
      for (size_t k = 0; !ec && k < bytes.size(); ++k) raw |= uint32_t{bytes[k]} << (8 * k);
      switch (sto_.on_read(!ec, raw))
      {
        case cia402::StoMonitor::Event::Active:
          RCLCPP_WARN(logger, "STO active (0x%04X): enable inhibited", raw);
          break;
        case cia402::StoMonitor::Event::PathFault:
          RCLCPP_ERROR(
            logger, "STO path fault (0x%04X), read as STO active: enable inhibited", raw);
          break;
        case cia402::StoMonitor::Event::Released:
          RCLCPP_INFO(logger, "STO released (0x%04X)", raw);
          break;
        case cia402::StoMonitor::Event::ReadFailed:
          RCLCPP_WARN(
            logger, "STO read (%s:%u) failed: %s; the last state stays", hex(c.index).c_str(),
            c.sub_index, ec.message().c_str());
          break;
        default:
          break;
      }
    };
    std::error_code ec;
    try
    {
      driver_->SubmitRead<std::vector<uint8_t>>(c.index, c.sub_index, done, kSdoTimeout, ec);
    }
    catch (const std::exception &)
    {
      ec = std::make_error_code(std::errc::not_enough_memory);
    }
    if (ec) sto_.on_read(false, 0);
  }
  if (const auto value = limit_writer_.step(present, torque_limit))
  {
    const auto & c = config_.torque_limit_object;
    const uint32_t generation = limit_writer_.generation();
    const uint16_t want = *value;
    const auto done =
      [this, logger, c, generation, want](uint8_t, uint16_t, uint8_t, std::error_code ec)
    {
      limit_writer_.on_written(generation, want);
      if (ec)
      {
        RCLCPP_ERROR(
          logger, "Torque limit %u not written to %s:%u: %s", want, hex(c.index).c_str(),
          c.sub_index, ec.message().c_str());
      }
    };
    std::error_code ec;
    try
    {
      driver_->SubmitWrite(c.index, c.sub_index, want, done, kSdoTimeout, ec);
    }
    catch (const std::exception &)
    {
      ec = std::make_error_code(std::errc::not_enough_memory);
    }
    if (ec) done(0, 0, 0, ec);
  }
}

void SyncedMotor402::step_extension(cia402::Cia402Input & in, const Request & r)
{
  DriveView view;
  view.present = driver_->is_present();
  view.armed = in.armed;
  view.enable = in.enable;
  view.statusword = in.statusword;
  view.commands = r.extension_commands;
  view.command_rises = r.extension_rises;
  DriveOverride over;
  config_.extension->step(view, over);
  if ((over.mode_bits & ~kExtensionModeBits) != 0 && !bits_refused_)
  {
    RCLCPP_WARN(
      rclcpp::get_logger("canopen_402_driver"),
      "Extension asked for controlword bits 0x%04X outside 0x%04X: dropped", over.mode_bits,
      kExtensionModeBits);
    bits_refused_ = true;
  }
  in.mode_bits = over.mode_bits & kExtensionModeBits;
  std::scoped_lock lock(mutex_);
  feedback_.extension_states = over.states;
}

void SyncedMotor402::step_group(cia402::Cia402Input & in, int32_t velocity, int16_t effort)
{
  MemberSample sample;
  sample.present = driver_->is_present();
  sample.armed = in.armed;
  sample.sto_active = sto_.active();
  sample.enable = in.enable;
  sample.statusword = in.statusword;
  sample.position = in.actual_position;
  sample.velocity = velocity;
  sample.effort = effort;
  sample.fault_reset_count = in.fault_reset_count;
  sample.following_error = following_error_;
  sample.torque_tripped = torque_tripped_;
  sample.has_target = in.has_target;
  sample.target_position = in.target_position;
  MemberOverride over;
  group_->after(config_.group_member, sample, over);
  // Restrict only: a group stops and holds back, it never enables.
  in.external_stop = in.external_stop || over.stop;
  in.enable = in.enable && !over.hold_enable;
  if (over.target_position && mode_ == cia402::Cia402Mode::CyclicPosition)
  {
    in.target_position = *over.target_position;
  }
  std::scoped_lock lock(mutex_);
  feedback_.group_states = over.states;
}

void SyncedMotor402::submit_group_write(
  uint16_t object, uint8_t sub_index, uint32_t value, uint8_t bytes)
{
  const auto logger = rclcpp::get_logger("canopen_402_driver");
  const auto done = [logger, object, sub_index](uint8_t, uint16_t, uint8_t, std::error_code ec)
  {
    if (ec)
    {
      RCLCPP_WARN(
        logger, "Group write to %s:%u: %s", hex(object).c_str(), sub_index, ec.message().c_str());
    }
  };
  std::error_code ec;
  try
  {
    if (bytes == 1)
      driver_->SubmitWrite(object, sub_index, static_cast<uint8_t>(value), done, kSdoTimeout, ec);
    else if (bytes == 2)
      driver_->SubmitWrite(object, sub_index, static_cast<uint16_t>(value), done, kSdoTimeout, ec);
    else if (bytes == 4)
      driver_->SubmitWrite(object, sub_index, value, done, kSdoTimeout, ec);
    else
      ec = std::make_error_code(std::errc::invalid_argument);
  }
  catch (const std::exception &)
  {
    ec = std::make_error_code(std::errc::not_enough_memory);
  }
  if (ec) done(0, 0, 0, ec);
}

uint16_t SyncedMotor402::statusword() const
{
  std::scoped_lock lock(mutex_);
  return feedback_.statusword;
}

Cia402Motor::FaultCodes SyncedMotor402::faultCodes() const
{
  return {fault_codes_.cia(), fault_codes_.manufacturer()};
}

void SyncedMotor402::step_fault_code(bool faulted)
{
  const auto generation = fault_codes_.step(faulted);
  if (!generation) return;
  const auto logger = rclcpp::get_logger("canopen_402_driver");
  const auto read = [this, logger, g = *generation](uint16_t object, uint8_t sub, bool manufacturer)
  {
    const auto done = [this, logger, g, object, sub, manufacturer](
                        uint8_t, uint16_t, uint8_t, std::error_code ec, std::vector<uint8_t> bytes)
    {
      if (!ec && (bytes.empty() || bytes.size() > 4))
      {
        ec = std::make_error_code(std::errc::message_size);
      }
      uint32_t value = 0;
      for (size_t k = 0; !ec && k < bytes.size(); ++k) value |= uint32_t{bytes[k]} << (8 * k);
      fault_codes_.on_read(g, manufacturer, !ec, value);
      if (ec)
      {
        RCLCPP_WARN(
          logger, "Drive in Fault, its fault code (%s:%u) unread: %s", hex(object).c_str(), sub,
          ec.message().c_str());
      }
      else
      {
        RCLCPP_INFO(
          logger, "Drive in Fault, %s:%u = 0x%04X", hex(object).c_str(), sub,
          static_cast<unsigned>(value));
      }
    };
    std::error_code ec;
    try
    {
      driver_->SubmitRead<std::vector<uint8_t>>(object, sub, done, kSdoTimeout, ec);
    }
    catch (const std::exception &)
    {
      ec = std::make_error_code(std::errc::not_enough_memory);
    }
    if (ec) done(0, 0, 0, ec, {});
  };
  read(index(kErrorCode), 0, false);
  const auto & c = config_.fault_code_object;
  if (c.index != 0) read(c.index, c.sub_index, true);
}

int8_t SyncedMotor402::operating_mode_byte() const
{
  return config_.extension ? config_.extension->mode() : cia402::mode_byte(mode_);
}

std::vector<std::string> SyncedMotor402::stateChannels() const
{
  std::vector<std::string> names = extension_states_;
  if (sto_.configured()) names.emplace_back(kStoChannel);
  names.insert(names.end(), group_states_.begin(), group_states_.end());
  return names;
}

std::vector<std::string> SyncedMotor402::commandChannels() const
{
  std::vector<std::string> names = extension_commands_;
  if (limit_writer_.configured()) names.emplace_back(kTorqueLimitChannel);
  return names;
}

double SyncedMotor402::channelState(const std::string & name) const
{
  const auto it = std::find(extension_states_.begin(), extension_states_.end(), name);
  std::scoped_lock lock(mutex_);
  if (it != extension_states_.end())
  {
    return feedback_.extension_states[static_cast<size_t>(it - extension_states_.begin())];
  }
  if (name == kStoChannel && sto_.configured()) return feedback_.sto ? 1.0 : 0.0;
  const auto group = std::find(group_states_.begin(), group_states_.end(), name);
  if (group != group_states_.end())
  {
    return feedback_.group_states[static_cast<size_t>(group - group_states_.begin())];
  }
  return std::numeric_limits<double>::quiet_NaN();
}

bool SyncedMotor402::setChannelCommand(const std::string & name, double value)
{
  const auto it = std::find(extension_commands_.begin(), extension_commands_.end(), name);
  std::scoped_lock lock(mutex_);
  if (it != extension_commands_.end())
  {
    const auto k = static_cast<size_t>(it - extension_commands_.begin());
    // Not above 0.5 before (NaN included), above now: one rise.
    if (value > 0.5 && !(request_.extension_commands[k] > 0.5)) ++request_.extension_rises[k];
    request_.extension_commands[k] = value;
    return true;
  }
  if (name == kTorqueLimitChannel && limit_writer_.configured())
  {
    request_.torque_limit = value;
    return true;
  }
  return false;
}

double SyncedMotor402::get_position() const
{
  std::scoped_lock lock(mutex_);
  return feedback_.position;
}

double SyncedMotor402::get_speed() const
{
  std::scoped_lock lock(mutex_);
  return feedback_.velocity;
}

double SyncedMotor402::get_effort() const
{
  std::scoped_lock lock(mutex_);
  return feedback_.effort;
}

bool SyncedMotor402::requestMode(uint16_t mode)
{
  // A group member keeps its mode: the others run on its targets.
  if (!isModeSupported(mode) || (locks_mode_ && mode != config_.initial_mode)) return false;
  std::scoped_lock lock(mutex_);
  request_.mode = mode;
  return true;
}

}  // namespace ros2_canopen
