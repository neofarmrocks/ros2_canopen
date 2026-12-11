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

#ifndef CANOPEN_402_DRIVER__SYNCED_MOTOR_402_HPP_
#define CANOPEN_402_DRIVER__SYNCED_MOTOR_402_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "canopen_402_driver/cia402_axis.hpp"
#include "canopen_402_driver/cia402_motor.hpp"
#include "canopen_402_driver/drive_extension.hpp"
#include "canopen_402_driver/drive_objects.hpp"
#include "canopen_402_driver/home_on_current_position.hpp"
#include "canopen_402_driver/motor_group.hpp"
#include "canopen_base_driver/lely_driver_bridge.hpp"

namespace ros2_canopen
{

struct SyncedMotorConfig
{
  uint16_t initial_mode{MotorBase::Profiled_Position};
  /// SYNC cycles allowed to reach Operation Enabled before the climb latches a timeout.
  uint32_t enable_timeout_cycles{200};
  /// SYNC cycles a halt may hold the quick stop before the power goes.
  uint32_t stop_cycles{100};
  /// Largest target change per SYNC in CSP and IP (counts) and CSV (counts/s); 0: none.
  int32_t max_step{0};
  /// PP new-setpoint / acknowledge handshake (bits 4 and 12).
  bool pp_handshake{true};
  /// Statusword bit 13 in PP and CSP latches a quick stop until a fault reset.
  bool following_error_stop{true};
  /// Velocity and torque modes: SYNC cycles without a new setTarget before the
  /// command is dropped (the drive would otherwise run on it after the control
  /// loop stalled). 0: off.
  uint32_t command_timeout_cycles{0};
  /// How long init, recover, enable and a mode switch wait for the drive.
  std::chrono::milliseconds wait_timeout{5000};
  /// Homing on the current position: 0x6098 method (35 or 37), 0 for none.
  int8_t homing_method{0};
  /// SYNC cycles for the SDO writes, the switch to mode 6 and the return.
  uint32_t homing_mode_switch_cycles{100};
  /// SYNC cycles from the start bit to bit 12 or 13.
  uint32_t homing_timeout_cycles{200};
  /// SYNC cycles for the 0x1010:3 "save" after an attained homing; 0: no save.
  uint32_t homing_save_cycles{0};
  /// How long handleHome waits for the outcome.
  std::chrono::milliseconds homing_wait_timeout{15000};
  /// SYNC cycles a moving axis holds a mode switch back, without a command,
  /// before switching anyway.
  uint32_t mode_switch_wait_cycles{100};
  /// |0x606C| above which the axis counts as moving (device units).
  int32_t standstill_velocity{0};
  /// Largest |0x6077| allowed (per mille of the rated torque), 0 for none: a
  /// torque target is clamped to it, and an effort above it for
  /// torque_limit_cycles SYNCs quick-stops the drive until a fault reset.
  int32_t torque_limit{0};
  uint32_t torque_limit_cycles{1};
  /// STO feedback read by SDO: state channel sto, no climb while active.
  cia402::StoConfig sto;
  /// A limit the drive applies, written by SDO: command channel torque_limit (N·m).
  cia402::TorqueLimitConfig torque_limit_object;
  /// Read with 0x603F when the drive is found in Fault: faultCodes().manufacturer.
  cia402::FaultCodeConfig fault_code_object;
  /// What keeps the extension's library loaded; released after the extension.
  std::shared_ptr<void> extension_library;
  /// Runs the drive in its manufacturer mode instead of initial_mode, configured.
  std::shared_ptr<DriveExtension> extension;
  /// The group this motor is a member of, null for none; joined by the motor.
  std::shared_ptr<MotorGroupHandle> group;
  size_t group_member{0};
  /// |position scale|: device counts per joint unit, handed to the group.
  double counts_per_unit{1.0};
};

/// A CiA 402 motor stepped once per SYNC on the CANopen thread (cia402_engine:
/// synced): Cia402Axis computes the controlword, mode and target from that
/// SYNC's statusword and the latest command, and nothing on that thread waits.
/// Every object it exchanges must be PDO-mapped; the constructor checks it.
///
/// Commands from the other threads are requests the next step applies: setTarget
/// (NaN: no command), enable, halt (quick stop, then the power goes) and a fault
/// reset. init, recover, enable and a mode switch then wait, on the caller's
/// thread, for the drive to get there. Any loss of the device link drops the
/// enable request: after a re-arm the drive needs an init again.
class SyncedMotor402 : public Cia402Motor
{
public:
  /// \throws std::runtime_error when a needed object is not PDO-mapped
  SyncedMotor402(
    std::shared_ptr<LelyDriverBridge> driver, const SyncedMotorConfig & config,
    uint8_t channel = 0);
  ~SyncedMotor402() override;

  /// One SYNC: sample, step, write. CANopen thread only.
  void step();

  bool setTarget(double val) override;
  bool enterModeAndWait(uint16_t mode) override;
  bool isModeSupported(uint16_t mode) override;
  uint16_t getMode() override;

  void handleRead() override {}
  void handleWrite() override {}
  void handleDiag() override {}
  void setArmed(bool) override {}  // read from the driver at each step

  bool handleInit() override;
  bool handleHalt() override;
  bool handleRecover() override;
  bool handleEnable() override;
  bool handleDisable() override;
  bool handleHome(double offset) override;
  bool requestMode(uint16_t mode) override;
  uint8_t homingResult() const override;
  uint16_t statusword() const override;
  FaultCodes faultCodes() const override;

  std::vector<std::string> stateChannels() const override;
  std::vector<std::string> commandChannels() const override;
  double channelState(const std::string & name) const override;
  bool setChannelCommand(const std::string & name, double value) override;

  double get_position() const override;
  double get_speed() const override;
  double get_effort() const override;

  void set_diagnostic_status_msgs(std::shared_ptr<DiagnosticsCollector>, bool) override {}

private:
  struct Request
  {
    bool enable{false};
    bool quick_stop{false};
    uint32_t fault_reset_count{0};
    double target{std::numeric_limits<double>::quiet_NaN()};
    uint32_t write_count{0};
    int mode{-1};            ///< mode wanted, -1 for the initial one
    uint32_t home_count{0};  ///< bumped once per homing request
    int32_t home_offset{0};
    double torque_limit{std::numeric_limits<double>::quiet_NaN()};  ///< N·m, NaN: none
    std::array<double, kExtensionChannels> extension_commands{
      std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN()};
    std::array<uint32_t, kExtensionChannels> extension_rises{};
  };

  struct Feedback
  {
    int32_t position{0};
    int32_t velocity{0};
    int16_t effort{0};  ///< 0x6077 when mapped
    int8_t mode_display{0};
    uint16_t statusword{0};
    bool armed{false};
    int applied_mode{-1};      ///< Request::mode the axis runs
    int8_t operating_mode{0};  ///< 0x6060 of the mode the axis runs, not homing's 6
    uint64_t steps{0};         ///< steps done
    uint8_t homing_result{0};
    uint32_t homing_done{0};  ///< answered homing requests
    bool sto{false};
    std::array<double, kExtensionChannels> extension_states{};
    std::array<double, kGroupStates> group_states{};
    cia402::Cia402Output out;
  };

  uint16_t index(uint16_t base) const { return base + channel_offset_; }
  bool mapped_from_device(uint16_t base, uint8_t sub = 0) const;
  bool mapped_to_device(uint16_t base, uint8_t sub = 0) const;
  /// Ask for Operation Enabled (with a fault reset) and wait for the outcome.
  bool enable(bool fault_reset);
  /// Wait until done(feedback) holds, or timeout (the wait timeout by default).
  bool wait(
    const std::function<bool(const Feedback &)> & done,
    std::optional<std::chrono::milliseconds> timeout = std::nullopt);
  /// 0x607C then 0x6098 by SDO; CANopen thread, answers through objects_*.
  void submit_home_objects(int32_t offset);
  /// 0x1010:3 "save"; CANopen thread, answers through objects_*.
  void submit_save();
  /// The STO object and the torque limit object, by SDO; CANopen thread.
  void step_drive_objects(bool present, double torque_limit);
  /// 0x603F and the fault_code_object by SDO on an entry into Fault; CANopen thread.
  void step_fault_code(bool faulted);
  /// The extension's step, its bits into in.mode_bits; CANopen thread.
  void step_extension(cia402::Cia402Input & in, const Request & r);
  /// The group's step before the axis: its stop, enable hold and target; CANopen thread.
  void step_group(cia402::Cia402Input & in, int32_t velocity, int16_t effort);
  /// An SDO write for the group (1, 2 or 4 bytes); CANopen thread.
  void submit_group_write(uint16_t object, uint8_t sub_index, uint32_t value, uint8_t bytes);
  /// 0x6060 of the mode the axis runs.
  int8_t operating_mode_byte() const;

  std::shared_ptr<LelyDriverBridge> driver_;
  SyncedMotorConfig config_;
  uint16_t channel_offset_;

  mutable std::mutex mutex_;  // guards request_ and feedback_
  std::condition_variable stepped_;
  Request request_;
  Feedback feedback_;

  // CANopen thread only.
  cia402::Cia402Axis axis_;
  cia402::CspCommandStream csp_;
  cia402::CommandWatch command_watch_{0};
  cia402::HomeOnCurrentPosition homing_{0, 0, 1};
  cia402::HomeRequests home_requests_;
  bool objects_written_{false};  ///< homing SDO confirmed (CANopen thread)
  bool objects_failed_{false};
  uint32_t sdo_generation_{0};  ///< answers of an earlier submission are ignored
  bool command_stale_{false};
  cia402::ModeSwitchGate switch_gate_{0};
  cia402::TorqueGuard torque_guard_{1};
  cia402::StoMonitor sto_{cia402::StoConfig{}};
  cia402::TorqueLimitWriter limit_writer_{cia402::TorqueLimitConfig{}};
  cia402::FaultCodeReader fault_codes_;
  uint32_t sto_fault_resets_{0};                 ///< added to the requested ones
  std::vector<std::string> extension_states_;    ///< its state channels
  std::vector<std::string> extension_commands_;  ///< its command channels
  bool write_target_{true};   ///< false: a manufacturer mode with no target mapped
  bool bits_refused_{false};  ///< bits outside kExtensionModeBits were dropped
  bool torque_tripped_{false};
  bool following_error_{false};            ///< latched by the axis at the last SYNC
  MotorGroup * group_{nullptr};            ///< config_.group's, null for none
  bool locks_mode_{false};                 ///< the group keeps the initial mode
  std::vector<std::string> group_states_;  ///< its state channels
  cia402::Cia402Mode mode_;
  int applied_mode_{-1};
  uint16_t target_index_{0};
  uint8_t target_sub_{0};
};

}  // namespace ros2_canopen

#endif  // CANOPEN_402_DRIVER__SYNCED_MOTOR_402_HPP_
