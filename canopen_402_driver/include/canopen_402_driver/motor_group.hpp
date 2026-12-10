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

#ifndef CANOPEN_402_DRIVER__MOTOR_GROUP_HPP_
#define CANOPEN_402_DRIVER__MOTOR_GROUP_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "canopen_402_driver/drive_extension.hpp"

namespace ros2_canopen
{

/// State channels one group serves on each of its members.
inline constexpr size_t kGroupStates = 2;

/// A member's latest command, as its control loop wrote it.
struct MemberRequest
{
  double target{std::numeric_limits<double>::quiet_NaN()};  ///< NaN: none
  uint32_t write_count{0};
};

/// What a member hands its group at join time.
struct MemberLink
{
  int8_t mode{0};               ///< 0x6060 of the mode it runs
  double counts_per_unit{1.0};  ///< |position scale|, device counts per joint unit
  /// Its latest command; any thread, takes the member's lock.
  std::function<MemberRequest()> request;
  /// An SDO write to its drive (1, 2 or 4 bytes), answered on the CANopen thread;
  /// a failure is logged, never retried.
  std::function<void(uint16_t index, uint8_t sub_index, uint32_t value, uint8_t bytes)> write;
};

/// A member's command at one SYNC, before the motor reads it. The group may
/// replace the command, and only hold back the rest (applied by restrict()).
struct MemberCommand
{
  MemberRequest request;
  uint32_t fault_reset_count{0};  ///< lowered only: a held reset
  bool homing_allowed{true};      ///< cleared only
};

/// A member's sample at one SYNC, after its own gates (STO, torque, homing).
struct MemberSample
{
  bool present{false};
  bool armed{false};
  bool sto_active{false};
  bool enable{false};  ///< wanted, after the motor's own gates
  uint16_t statusword{0};
  int32_t position{0};
  int32_t velocity{0};  ///< 0x606C if mapped, else 0
  int16_t effort{0};    ///< 0x6077 if mapped, else 0
  uint32_t fault_reset_count{0};
  bool following_error{false};  ///< latched by the axis at the last SYNC
  bool torque_tripped{false};
  bool has_target{false};
  int32_t target_position{0};
};

/// What a group changes of one member's SYNC: it can stop it and hold its
/// enable, never enable it; a position target replaces the member's own.
struct MemberOverride
{
  bool stop{false};                        ///< quick stop until a fault reset (reads as a fault)
  bool hold_enable{false};                 ///< no climb to Operation Enabled
  std::optional<int32_t> target_position;  ///< cyclic synchronous position only
  std::array<double, kGroupStates> states{};
};

/// Motors of one process that act as one: two drives on one axis, a gantry.
/// Loaded with pluginlib from each member device's
/// `group: {plugin, name, member, params}`; one instance per plugin and name,
/// shared by its members. Stepped on the CANopen thread, where every member
/// steps, once per member and SYNC, in no fixed member order: never blocks.
class MotorGroup
{
public:
  using Log = DriveExtension::Log;

  MotorGroup() = default;
  MotorGroup(const MotorGroup &) = delete;
  MotorGroup & operator=(const MotorGroup &) = delete;
  MotorGroup(MotorGroup &&) = delete;
  MotorGroup & operator=(MotorGroup &&) = delete;
  virtual ~MotorGroup() = default;

  /// Once, by its first member. params as written in the bus description.
  /// \throws std::invalid_argument on a bad parameter
  virtual void configure(
    double sync_period, const std::map<std::string, std::string> & params, Log log) = 0;
  /// Its member names; a member is their index from here on.
  virtual std::vector<std::string> members() const = 0;
  /// State channels it serves on every member, at most kGroupStates.
  virtual std::vector<std::string> states() const { return {}; }
  /// True: a member keeps the mode it started in.
  virtual bool locks_mode() const { return false; }
  /// join and leave come from the node threads, while the other members step:
  /// a group guards its links against them.
  /// \throws std::invalid_argument when the member cannot join as it is
  virtual void join(size_t member, const MemberLink & link) = 0;
  /// The member's motor is going: its link must not be called once this returns.
  virtual void leave(size_t member) = 0;
  /// Before the motor reads its command.
  virtual void before(size_t /*member*/, MemberCommand & /*command*/) {}
  /// Before the motor's axis steps.
  virtual void after(size_t member, const MemberSample & sample, MemberOverride & out) = 0;
};

/// A loaded group, with what keeps its library loaded (released after it).
struct MotorGroupHandle
{
  std::shared_ptr<void> library;
  std::shared_ptr<MotorGroup> group;
};

/// The group `plugin` named `name`, created by `make` for its first member and
/// shared until its last member releases it.
/// \throws std::runtime_error when an existing one was given other params
std::shared_ptr<MotorGroupHandle> find_or_make_group(
  const std::string & plugin, const std::string & name,
  const std::map<std::string, std::string> & params,
  const std::function<std::shared_ptr<MotorGroupHandle>()> & make);

/// The group's command checked against the member's own: a fault reset count
/// above it and a homing it forbade are dropped.
MemberCommand restrict(const MemberCommand & own, const MemberCommand & group);

}  // namespace ros2_canopen

#endif  // CANOPEN_402_DRIVER__MOTOR_GROUP_HPP_
