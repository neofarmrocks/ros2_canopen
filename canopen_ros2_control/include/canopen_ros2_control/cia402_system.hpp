// Copyright (c) 2022, StoglRobotics
// Copyright (c) 2022, Stogl Robotics Consulting UG (haftungsbeschränkt) (template)
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//----------------------------------------------------------------------
/*!\file
 *
 * \author  Lovro Ivanov lovro.ivanov@gmail.com
 * \date    2022-08-01
 *
 */
//----------------------------------------------------------------------

#ifndef CANOPEN_ROS2_CONTROL__CIA402_SYSTEM_HPP_
#define CANOPEN_ROS2_CONTROL__CIA402_SYSTEM_HPP_

#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "canopen_402_driver/cia402_driver.hpp"
#include "canopen_ros2_control/canopen_system.hpp"

constexpr double kResponseOk = 1.0;
constexpr double kResponseFail = 0.0;

namespace canopen_ros2_control
{

struct MotorTriggerCommand
{
  double ons_cmd{std::numeric_limits<double>::quiet_NaN()};
  double resp{std::numeric_limits<double>::quiet_NaN()};

  bool is_commanded()
  {
    bool tmp = !std::isnan(ons_cmd);
    ons_cmd = std::numeric_limits<double>::quiet_NaN();
    return tmp;
  }

  void set_response(bool response) { resp = response ? kResponseOk : kResponseFail; }
};

struct MotorTarget : public MotorTriggerCommand
{
  // NaN: no command until a controller writes one.
  double position_value{std::numeric_limits<double>::quiet_NaN()};
  double velocity_value{std::numeric_limits<double>::quiet_NaN()};
  double torque_value{std::numeric_limits<double>::quiet_NaN()};
};

struct MotorNodeData
{
  // feedback
  double actual_position;
  double actual_speed;
  double actual_effort;
  double present{0.0};  // booted, alive and a PDO received
  double armed{0.0};    // commands reach the device
  double homing{0.0};   // outcome of the last homing (cia402::HomingResult)
  double enabled{0.0};  // Operation Enabled
  double fault{0.0};    // the drive's fault code while faulted (fault_code_*), 0 otherwise
  double mode{0.0};     // 0x6061, signed
  // How fault reads the last EMCY: its error code, or two manufacturer bytes.
  bool fault_from_manufacturer{false};
  uint8_t fault_offset{0};
  // Joint interfaces the URDF declares beyond these, served by the motor's
  // named channels (drive objects, extension); map nodes keep their address.
  std::map<std::string, double> channel_states;
  std::map<std::string, double> channel_commands;

  // basic control
  MotorTriggerCommand rearm;
  MotorTriggerCommand init;
  MotorTriggerCommand halt;
  MotorTriggerCommand recover;
  // home on the current position so that it then reads home_offset (joint units)
  MotorTriggerCommand home;
  double home_offset{0.0};

  // mode control
  MotorTriggerCommand position_mode;
  MotorTriggerCommand velocity_mode;
  MotorTriggerCommand cyclic_velocity_mode;
  MotorTriggerCommand cyclic_position_mode;
  MotorTriggerCommand torque_mode;
  MotorTriggerCommand interpolated_position_mode;

  // setpoint
  MotorTarget target;

  // The blocking command (init, recover or a mode switch) running on its own
  // thread, so write() never waits for the drive, and the command it answers.
  // One at a time per motor: they all drive the same controlword.
  std::future<bool> busy;
  MotorTriggerCommand * busy_command{nullptr};
};

using namespace ros2_canopen;
class Cia402System : public CanopenSystem
{
public:
  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  Cia402System();
  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  ~Cia402System() = default;
  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params);

  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state);

  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces();

  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces();

  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state);

  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state);

  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period);

  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period);

  /// A released position, velocity or effort interface goes to NaN (no
  /// command): a controller deactivated while its device stays armed leaves
  /// its last value behind otherwise, and a velocity would keep running.
  /// A joint with claim modes takes one motion interface at a time.
  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

  /// The interface a joint with claim modes starts selects its mode, asked for
  /// without waiting (cia402_engine synced).
  CANOPEN_ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

protected:
  // can stuff
  // Map from (node_id, channel) to motor data for multi-channel support
  // channel 0 is used for single-channel devices for backward compatibility
  std::map<std::pair<uint, uint>, MotorNodeData> motor_data_;

  // Helper to get motor data key
  std::pair<uint, uint> getMotorKey(uint node_id, uint channel = 0) const
  {
    return std::make_pair(node_id, channel);
  }

private:
  /// Joint parameters position_mode, velocity_mode and effort_mode: the CiA 402
  /// mode a controller claiming that interface selects. Joint -> interface -> mode.
  std::map<std::string, std::map<std::string, uint16_t>> claim_modes_;
  /// The motion interface each joint with claim modes holds, empty for none.
  std::map<std::string, std::string> claimed_;

  void switchModes(
    uint id, uint channel, const std::shared_ptr<ros2_canopen::Cia402Driver> & driver);

  void handleInit(
    uint id, uint channel, const std::shared_ptr<ros2_canopen::Cia402Driver> & driver);

  void handleRecover(
    uint id, uint channel, const std::shared_ptr<ros2_canopen::Cia402Driver> & driver);

  void handleHalt(
    uint id, uint channel, const std::shared_ptr<ros2_canopen::Cia402Driver> & driver);

  void initDeviceContainer();

  /// Answer the motor's running command once it is done.
  static void finishBusy(MotorNodeData & m)
  {
    if (m.busy.valid() && m.busy.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
    {
      m.busy_command->set_response(m.busy.get());
      m.busy_command = nullptr;
    }
  }

  /// Start f on its own thread if c is commanded. A command arriving while
  /// another runs on the same motor is refused, never queued nor run alongside.
  // ponytail: one thread per command, a worker if commands become frequent.
  template <typename F>
  static void runAsync(MotorNodeData & m, MotorTriggerCommand & c, F && f)
  {
    if (!c.is_commanded()) return;
    if (m.busy.valid())
    {
      c.set_response(false);
      return;
    }
    c.resp = std::numeric_limits<double>::quiet_NaN();
    m.busy_command = &c;
    m.busy = std::async(std::launch::async, std::forward<F>(f));
  }
};

}  // namespace canopen_ros2_control

#endif  // CANOPEN_ROS2_CONTROL__CIA402_SYSTEM_HPP_
