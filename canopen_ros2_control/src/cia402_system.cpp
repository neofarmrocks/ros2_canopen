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

#include "canopen_ros2_control/cia402_system.hpp"
#include <hardware_interface/types/hardware_interface_type_values.hpp>

#include <algorithm>

namespace
{
auto const kLogger = rclcpp::get_logger("Cia402System");
}

namespace canopen_ros2_control
{

Cia402System::Cia402System() : CanopenSystem() {}

hardware_interface::CallbackReturn Cia402System::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  auto ret_val = CanopenSystem::on_init(params);
  if (ret_val != hardware_interface::CallbackReturn::SUCCESS)
  {
    return ret_val;
  }
  for (const auto & joint : info_.joints)
  {
    for (const auto & interface :
         {hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
          hardware_interface::HW_IF_EFFORT})
    {
      const auto mode = joint.parameters.find(std::string(interface) + "_mode");
      if (mode == joint.parameters.end()) continue;
      claim_modes_[joint.name][interface] = static_cast<uint16_t>(std::stoi(mode->second));
    }
  }

  return CallbackReturn::SUCCESS;
}

void Cia402System::initDeviceContainer()
{
  std::string tmp_master_bin = (info_.hardware_parameters["master_bin"] == "\"\"")
                                 ? ""
                                 : info_.hardware_parameters["master_bin"];

  device_container_->init(
    info_.hardware_parameters["can_interface_name"], info_.hardware_parameters["master_config"],
    info_.hardware_parameters["bus_config"], tmp_master_bin);
  auto drivers = device_container_->get_registered_drivers();
  RCLCPP_INFO(kLogger, "Number of registered drivers: '%lu'", device_container_->count_drivers());
  for (auto it = drivers.begin(); it != drivers.end(); it++)
  {
    auto driver = std::static_pointer_cast<ros2_canopen::Cia402Driver>(it->second);

    auto nmt_state_cb = [&](canopen::NmtState nmt_state, uint8_t id)
    { canopen_data_[id].nmt_state.set_state(nmt_state); };
    // register callback
    driver->register_nmt_state_cb(nmt_state_cb);

    auto rpdo_cb = [&](ros2_canopen::COData data, uint8_t id)
    { canopen_data_[id].rpdo_data.set_data(data); };
    // register callback
    driver->register_rpdo_cb(rpdo_cb);

    RCLCPP_INFO(
      kLogger, "\nRegistered driver:\n    name: '%s'\n    node_id: '0x%X'",
      it->second->get_node_base_interface()->get_name(), it->first);
  }

  RCLCPP_INFO(device_container_->get_logger(), "Initialisation successful.");
}

hardware_interface::CallbackReturn Cia402System::on_configure(
  const rclcpp_lifecycle::State & previous_state)
{
  executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  // One container per hardware component (see CanopenSystem::on_configure).
  device_container_ = std::make_shared<ros2_canopen::DeviceContainer>(
    executor_, info_.name + "_device_container");
  executor_->add_node(device_container_);

  // threads
  spin_thread_ = std::make_unique<std::thread>(&Cia402System::spin, this);
  init_thread_ = std::make_unique<std::thread>(&Cia402System::initDeviceContainer, this);

  // actually wait for init phase to end
  if (init_thread_->joinable())
  {
    init_thread_->join();

    // TODO(livanov93): see how to handle configure once LifecycleCia402Driver is introduced
    /*
    auto drivers = device_container_->get_registered_drivers();
    for (auto it = drivers.begin(); it != drivers.end(); it++) {
        auto d = std::static_pointer_cast<ros2_canopen::LifecycleCia402Driver>(it->second);
        d->configure();
    }
    */
  }
  else
  {
    RCLCPP_ERROR(kLogger, "Could not join init thread!");
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> Cia402System::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;

  // underlying base class export first
  state_interfaces = CanopenSystem::export_state_interfaces();

  for (uint i = 0; i < info_.joints.size(); i++)
  {
    if (info_.joints[i].parameters.find("node_id") == info_.joints[i].parameters.end())
    {
      // skip adding motor canopen interfaces
      continue;
    }
    const uint8_t node_id = static_cast<uint8_t>(std::stoi(info_.joints[i].parameters["node_id"]));

    // Get channel parameter (defaults to 0 for backward compatibility)
    uint8_t channel = 0;
    if (info_.joints[i].parameters.find("channel") != info_.joints[i].parameters.end())
    {
      channel = static_cast<uint8_t>(std::stoi(info_.joints[i].parameters["channel"]));
    }

    auto motor_key = getMotorKey(node_id, channel);

    // actual position
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION,
      &motor_data_[motor_key].actual_position));
    // actual speed
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY,
      &motor_data_[motor_key].actual_speed));
    // actual effort
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_EFFORT,
      &motor_data_[motor_key].actual_effort));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, "present", &motor_data_[motor_key].present));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, "armed", &motor_data_[motor_key].armed));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, "homing", &motor_data_[motor_key].homing));
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> Cia402System::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  // underlying base class export first
  command_interfaces = CanopenSystem::export_command_interfaces();

  for (uint i = 0; i < info_.joints.size(); i++)
  {
    if (info_.joints[i].parameters.find("node_id") == info_.joints[i].parameters.end())
    {
      // skip adding canopen interfaces
      continue;
    }

    const uint8_t node_id = static_cast<uint8_t>(std::stoi(info_.joints[i].parameters["node_id"]));

    // Get channel parameter (defaults to 0 for backward compatibility)
    uint8_t channel = 0;
    if (info_.joints[i].parameters.find("channel") != info_.joints[i].parameters.end())
    {
      channel = static_cast<uint8_t>(std::stoi(info_.joints[i].parameters["channel"]));
    }

    auto motor_key = getMotorKey(node_id, channel);

    // target
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION,
      &motor_data_[motor_key].target.position_value));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY,
      &motor_data_[motor_key].target.velocity_value));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_EFFORT,
      &motor_data_[motor_key].target.torque_value));
    // init
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "rearm_cmd", &motor_data_[motor_key].rearm.ons_cmd));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "rearm_fbk", &motor_data_[motor_key].rearm.resp));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "init_cmd", &motor_data_[motor_key].init.ons_cmd));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "init_fbk", &motor_data_[motor_key].init.resp));

    // halt
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "halt_cmd", &motor_data_[motor_key].halt.ons_cmd));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "halt_fbk", &motor_data_[motor_key].halt.resp));

    // recover
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "recover_cmd", &motor_data_[motor_key].recover.ons_cmd));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "recover_fbk", &motor_data_[motor_key].recover.resp));

    // home on the current position
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "home_cmd", &motor_data_[motor_key].home.ons_cmd));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "home_fbk", &motor_data_[motor_key].home.resp));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "home_offset", &motor_data_[motor_key].home_offset));

    // set position mode
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "position_mode_cmd", &motor_data_[motor_key].position_mode.ons_cmd));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "position_mode_fbk", &motor_data_[motor_key].position_mode.resp));

    // set velocity mode
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "velocity_mode_cmd", &motor_data_[motor_key].velocity_mode.ons_cmd));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "velocity_mode_fbk", &motor_data_[motor_key].velocity_mode.resp));

    // set cyclic velocity mode
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "cyclic_velocity_mode_cmd",
      &motor_data_[motor_key].cyclic_velocity_mode.ons_cmd));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "cyclic_velocity_mode_fbk",
      &motor_data_[motor_key].cyclic_velocity_mode.resp));
    // set cyclic position mode
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "cyclic_position_mode_cmd",
      &motor_data_[motor_key].cyclic_position_mode.ons_cmd));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "cyclic_position_mode_fbk",
      &motor_data_[motor_key].cyclic_position_mode.resp));
    // set interpolated position mode
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "interpolated_position_mode_cmd",
      &motor_data_[motor_key].interpolated_position_mode.ons_cmd));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, "interpolated_position_mode_fbk",
      &motor_data_[motor_key].interpolated_position_mode.resp));
  }

  return command_interfaces;
}

hardware_interface::CallbackReturn Cia402System::on_activate(
  const rclcpp_lifecycle::State & previous_state)
{
  return CanopenSystem::on_activate(previous_state);
}

hardware_interface::CallbackReturn Cia402System::on_deactivate(
  const rclcpp_lifecycle::State & previous_state)
{
  // Quick stop every drive before the commands stop: a synced motor ramps for
  // stop_cycles, then drops the power.
  // ponytail: no wait for the ramp; shutdown right after cuts it short, and
  // the drive's own heartbeat consumer reaction takes over.
  if (device_container_)
  {
    auto drivers = device_container_->get_registered_drivers();
    for (const auto & [key, motor] : motor_data_)
    {
      std::static_pointer_cast<ros2_canopen::Cia402Driver>(drivers[key.first])
        ->halt_motor(static_cast<uint8_t>(key.second));
    }
  }
  return CanopenSystem::on_deactivate(previous_state);
}

hardware_interface::return_type Cia402System::read(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  // TODO(anyone): read robot states

  auto ret_val = CanopenSystem::read(time, period);

  auto drivers = device_container_->get_registered_drivers();

  // Iterate through all motor data entries which now include channel info
  for (auto it = motor_data_.begin(); it != motor_data_.end(); ++it)
  {
    const auto & node_id = it->first.first;
    const auto & channel = it->first.second;

    auto motion_controller_driver =
      std::static_pointer_cast<ros2_canopen::Cia402Driver>(drivers[node_id]);
    // get position
    motor_data_[it->first].actual_position = motion_controller_driver->get_position(channel);
    // get speed
    motor_data_[it->first].actual_speed = motion_controller_driver->get_speed(channel);
    // get effort
    motor_data_[it->first].actual_effort = motion_controller_driver->get_effort(channel);
    motor_data_[it->first].present = motion_controller_driver->is_present() ? 1.0 : 0.0;
    motor_data_[it->first].armed = motion_controller_driver->is_armed() ? 1.0 : 0.0;
    motor_data_[it->first].homing = motion_controller_driver->get_homing_result(channel);
  }

  return ret_val;
}

hardware_interface::return_type Cia402System::write(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  auto drivers = device_container_->get_registered_drivers();

  // Process NMT commands per node (not per channel)
  for (auto it = canopen_data_.begin(); it != canopen_data_.end(); ++it)
  {
    auto motion_controller_driver =
      std::static_pointer_cast<ros2_canopen::Cia402Driver>(drivers[it->first]);
    // do same as in proxy system first - handle nmt, tpdo, rpdo
    // reset node nmt
    if (it->second.nmt_state.reset_command())
    {
      motion_controller_driver->reset_node_nmt_command();
    }

    // start nmt
    if (it->second.nmt_state.start_command())
    {
      motion_controller_driver->start_node_nmt_command();
    }

    // tpdo data one shot mechanism
    if (it->second.tpdo_data.write_command())
    {
      it->second.tpdo_data.prepare_data();
      motion_controller_driver->tpdo_transmit(it->second.tpdo_data.original_data);
    }
  }

  // Process motor commands per channel
  for (auto it = motor_data_.begin(); it != motor_data_.end(); ++it)
  {
    const auto & node_id = it->first.first;
    const auto & channel = it->first.second;

    auto motion_controller_driver =
      std::static_pointer_cast<ros2_canopen::Cia402Driver>(drivers[node_id]);

    auto & motor = motor_data_[it->first];

    // re-arm after a loss (DeviceLink, with require_rearm)
    if (motor.rearm.is_commanded())
    {
      motion_controller_driver->rearm();
      motor.rearm.set_response(motion_controller_driver->is_armed());
    }

    // init, recover and mode switches run on their own thread, one at a time;
    // halt does not block (it sets the quick stop request): it runs here, before
    // and regardless of a running command, so nothing delays a stop.
    finishBusy(motor);
    handleHalt(node_id, channel, motion_controller_driver);
    handleInit(node_id, channel, motion_controller_driver);
    handleRecover(node_id, channel, motion_controller_driver);
    runAsync(
      motor, motor.home,
      [driver = motion_controller_driver, channel, offset = motor.home_offset]()
      { return std::isfinite(offset) && driver->home_motor(offset, channel); });
    switchModes(node_id, channel, motion_controller_driver);

    if (motor.armed < 0.5)
    {
      // A disarmed device gets no command, and its command interfaces are reset
      // every cycle: a controller left active through a loss must not replay its
      // last value once the device is armed again.
      constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
      motor.target.position_value = kNaN;
      motor.target.velocity_value = kNaN;
      motor.target.torque_value = kNaN;
      continue;
    }

    const uint16_t & mode = motion_controller_driver->get_mode(channel);
    double target = std::numeric_limits<double>::quiet_NaN();

    switch (mode)
    {
      case MotorBase::No_Mode:
      case MotorBase::Homing:  // Motor402's own homing: no target
        break;
      case MotorBase::Profiled_Position:
      case MotorBase::Cyclic_Synchronous_Position:
      case MotorBase::Interpolated_Position:
        target = motor.target.position_value;
        break;
      case MotorBase::Profiled_Velocity:
      case MotorBase::Cyclic_Synchronous_Velocity:
        target = motor.target.velocity_value;
        break;
      case MotorBase::Profiled_Torque:
        target = motor.target.torque_value;
        break;
      default:
        RCLCPP_INFO(kLogger, "Mode %u not supported", mode);
    }
    // NaN: no command (Motor402 holds its last target, SyncedMotor402 holds a
    // position and stops a velocity or a torque).
    motion_controller_driver->set_target(target, channel);
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type Cia402System::prepare_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  for (const auto & [joint, modes] : claim_modes_)
  {
    std::string held = claimed_[joint];
    if (!held.empty() && std::count(stop_interfaces.begin(), stop_interfaces.end(), held) > 0)
    {
      held.clear();
    }
    for (const auto & [interface, mode] : modes)
    {
      const std::string name = joint + "/" + interface;
      if (std::count(start_interfaces.begin(), start_interfaces.end(), name) == 0) continue;
      if (!held.empty())
      {
        RCLCPP_ERROR(
          kLogger, "%s: %s claimed while %s is: one mode at a time", joint.c_str(), name.c_str(),
          held.c_str());
        return hardware_interface::return_type::ERROR;
      }
      held = name;
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type Cia402System::perform_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  auto drivers = device_container_->get_registered_drivers();
  for (const auto & [joint, modes] : claim_modes_)
  {
    auto & held = claimed_[joint];
    if (std::count(stop_interfaces.begin(), stop_interfaces.end(), held) > 0) held.clear();
    for (const auto & [interface, mode] : modes)
    {
      const std::string name = joint + "/" + interface;
      if (std::count(start_interfaces.begin(), start_interfaces.end(), name) == 0) continue;
      held = name;
      const auto & params = std::find_if(
                              info_.joints.begin(), info_.joints.end(),
                              [&joint](const auto & j) { return j.name == joint; })
                              ->parameters;
      const auto channel = params.find("channel");
      const auto driver = std::static_pointer_cast<ros2_canopen::Cia402Driver>(
        drivers[static_cast<uint8_t>(std::stoi(params.at("node_id")))]);
      if (!driver->request_mode(
            mode, channel == params.end() ? 0 : static_cast<uint8_t>(std::stoi(channel->second))))
      {
        RCLCPP_ERROR(kLogger, "%s: mode %u not available", joint.c_str(), mode);
        return hardware_interface::return_type::ERROR;
      }
    }
  }

  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  for (const auto & joint : info_.joints)
  {
    const auto node_id = joint.parameters.find("node_id");
    if (node_id == joint.parameters.end()) continue;
    const auto channel = joint.parameters.find("channel");
    auto & target = motor_data_[getMotorKey(
                                  static_cast<uint8_t>(std::stoi(node_id->second)),
                                  channel == joint.parameters.end()
                                    ? 0
                                    : static_cast<uint8_t>(std::stoi(channel->second)))]
                      .target;
    for (const auto & stopped : stop_interfaces)
    {
      if (stopped == joint.name + "/" + hardware_interface::HW_IF_POSITION)
        target.position_value = kNaN;
      else if (stopped == joint.name + "/" + hardware_interface::HW_IF_VELOCITY)
        target.velocity_value = kNaN;
      else if (stopped == joint.name + "/" + hardware_interface::HW_IF_EFFORT)
        target.torque_value = kNaN;
    }
  }
  return hardware_interface::return_type::OK;
}

void Cia402System::switchModes(
  uint id, uint channel, const std::shared_ptr<ros2_canopen::Cia402Driver> & driver)
{
  auto motor_key = getMotorKey(id, channel);

  runAsync(
    motor_data_[motor_key], motor_data_[motor_key].position_mode,
    [driver, channel]()
    { return driver->set_operation_mode(MotorBase::Profiled_Position, channel); });

  runAsync(
    motor_data_[motor_key], motor_data_[motor_key].cyclic_position_mode,
    [driver, channel]()
    { return driver->set_operation_mode(MotorBase::Cyclic_Synchronous_Position, channel); });

  runAsync(
    motor_data_[motor_key], motor_data_[motor_key].velocity_mode,
    [driver, channel]()
    { return driver->set_operation_mode(MotorBase::Profiled_Velocity, channel); });

  runAsync(
    motor_data_[motor_key], motor_data_[motor_key].cyclic_velocity_mode,
    [driver, channel]()
    { return driver->set_operation_mode(MotorBase::Cyclic_Synchronous_Velocity, channel); });

  runAsync(
    motor_data_[motor_key], motor_data_[motor_key].torque_mode,
    [driver, channel]()
    { return driver->set_operation_mode(MotorBase::Profiled_Torque, channel); });

  runAsync(
    motor_data_[motor_key], motor_data_[motor_key].interpolated_position_mode,
    [driver, channel]()
    { return driver->set_operation_mode(MotorBase::Interpolated_Position, channel); });
}

void Cia402System::handleInit(
  uint id, uint channel, const std::shared_ptr<ros2_canopen::Cia402Driver> & driver)
{
  auto motor_key = getMotorKey(id, channel);
  runAsync(
    motor_data_[motor_key], motor_data_[motor_key].init,
    [driver, channel]() { return driver->init_motor(channel); });
}

void Cia402System::handleRecover(
  uint id, uint channel, const std::shared_ptr<ros2_canopen::Cia402Driver> & driver)
{
  auto motor_key = getMotorKey(id, channel);
  runAsync(
    motor_data_[motor_key], motor_data_[motor_key].recover,
    [driver, channel]() { return driver->recover_motor(channel); });
}

void Cia402System::handleHalt(
  uint id, uint channel, const std::shared_ptr<ros2_canopen::Cia402Driver> & driver)
{
  auto & halt = motor_data_[getMotorKey(id, channel)].halt;
  if (halt.is_commanded()) halt.set_response(driver->halt_motor(channel));
}

}  // namespace canopen_ros2_control

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(canopen_ros2_control::Cia402System, hardware_interface::SystemInterface)
