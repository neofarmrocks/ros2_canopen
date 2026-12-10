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

// A CiA 402 slave that homes on its current position (HomeInPlaceSlave), with
// the parameters of cia402_slave_node plus a string parameter homing_outcome:
// attain (default), error or silent, settable at run time.

#include <atomic>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "canopen_fake_slaves/base_slave.hpp"
#include "canopen_fake_slaves/home_in_place_slave.hpp"
#include "rclcpp/rclcpp.hpp"

namespace ros2_canopen
{
class HomeInPlaceSlaveNode : public BaseSlave
{
public:
  explicit HomeInPlaceSlaveNode(const std::string & node_name) : BaseSlave(node_name)
  {
    HomingOutcome outcome = HomingOutcome::Attain;
    if (!parse_homing_outcome(declare_parameter("homing_outcome", "attain"), outcome))
    {
      throw std::invalid_argument("homing_outcome must be attain, error or silent");
    }
    outcome_.store(outcome);
    callback_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & parameters)
      {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & parameter : parameters)
        {
          if (parameter.get_name() != "homing_outcome")
          {
            continue;
          }
          HomingOutcome value = HomingOutcome::Attain;
          if (
            parameter.get_type() != rclcpp::ParameterType::PARAMETER_STRING ||
            !parse_homing_outcome(parameter.as_string(), value))
          {
            result.successful = false;
            result.reason = "homing_outcome must be attain, error or silent";
            return result;
          }
          outcome_.store(value);
        }
        return result;
      });
  }

  void run() override
  {
    run_slave<HomeInPlaceSlave>(
      get_logger(), can_interface_name_, slave_config_, static_cast<uint8_t>(node_id_), outcome_);
  }

private:
  std::atomic<HomingOutcome> outcome_{HomingOutcome::Attain};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr callback_;
};
}  // namespace ros2_canopen

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::executors::SingleThreadedExecutor executor;
  auto slave = std::make_shared<ros2_canopen::HomeInPlaceSlaveNode>("home_in_place_slave");
  executor.add_node(slave->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
