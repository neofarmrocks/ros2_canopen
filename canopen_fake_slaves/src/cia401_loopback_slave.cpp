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

// A CiA 401 io slave that loops its outputs back: a write to a digital output
// block (0x6200:n) shows on the digital input block of the same number
// (0x6000:n), an analogue output (0x6411:n) on the analogue input (0x6401:n).
// Same parameters as cia402_slave_node; config/cia401_slave.eds is a matching
// dictionary. Every object access runs on the lely loop thread.

#include <cstdio>
#include <exception>
#include <memory>
#include <string>

#include "canopen_fake_slaves/base_slave.hpp"
#include "canopen_fake_slaves/slave_runner.hpp"
#include "rclcpp/rclcpp.hpp"

namespace ros2_canopen
{
class LoopbackSlave : public DelayedSlave
{
public:
  LoopbackSlave(
    lely::io::TimerBase & timer, lely::io::CanChannelBase & chan, const std::string & dcf_txt,
    uint8_t id)
  : DelayedSlave(timer, chan, dcf_txt, "", id)
  {
  }

protected:
  static constexpr uint16_t kDigitalInputs = 0x6000;
  static constexpr uint16_t kDigitalOutputs = 0x6200;
  static constexpr uint16_t kAnalogueInputs = 0x6401;
  static constexpr uint16_t kAnalogueOutputs = 0x6411;

  void OnWrite(uint16_t idx, uint8_t subidx) noexcept override
  {
    if (subidx == 0)
    {
      return;
    }
    try
    {
      if (idx == kDigitalOutputs)
      {
        (*this)[kDigitalInputs][subidx] = static_cast<uint8_t>((*this)[kDigitalOutputs][subidx]);
      }
      else if (idx == kAnalogueOutputs)
      {
        (*this)[kAnalogueInputs][subidx] = static_cast<int16_t>((*this)[kAnalogueOutputs][subidx]);
      }
    }
    catch (const std::exception & e)
    {
      std::fprintf(stderr, "loopback of 0x%04X:%u failed: %s\n", idx, subidx, e.what());
    }
  }
};

class Cia401LoopbackSlave : public BaseSlave
{
public:
  explicit Cia401LoopbackSlave(const std::string & node_name) : BaseSlave(node_name) {}

  void run() override
  {
    run_slave<LoopbackSlave>(
      get_logger(), can_interface_name_, slave_config_, static_cast<uint8_t>(node_id_));
  }
};
}  // namespace ros2_canopen

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::executors::SingleThreadedExecutor executor;
  auto slave = std::make_shared<ros2_canopen::Cia401LoopbackSlave>("cia401_loopback_slave");
  executor.add_node(slave->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
