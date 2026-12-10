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

#ifndef CANOPEN_FAKE_SLAVES__SLAVE_RUNNER_HPP_
#define CANOPEN_FAKE_SLAVES__SLAVE_RUNNER_HPP_

#include <chrono>
#include <cstdint>
#include <string>
#include <thread>
#include <utility>

#include <lely/coapp/slave.hpp>
#include <lely/ev/loop.hpp>
#include <lely/io2/linux/can.hpp>
#include <lely/io2/posix/poll.hpp>
#include <lely/io2/sys/io.hpp>
#include <lely/io2/sys/sigset.hpp>
#include <lely/io2/sys/timer.hpp>

#include "rclcpp/rclcpp.hpp"

namespace ros2_canopen
{
/// A lely slave that sends its boot-up frame 1 s after DelayedReset(), as
/// DelayedBootSlave (which is a CIA402MockSlave).
class DelayedSlave : public lely::canopen::BasicSlave
{
public:
  using lely::canopen::BasicSlave::BasicSlave;

  /// Send the boot-up frame 1 s from now.
  void DelayedReset()
  {
    // Detached like DelayedBootSlave's: a slave destroyed within that second
    // is not a test concern.
    std::thread(
      [this]()
      {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        Reset();
      })
      .detach();
  }
};

/// The lely loop of one slave on a CAN interface, until SIGHUP, SIGINT or
/// SIGTERM; rclcpp is shut down after it. args go to SlaveT's constructor after
/// the timer, the channel, the DCF and the node id. SlaveT has DelayedReset().
template <typename SlaveT, typename... Args>
void run_slave(
  const rclcpp::Logger & logger, const std::string & can_interface, const std::string & dcf,
  uint8_t node_id, Args &&... args)
{
  lely::io::IoGuard io_guard;
  lely::io::Context ctx;
  lely::io::Poll poll(ctx);
  lely::ev::Loop loop(poll.get_poll());
  auto exec = loop.get_executor();
  lely::io::Timer timer(poll, exec, CLOCK_MONOTONIC);
  lely::io::CanController ctrl(can_interface.c_str());
  lely::io::CanChannel chan(poll, exec);
  chan.open(ctrl);
  lely::io::SignalSet sigset(poll, exec);
  sigset.insert(SIGHUP);
  sigset.insert(SIGINT);
  sigset.insert(SIGTERM);
  sigset.submit_wait(
    [&](int /*signo*/)
    {
      // A repeated signal terminates immediately.
      sigset.clear();
      ctx.shutdown();
    });
  SlaveT slave(timer, chan, dcf, node_id, std::forward<Args>(args)...);
  RCLCPP_INFO(logger, "Created slave for node_id %d.", node_id);
  slave.DelayedReset();
  loop.run();
  ctx.shutdown();
  RCLCPP_INFO(logger, "Stopped CANopen Event Loop.");
  rclcpp::shutdown();
}
}  // namespace ros2_canopen

#endif  // CANOPEN_FAKE_SLAVES__SLAVE_RUNNER_HPP_
