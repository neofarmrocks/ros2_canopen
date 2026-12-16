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

#include <gtest/gtest.h>
#include <chrono>
#include <lely/ev/loop.hpp>
#include <lely/io2/ctx.hpp>
#include <lely/io2/posix/poll.hpp>
#include <lely/io2/sys/io.hpp>
#include <lely/io2/sys/timer.hpp>
#include <lely/io2/vcan.hpp>

#include "canopen_base_driver/lely_driver_bridge.hpp"

using lely::canopen::NmtCommand;
using lely::canopen::NmtState;

struct TestBridge : ros2_canopen::LelyDriverBridge
{
  using ros2_canopen::LelyDriverBridge::LelyDriverBridge;
  using ros2_canopen::LelyDriverBridge::OnBoot;
  using ros2_canopen::LelyDriverBridge::OnCommand;
  using ros2_canopen::LelyDriverBridge::OnRpdoWrite;
  using ros2_canopen::LelyDriverBridge::OnState;
  using ros2_canopen::LelyDriverBridge::OnSync;
};

// How many times the driver of node 2 resets its communication when the node reports Stopped,
// after the master gave itself this command. The node sends no boot-up. Seen for that long, with
// the supervision that runs at every SYNC.
int resets_of_a_stopped_node(
  NmtCommand master_command, std::chrono::milliseconds duration = std::chrono::milliseconds(200))
{
  lely::io::IoGuard io_guard;
  lely::io::Context ctx;
  lely::io::Poll poll{ctx};
  lely::ev::Loop loop{poll.get_poll()};
  lely::ev::Executor exec{loop.get_executor()};
  lely::io::Timer timer{poll, exec, CLOCK_MONOTONIC};
  lely::io::VirtualCanController ctrl{timer.get_clock()};
  lely::io::VirtualCanChannel chan{ctx, exec};
  lely::io::VirtualCanChannel bus{ctx, exec};
  chan.open(ctrl);
  bus.open(ctrl);
  lely::canopen::AsyncMaster master{timer, chan, "master.dcf", "", 1};
  master.Reset();

  TestBridge driver{exec, master, 2, "drive", "master.dcf", ""};
  driver.set_supervision(std::chrono::milliseconds(0), true);
  driver.GetExecutor().post(
    [&]()
    {
      driver.OnBoot(NmtState::START, 0, "");
      driver.OnRpdoWrite(0x5FFF, 0);  // present: booted and a PDO received, of any object
      driver.OnCommand(master_command);
      driver.OnState(NmtState::STOP);
    });
  for (const auto end = std::chrono::steady_clock::now() + duration;
       std::chrono::steady_clock::now() < end;)
  {
    driver.GetExecutor().post([&]() { driver.OnSync(0, {}); });
    loop.run_for(std::chrono::milliseconds(20));
  }

  int resets = 0;
  can_msg frame = CAN_MSG_INIT;
  std::error_code ec;
  while (bus.read(&frame, nullptr, nullptr, 0, ec) == 1)
  {
    resets += frame.id == 0 && frame.data[0] == static_cast<uint8_t>(NmtCommand::RESET_COMM) &&
              frame.data[1] == 2;
  }
  return resets;
}

TEST(LelyDriverBridgeRecovery, ResetsANodeThatLeftOperational)
{
  EXPECT_EQ(resets_of_a_stopped_node(NmtCommand::START), 1);
}

TEST(LelyDriverBridgeRecovery, LeavesANodeTheMasterStopped)
{
  EXPECT_EQ(resets_of_a_stopped_node(NmtCommand::STOP), 0);
}

TEST(LelyDriverBridgeRecovery, SendsALostResetAgainThreeTimesInAll)
{
  EXPECT_EQ(resets_of_a_stopped_node(NmtCommand::START, std::chrono::milliseconds(2500)), 2);
  EXPECT_EQ(resets_of_a_stopped_node(NmtCommand::START, std::chrono::milliseconds(7000)), 3);
}
