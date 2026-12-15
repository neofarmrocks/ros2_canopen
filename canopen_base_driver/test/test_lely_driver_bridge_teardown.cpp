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
#include <lely/ev/loop.hpp>
#include <lely/io2/ctx.hpp>
#include <lely/io2/posix/poll.hpp>
#include <lely/io2/sys/io.hpp>
#include <lely/io2/sys/timer.hpp>
#include <lely/io2/vcan.hpp>
#include <memory>

#include "canopen_base_driver/lely_driver_bridge.hpp"

struct Master : lely::canopen::AsyncMaster
{
  using lely::canopen::AsyncMaster::AsyncMaster;
  bool has_driver(uint8_t id) const { return find(id) != end(); }
};

// Owned by the test: lely does not free a C++ task it drops.
struct Callback : ev_task
{
  Callback()
  : ev_task EV_TASK_INIT(
      nullptr, [](ev_task * task) noexcept { static_cast<Callback *>(task)->ran = true; })
  {
  }
  bool ran = false;
};

// The release of the driver is queued on the loop while one of its callbacks runs, so it comes
// before the fiber of that callback: the process used to abort in fiber_resume_with().
TEST(LelyDriverBridgeTeardown, ReleasedBeforeTheFiberOfItsLastCallback)
{
  lely::io::IoGuard io_guard;
  lely::io::Context ctx;
  lely::io::Poll poll{ctx};
  lely::ev::Loop loop{poll.get_poll()};
  lely::ev::Executor exec{loop.get_executor()};
  lely::io::Timer timer{poll, exec, CLOCK_MONOTONIC};
  lely::io::VirtualCanController ctrl{timer.get_clock()};
  lely::io::VirtualCanChannel chan{ctx, exec};
  chan.open(ctrl);
  Master master{timer, chan, "master.dcf", "", 1};

  auto driver = ros2_canopen::LelyDriverBridge::create(exec, master, 2, "drive", "master.dcf", "");
  std::weak_ptr<ros2_canopen::LelyDriverBridge> released = driver;
  bool registered_after_release = true;
  Callback after_release;
  driver->GetExecutor().post(
    [&]()
    {
      exec.post(
        [&]()
        {
          auto driver_exec = driver->GetExecutor();
          driver_exec.post(after_release);
          driver.reset();
          registered_after_release = master.has_driver(2);
          exec.post([&]() { ctx.shutdown(); });
        });
    });
  loop.run();

  EXPECT_TRUE(released.expired());
  EXPECT_FALSE(registered_after_release);
  EXPECT_FALSE(after_release.ran);
}
