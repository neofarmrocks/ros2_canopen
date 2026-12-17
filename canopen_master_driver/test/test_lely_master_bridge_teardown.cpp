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
#include <algorithm>
#include <iterator>
#include <lely/can/net.hpp>
#include <lely/co/dev.hpp>
#include <lely/co/obj.hpp>
#include <lely/ev/loop.hpp>
#include <lely/io2/ctx.hpp>
#include <lely/io2/posix/poll.hpp>
#include <lely/io2/sys/io.hpp>
#include <lely/io2/sys/timer.hpp>
#include <lely/io2/vcan.hpp>
#include <memory>
#include <vector>

#include "canopen_master_driver/lely_master_bridge.hpp"

namespace
{
constexpr uint8_t kSlave = 2;
constexpr uint32_t kVendorId = 0x360;  // 1F85:02 in master.dcf

struct Master : ros2_canopen::LelyMasterBridge
{
  using ros2_canopen::LelyMasterBridge::LelyMasterBridge;

  can_net_t * can() const { return reinterpret_cast<can_net_t *>(net()); }

  void set(uint16_t idx, uint8_t subidx, uint32_t value)
  {
    co_dev_set_val_u32(reinterpret_cast<co_dev_t *>(dev()), idx, subidx, value);
  }

  void add_u32(uint16_t idx, uint8_t subidx, uint32_t value)
  {
    co_obj_t * const obj = co_obj_create(idx);
    co_dev_insert_obj(reinterpret_cast<co_dev_t *>(dev()), obj);
    co_obj_insert_sub(obj, co_sub_create(subidx, CO_DEFTYPE_UNSIGNED32));
    set(idx, subidx, value);
  }

  void set_u8(uint16_t idx, uint8_t subidx, uint8_t value)
  {
    co_dev_set_val_u8(reinterpret_cast<co_dev_t *>(dev()), idx, subidx, value);
  }
};

class LelyMasterBridgeTeardown : public testing::Test
{
protected:
  void SetUp() override
  {
    chan.open(ctrl);
    master = std::make_unique<Master>(exec, timer, chan, "master.dcf", "", 1);
    can_net_set_send_func(
      master->can(),
      [](const can_msg * msg, void * data)
      {
        static_cast<std::vector<can_msg> *>(data)->push_back(*msg);
        return 0;
      },
      &sent);
    master->Reset();
  }

  // Index of the SDO request the master last sent to the slave.
  uint16_t requested() const
  {
    for (auto msg = sent.rbegin(); msg != sent.rend(); ++msg)
    {
      if (msg->id == 0x600u + kSlave) return msg->data[1] | msg->data[2] << 8;
    }
    return 0;
  }

  void answer_upload(uint16_t idx, uint8_t subidx, uint32_t value)
  {
    can_msg msg = CAN_MSG_INIT;
    msg.id = 0x580 + kSlave;
    msg.len = 8;
    const uint8_t data[] = {
      0x43,
      static_cast<uint8_t>(idx),
      static_cast<uint8_t>(idx >> 8),
      subidx,
      static_cast<uint8_t>(value),
      static_cast<uint8_t>(value >> 8),
      static_cast<uint8_t>(value >> 16),
      static_cast<uint8_t>(value >> 24)};
    std::copy(std::begin(data), std::end(data), msg.data);
    can_net_recv(master->can(), &msg);
  }

  // The slave must not be started by a master that goes away.
  bool started() const
  {
    for (const auto & msg : sent)
    {
      if (msg.id == 0 && msg.data[0] == 0x01 && msg.data[1] == kSlave) return true;
    }
    return false;
  }

  lely::io::IoGuard io_guard;
  lely::io::Context ctx;
  lely::io::Poll poll{ctx};
  lely::ev::Loop loop{poll.get_poll()};
  lely::ev::Executor exec{loop.get_executor()};
  lely::io::Timer timer{poll, exec, CLOCK_MONOTONIC};
  lely::io::VirtualCanController ctrl{timer.get_clock()};
  lely::io::VirtualCanChannel chan{ctx, exec};
  std::vector<can_msg> sent;
  std::unique_ptr<Master> master;
};
}  // namespace

// lely aborts the pending SDO request while it frees the boot or configuration process that
// waits for it, and that abort frees the process again: double free or segmentation fault.
TEST_F(LelyMasterBridgeTeardown, WhileASlaveBoots)
{
  master->Boot(kSlave);
  answer_upload(0x1000, 0, 0);
  ASSERT_EQ(requested(), 0x1018);

  master.reset();

  EXPECT_FALSE(started());
}

TEST_F(LelyMasterBridgeTeardown, WhileASlaveIsConfigured)
{
  master->set(0x1F81, kSlave, 0x85);  // in the network, booted, restored before its configuration
  master->set_u8(0x1F8A, kSlave, 1);
  master->Boot(kSlave);
  answer_upload(0x1000, 0, 0);
  answer_upload(0x1018, 1, kVendorId);
  ASSERT_EQ(requested(), 0x1011);

  master.reset();

  EXPECT_FALSE(started());
}

// A refused read of the configuration date does not end the boot: lely goes on and starts the
// slave.
TEST_F(LelyMasterBridgeTeardown, WhileTheConfigurationDateIsRead)
{
  master->add_u32(0x1F26, kSlave, 1);
  master->add_u32(0x1F27, kSlave, 1);
  master->Boot(kSlave);
  answer_upload(0x1000, 0, 0);
  answer_upload(0x1018, 1, kVendorId);
  ASSERT_EQ(requested(), 0x1020);

  master.reset();

  EXPECT_FALSE(started());
}
