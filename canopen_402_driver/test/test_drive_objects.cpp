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

#include <cmath>
#include <cstdint>
#include <limits>

#include "canopen_402_driver/drive_objects.hpp"

using ros2_canopen::cia402::FaultCodeReader;
using ros2_canopen::cia402::StoConfig;
using ros2_canopen::cia402::StoMonitor;
using ros2_canopen::cia402::TorqueLimitConfig;
using ros2_canopen::cia402::TorqueLimitWriter;
using Event = StoMonitor::Event;

namespace
{
// The ACU: P.277 (0x2115), STOA and STOB inputs missing, path faults above.
StoConfig acu_sto(bool reset_on_release = false)
{
  StoConfig c;
  c.index = 0x2115;
  c.mask = 0x3;
  c.fault_mask = 0xFC;
  c.reset_on_release = reset_on_release;
  c.period_cycles = 3;
  return c;
}

// The ACU: P.730 (0x22DA:5), 0.01 % of the rated torque, 3820 mN·m on the bench.
TorqueLimitConfig acu_limit()
{
  TorqueLimitConfig c;
  c.index = 0x22DA;
  c.sub_index = 5;
  c.full_scale = 10000;
  c.max = 65000;
  c.rated_torque = 3820;
  return c;
}

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
}  // namespace

TEST(StoMonitor, PollsEveryPeriodOneReadAtATimeOnlyWhilePresent)
{
  StoMonitor sto(acu_sto());
  EXPECT_FALSE(sto.poll(true));
  EXPECT_FALSE(sto.poll(true));
  EXPECT_TRUE(sto.poll(true));
  for (int k = 0; k < 10; ++k) EXPECT_FALSE(sto.poll(true)) << "a read is in flight";
  sto.on_read(true, 0);
  EXPECT_FALSE(sto.poll(true));
  EXPECT_FALSE(sto.poll(false)) << "absent: no read, and no count";
  EXPECT_FALSE(sto.poll(false));
  EXPECT_FALSE(sto.poll(true));
  EXPECT_TRUE(sto.poll(true));
}

TEST(StoMonitor, UnconfiguredNeverPolls)
{
  StoMonitor sto(StoConfig{});
  for (int k = 0; k < 100; ++k) EXPECT_FALSE(sto.poll(true));
  EXPECT_FALSE(sto.active());
}

TEST(StoMonitor, MaskAndPathFaultReadAsActive)
{
  StoMonitor sto(acu_sto());
  EXPECT_EQ(sto.on_read(true, 0x0), Event::None);
  EXPECT_FALSE(sto.active());
  EXPECT_EQ(sto.on_read(true, 0x1), Event::None) << "one input missing is not STO";
  EXPECT_FALSE(sto.active());
  EXPECT_EQ(sto.on_read(true, 0x3), Event::Active);
  EXPECT_TRUE(sto.active());
  EXPECT_EQ(sto.on_read(true, 0x0), Event::Released);
  EXPECT_FALSE(sto.active());
  EXPECT_EQ(sto.on_read(true, 0x40), Event::PathFault);
  EXPECT_TRUE(sto.active());
}

TEST(StoMonitor, ActiveLowReadsTheMaskCleared)
{
  auto c = acu_sto();
  c.fault_mask = 0;
  c.active_low = true;
  StoMonitor sto(c);
  EXPECT_EQ(sto.on_read(true, 0x3), Event::None);
  EXPECT_FALSE(sto.active());
  EXPECT_EQ(sto.on_read(true, 0x2), Event::Active);
  EXPECT_TRUE(sto.active());
}

TEST(StoMonitor, AFailedReadKeepsTheStateAndReportsOncePerStreak)
{
  StoMonitor sto(acu_sto());
  sto.on_read(true, 0x3);
  EXPECT_EQ(sto.on_read(false, 0), Event::ReadFailed);
  EXPECT_EQ(sto.on_read(false, 0), Event::None);
  EXPECT_TRUE(sto.active());
  sto.on_read(true, 0x3);
  EXPECT_EQ(sto.on_read(false, 0), Event::ReadFailed);
}

TEST(StoMonitor, ResetOnReleaseOnceEnableIsWantedOnAnArmedDrive)
{
  StoMonitor sto(acu_sto(true));
  sto.on_read(true, 0x3);
  EXPECT_FALSE(sto.take_fault_reset(true, true)) << "still active";
  sto.on_read(true, 0x0);
  EXPECT_FALSE(sto.take_fault_reset(false, true)) << "enable not wanted";
  EXPECT_FALSE(sto.take_fault_reset(true, false)) << "disarmed";
  EXPECT_TRUE(sto.take_fault_reset(true, true));
  EXPECT_FALSE(sto.take_fault_reset(true, true)) << "one reset per release";
}

TEST(StoMonitor, NoResetOnReleaseByDefault)
{
  StoMonitor sto(acu_sto());
  sto.on_read(true, 0x3);
  sto.on_read(true, 0x0);
  EXPECT_FALSE(sto.take_fault_reset(true, true));
}

TEST(TorqueLimitWriter, ScalesNewtonMetresToTheObject)
{
  TorqueLimitWriter w(acu_limit());
  EXPECT_EQ(w.value(3.82), 10000);  // the rated torque
  EXPECT_EQ(w.value(1.91), 5000);
  EXPECT_EQ(w.value(-1.0), 0);
  EXPECT_EQ(w.value(1000.0), 65000) << "clamped to max";
  EXPECT_EQ(w.value(kNaN), 65000) << "no limit commanded";
  EXPECT_EQ(w.value(std::numeric_limits<double>::infinity()), 65000);
}

TEST(TorqueLimitWriter, UncommandedWritesTheFallback)
{
  auto c = acu_limit();
  c.fallback = 1.91;
  TorqueLimitWriter w(c);
  EXPECT_EQ(w.value(kNaN), 5000);
  EXPECT_EQ(w.value(3.82), 10000) << "a command overrides it";
}

TEST(TorqueLimitWriter, WritesOnChangeOneAtATime)
{
  TorqueLimitWriter w(acu_limit());
  auto v = w.step(true, kNaN);
  ASSERT_TRUE(v);
  EXPECT_EQ(*v, 65000) << "the stored limit is replaced at once";
  const auto g = w.generation();
  EXPECT_FALSE(w.step(true, 1.91)) << "a write is in flight";
  w.on_written(g, *v);
  v = w.step(true, 1.91);
  ASSERT_TRUE(v);
  EXPECT_EQ(*v, 5000);
  w.on_written(w.generation(), *v);
  EXPECT_FALSE(w.step(true, 1.91)) << "unchanged";
}

TEST(TorqueLimitWriter, WritesAgainAfterALoss)
{
  TorqueLimitWriter w(acu_limit());
  auto v = w.step(true, 1.91);
  const auto stale = w.generation();
  EXPECT_FALSE(w.step(false, 1.91));
  w.on_written(stale, *v);  // answered after the loss: ignored
  v = w.step(true, 1.91);
  ASSERT_TRUE(v) << "a rebooted drive reloaded its stored limit";
  EXPECT_EQ(*v, 5000);
}

TEST(TorqueLimitWriter, UnconfiguredNeverWrites)
{
  TorqueLimitWriter w(TorqueLimitConfig{});
  EXPECT_FALSE(w.step(true, 1.0));
}

TEST(FaultCodeReader, ReadsOncePerEntryIntoFault)
{
  FaultCodeReader r;
  EXPECT_FALSE(r.step(false));
  const auto g = r.step(true);
  ASSERT_TRUE(g) << "found in Fault: read";
  EXPECT_FALSE(r.step(true)) << "still in Fault: no second read";
  EXPECT_EQ(r.cia(), 0u) << "unread";
  r.on_read(*g, false, true, 0x1000);
  r.on_read(*g, true, true, 0x2025);
  EXPECT_EQ(r.cia(), 0x1000u);
  EXPECT_EQ(r.manufacturer(), 0x2025u);
  EXPECT_FALSE(r.step(false));
  EXPECT_EQ(r.cia(), 0u) << "cleared out of Fault";
  EXPECT_EQ(r.manufacturer(), 0u);
  EXPECT_TRUE(r.step(true)) << "a new fault: read again";
}

TEST(FaultCodeReader, IgnoresAFailedReadAndOneOfAnEarlierFault)
{
  FaultCodeReader r;
  const auto stale = r.step(true);
  r.step(false);
  const auto g = r.step(true);
  r.on_read(*stale, false, true, 0x2310);
  EXPECT_EQ(r.cia(), 0u) << "answer of the fault before";
  r.on_read(*g, false, false, 0x2310);
  EXPECT_EQ(r.cia(), 0u) << "failed read";
  r.on_read(*g, false, true, 0x8100);
  EXPECT_EQ(r.cia(), 0x8100u);
}
