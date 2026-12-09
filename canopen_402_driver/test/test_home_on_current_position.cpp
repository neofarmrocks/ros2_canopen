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

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "canopen_402_driver/home_on_current_position.hpp"

using ros2_canopen::cia402::HomeOnCurrentPosition;
using ros2_canopen::cia402::HomingInput;
using ros2_canopen::cia402::HomingOutput;
using ros2_canopen::cia402::HomingResult;

namespace
{
constexpr uint16_t kOperationEnabled = 0x0027;
constexpr uint16_t kSwitchedOn = 0x0023;
constexpr uint16_t kFault = 0x0008;
constexpr uint16_t kAttained = 1U << 12;
constexpr uint16_t kHomingError = 1U << 13;
constexpr uint32_t kModeSwitchCycles = 100;
constexpr uint32_t kHomingCycles = 200;
constexpr int8_t kProfilePosition = 1;
constexpr int8_t kHoming = 6;

/// One homing driven step by step; each helper leaves the inputs as set.
struct Rig
{
  HomeOnCurrentPosition homing;
  HomingInput in{};

  explicit Rig(uint32_t save_cycles = 0)
  : homing{kModeSwitchCycles, kHomingCycles, kProfilePosition, save_cycles}
  {
    in.statusword = kOperationEnabled;
    in.mode_display = kProfilePosition;
  }

  HomingOutput step() { return homing.step(in); }

  /// The request step: write_objects.
  HomingOutput request()
  {
    ++in.request_count;
    return step();
  }

  /// Writes confirmed: the first mode 6 step.
  HomingOutput to_homing()
  {
    request();
    in.objects_written = true;
    return step();
  }

  /// Mode 6 reached: the first start_bit step.
  HomingOutput to_started()
  {
    to_homing();
    in.mode_display = kHoming;
    return step();
  }

  /// Steps until the result leaves Running; returns that step.
  HomingOutput run_out()
  {
    HomingOutput out = step();
    for (int i = 0; out.result == HomingResult::Running && i < 10000; ++i)
    {
      out = step();
    }
    return out;
  }
};

/// Drives a rig to the step where a homing ends.
struct Exit
{
  std::string name;
  HomingResult result;
  std::function<HomingOutput(Rig &)> drive;
};

std::vector<Exit> exits()
{
  return {
    {"sdo_failure", HomingResult::Error,
     [](Rig & r)
     {
       r.request();
       r.in.objects_failed = true;
       return r.step();
     }},
    {"sdo_timeout", HomingResult::Timeout,
     [](Rig & r)
     {
       r.request();
       return r.run_out();
     }},
    {"mode_switch_timeout", HomingResult::Timeout,
     [](Rig & r)
     {
       r.to_homing();
       return r.run_out();
     }},
    {"disabled_in_write", HomingResult::Error,
     [](Rig & r)
     {
       r.request();
       r.in.statusword = kSwitchedOn;
       return r.step();
     }},
    {"disabled_in_to_homing", HomingResult::Error,
     [](Rig & r)
     {
       r.to_homing();
       r.in.statusword = kSwitchedOn;
       return r.step();
     }},
    {"attained", HomingResult::Attained,
     [](Rig & r)
     {
       r.to_started();
       r.in.statusword = kOperationEnabled | kAttained;
       return r.step();
     }},
    {"error", HomingResult::Error,
     [](Rig & r)
     {
       r.to_started();
       r.in.statusword = kOperationEnabled | kHomingError;
       return r.step();
     }},
    {"timeout", HomingResult::Timeout,
     [](Rig & r)
     {
       r.to_started();
       return r.run_out();
     }},
    {"fault", HomingResult::Error,
     [](Rig & r)
     {
       r.to_started();
       r.in.statusword = kFault;
       return r.step();
     }},
    {"device_lost", HomingResult::Error,
     [](Rig & r)
     {
       r.to_started();
       r.in.statusword = 0;
       return r.step();
     }},
  };
}
}  // namespace

TEST(HomeOnCurrentPosition, AttainedBitEndsHoming)
{
  Rig r;
  r.to_started();
  r.in.statusword = kOperationEnabled | kAttained;
  HomingOutput out = r.step();
  EXPECT_EQ(out.result, HomingResult::Attained);
  EXPECT_FALSE(out.start_bit);
  r.in.mode_display = kProfilePosition;
  out = r.step();
  EXPECT_EQ(out.result, HomingResult::Attained);
  EXPECT_EQ(out.done_count, 1U);
  EXPECT_FALSE(out.start_bit);
  EXPECT_FALSE(out.active);
}

TEST(HomeOnCurrentPosition, IgnoresBitsSampledBeforeTheRisingEdge)
{
  Rig r;
  r.to_homing();
  r.in.mode_display = kHoming;
  r.in.statusword = kOperationEnabled | kAttained;  // left over from a previous homing
  HomingOutput out = r.step();                      // first start_bit step
  EXPECT_EQ(out.result, HomingResult::Running);
  EXPECT_TRUE(out.start_bit);
  // Accepted exposure: if the edge lands one SYNC late, the stale bit 12 still
  // reads as Attained on the next step. Kept for ROS 1 and upstream parity,
  // because a method 35/37 homing can finish within one SYNC and a "bit 12 seen
  // low" gate could time out every real homing. The caller's position check
  // after Attained catches it; still to confirm on the bench.
  EXPECT_EQ(r.step().result, HomingResult::Attained);
}

TEST(HomeOnCurrentPosition, ErrorBitWinsOverAttained)
{
  Rig r;
  r.to_started();
  r.in.statusword = kOperationEnabled | kAttained | kHomingError;
  EXPECT_EQ(r.step().result, HomingResult::Error);
}

TEST(HomeOnCurrentPosition, TimesOutWithoutAttained)
{
  Rig r;
  HomingOutput out = r.to_started();  // step 1
  ASSERT_TRUE(out.start_bit);
  for (uint32_t i = 2; i <= kHomingCycles; ++i)
  {
    out = r.step();
    ASSERT_EQ(out.result, HomingResult::Running) << "step " << i;
    ASSERT_TRUE(out.start_bit) << "step " << i;
  }
  out = r.step();  // step 201
  EXPECT_EQ(out.result, HomingResult::Timeout);
  EXPECT_FALSE(out.start_bit);
}

TEST(HomeOnCurrentPosition, WritesObjectsBeforeModeAndRisingEdge)
{
  Rig r;
  HomingOutput out = r.request();
  EXPECT_TRUE(out.write_objects);
  EXPECT_FALSE(out.active);
  EXPECT_FALSE(out.start_bit);
  EXPECT_EQ(out.result, HomingResult::Running);

  for (int i = 0; i < 3; ++i)
  {  // writes in flight
    out = r.step();
    EXPECT_FALSE(out.write_objects);
    EXPECT_FALSE(out.active);
    EXPECT_FALSE(out.start_bit);
  }

  r.in.objects_written = true;
  for (int i = 0; i < 3; ++i)
  {  // mode switch in flight
    out = r.step();
    EXPECT_FALSE(out.write_objects);
    EXPECT_TRUE(out.active);
    EXPECT_EQ(out.mode, kHoming);
    EXPECT_FALSE(out.start_bit);
  }

  r.in.mode_display = kHoming;
  out = r.step();
  EXPECT_FALSE(out.write_objects);
  EXPECT_TRUE(out.active);
  EXPECT_EQ(out.mode, kHoming);
  EXPECT_TRUE(out.start_bit);
  EXPECT_EQ(out.result, HomingResult::Running);
}

TEST(HomeOnCurrentPosition, StartBitReleasedOnEveryExit)
{
  for (const Exit & e : exits())
  {
    Rig r;
    const HomingOutput out = e.drive(r);
    EXPECT_EQ(out.result, e.result) << e.name;
    EXPECT_FALSE(out.start_bit) << e.name;
    EXPECT_TRUE(out.active) << e.name;
    EXPECT_EQ(out.mode, kProfilePosition) << e.name;
  }
}

TEST(HomeOnCurrentPosition, ReturnsToProfilePositionOnEveryExit)
{
  for (const Exit & e : exits())
  {
    Rig r;
    e.drive(r);
    r.in.mode_display = kHoming;  // the drive still reports homing
    for (int i = 0; i < 5; ++i)
    {
      const HomingOutput out = r.step();
      EXPECT_TRUE(out.active) << e.name;
      EXPECT_EQ(out.mode, kProfilePosition) << e.name;
      EXPECT_FALSE(out.start_bit) << e.name;
      EXPECT_EQ(out.result, e.result) << e.name;
      EXPECT_EQ(out.done_count, 0U) << e.name;
    }
    r.in.mode_display = kProfilePosition;
    HomingOutput out = r.step();
    EXPECT_FALSE(out.active) << e.name;
    EXPECT_FALSE(out.start_bit) << e.name;
    EXPECT_EQ(out.result, e.result) << e.name;
    EXPECT_EQ(out.done_count, 1U) << e.name;
    out = r.step();  // Idle holds the result
    EXPECT_FALSE(out.active) << e.name;
    EXPECT_EQ(out.result, e.result) << e.name;
    EXPECT_EQ(out.done_count, 1U) << e.name;
  }
}

TEST(HomeOnCurrentPosition, ReleaseOverBudgetStillEnds)
{
  Rig r;
  r.to_started();
  r.in.statusword = kOperationEnabled | kAttained;
  r.step();  // exit: Release step 1, mode_display stays 6
  uint32_t steps = 1;
  HomingOutput out = r.step();
  while (out.active && steps < 10000)
  {
    out = r.step();
    ++steps;
  }
  // Release steps 1..kModeSwitchCycles are active; the next one ends it.
  EXPECT_EQ(steps, kModeSwitchCycles);
  EXPECT_EQ(out.result, HomingResult::Attained);
  EXPECT_EQ(out.done_count, 1U);
}

TEST(HomeOnCurrentPosition, RefusedWhenNotOperationEnabled)
{
  Rig r;
  r.in.statusword = kSwitchedOn;
  HomingOutput out = r.request();
  EXPECT_EQ(out.result, HomingResult::Refused);
  EXPECT_EQ(out.done_count, 1U);
  EXPECT_FALSE(out.active);
  EXPECT_FALSE(out.write_objects);
  for (int i = 0; i < 3; ++i)
  {
    out = r.step();
    EXPECT_EQ(out.result, HomingResult::Refused);
    EXPECT_EQ(out.done_count, 1U);
    EXPECT_FALSE(out.active);
    EXPECT_FALSE(out.write_objects);
  }
}

TEST(HomeOnCurrentPosition, SdoFailureIsError)
{
  Rig r;
  r.request();
  r.in.objects_failed = true;
  HomingOutput out = r.step();
  EXPECT_EQ(out.result, HomingResult::Error);
  for (int i = 0; i < 5 && out.active; ++i)
  {
    EXPECT_NE(out.mode, kHoming);
    out = r.step();
  }
  EXPECT_FALSE(out.active);
  EXPECT_EQ(out.done_count, 1U);
  EXPECT_EQ(out.result, HomingResult::Error);
}

TEST(HomeOnCurrentPosition, RequestWhileRunningIsIgnored)
{
  Rig r;
  r.to_started();
  ++r.in.request_count;
  HomingOutput out = r.step();
  EXPECT_EQ(out.result, HomingResult::Running);
  EXPECT_TRUE(out.start_bit);
  EXPECT_FALSE(out.write_objects);

  r.in.statusword = kOperationEnabled | kAttained;
  r.step();
  r.in.mode_display = kProfilePosition;
  out = r.step();
  EXPECT_EQ(out.done_count, 1U);
  for (int i = 0; i < 3; ++i)
  {
    out = r.step();
    EXPECT_FALSE(out.active);
    EXPECT_FALSE(out.write_objects);
    EXPECT_EQ(out.result, HomingResult::Attained);
    EXPECT_EQ(out.done_count, 1U);
  }
}

TEST(HomeOnCurrentPosition, ModeSwitchTimesOut)
{
  Rig r;
  HomingOutput out = r.to_homing();  // step 1 of the mode switch
  for (uint32_t i = 2; i <= kModeSwitchCycles; ++i)
  {
    out = r.step();
    ASSERT_EQ(out.result, HomingResult::Running) << "step " << i;
    ASSERT_EQ(out.mode, kHoming) << "step " << i;
    ASSERT_FALSE(out.start_bit) << "step " << i;
  }
  out = r.step();
  EXPECT_EQ(out.result, HomingResult::Timeout);
  EXPECT_EQ(out.mode, kProfilePosition);
  EXPECT_FALSE(out.start_bit);
  out = r.step();  // mode_display already 1: Release ends
  EXPECT_FALSE(out.active);
  EXPECT_EQ(out.done_count, 1U);
  EXPECT_EQ(out.result, HomingResult::Timeout);
}

TEST(HomeOnCurrentPosition, SecondRequestHomesAgain)
{
  Rig r;
  r.to_started();
  r.in.statusword = kOperationEnabled | kAttained;
  r.step();
  r.in.mode_display = kProfilePosition;
  r.step();
  r.in.statusword = kOperationEnabled;
  r.in.objects_written = false;
  HomingOutput out = r.request();
  EXPECT_TRUE(out.write_objects);
  EXPECT_EQ(out.result, HomingResult::Running);
  EXPECT_EQ(out.done_count, 1U);
}

namespace
{
constexpr uint32_t kSaveCycles = 50;

/// A rig whose homing stores the parameters after an attained homing.
struct SaveRig : Rig
{
  SaveRig() : Rig(kSaveCycles) {}

  /// Attained, then back in profile position: the step that asks for the save.
  HomingOutput to_save()
  {
    to_started();
    in.statusword = kOperationEnabled | kAttained;
    const auto attained = step();
    EXPECT_EQ(attained.result, HomingResult::Running);  // not attained before the save
    in.mode_display = kProfilePosition;
    in.objects_written = false;  // the bus clears both flags on submit
    return step();
  }
};
}  // namespace

TEST(HomeOnCurrentPosition, SaveConfirmsAttained)
{
  SaveRig r;
  const auto save = r.to_save();
  EXPECT_TRUE(save.write_save);
  EXPECT_FALSE(save.active);  // back in return mode, the bus drives the axis
  EXPECT_EQ(save.result, HomingResult::Running);
  EXPECT_EQ(save.done_count, 0U);
  const auto waiting = r.step();
  EXPECT_FALSE(waiting.write_save);
  EXPECT_EQ(waiting.result, HomingResult::Running);
  r.in.objects_written = true;
  const auto done = r.step();
  EXPECT_EQ(done.result, HomingResult::Attained);
  EXPECT_EQ(done.done_count, 1U);
}

TEST(HomeOnCurrentPosition, SaveFailureIsError)
{
  SaveRig r;
  r.to_save();
  r.in.objects_failed = true;
  const auto done = r.step();
  EXPECT_EQ(done.result, HomingResult::Error);
  EXPECT_EQ(done.done_count, 1U);
}

TEST(HomeOnCurrentPosition, SaveOverBudgetIsTimeout)
{
  SaveRig r;
  r.to_save();
  for (uint32_t i = 1; i < kSaveCycles; ++i)
  {
    ASSERT_EQ(r.step().result, HomingResult::Running) << i;
  }
  const auto done = r.step();
  EXPECT_EQ(done.result, HomingResult::Timeout);
  EXPECT_EQ(done.done_count, 1U);
}

TEST(HomeOnCurrentPosition, OnlyAnAttainedHomingIsSaved)
{
  for (const auto & exit : exits())
  {
    if (exit.result == HomingResult::Attained)
    {
      continue;
    }
    SaveRig r;
    exit.drive(r);
    r.in.mode_display = kProfilePosition;
    const auto out = r.run_out();
    EXPECT_FALSE(out.write_save) << exit.name;
    EXPECT_EQ(out.result, exit.result) << exit.name;
  }
}

TEST(HomeOnCurrentPosition, NoSaveByDefault)
{
  Rig r;
  r.to_started();
  r.in.statusword = kOperationEnabled | kAttained;
  EXPECT_EQ(r.step().result, HomingResult::Attained);
  r.in.mode_display = kProfilePosition;
  const auto out = r.step();
  EXPECT_FALSE(out.write_save);
  EXPECT_EQ(out.done_count, 1U);
}

TEST(HomeRequests, EveryRequestIsForwardedOrCountedRefused)
{
  ros2_canopen::cia402::HomeRequests requests(7);  // a count left by an earlier session
  EXPECT_EQ(requests.step(7, false, false), 0U);
  EXPECT_EQ(requests.done_count(0), 7U);
  EXPECT_EQ(requests.step(8, false, false), 1U);  // forwarded
  EXPECT_FALSE(requests.refused());
  // A duplicate while it runs: counted refused, the running result still shows.
  EXPECT_EQ(requests.step(9, false, true), 1U);
  EXPECT_FALSE(requests.refused());
  EXPECT_EQ(requests.done_count(0), 8U);
  // Blocked by the bus (disarmed, commanded, grouped): refused, and shown so.
  EXPECT_EQ(requests.step(10, true, false), 1U);
  EXPECT_TRUE(requests.refused());
  EXPECT_EQ(requests.done_count(1), 10U);
  // Three edges between two SYNCs start one homing, two count as refused.
  EXPECT_EQ(requests.step(13, false, false), 2U);
  EXPECT_FALSE(requests.refused());
  EXPECT_EQ(requests.done_count(2), 13U);
}
