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
#include <utility>

#include "canopen_402_driver/cia402_axis.hpp"

using ros2_canopen::cia402::Cia402Axis;
using ros2_canopen::cia402::Cia402Input;
using ros2_canopen::cia402::Cia402Mode;
using ros2_canopen::cia402::Cia402State;
using ros2_canopen::cia402::decode_statusword;

namespace
{
constexpr uint16_t kSwitchOnDisabled = 0x0040;
constexpr uint16_t kReadyToSwitchOn = 0x0021;
constexpr uint16_t kSwitchedOn = 0x0023;
constexpr uint16_t kOperationEnabled = 0x0027;
constexpr uint16_t kFault = 0x0008;
constexpr uint16_t kTargetReached = 1U << 10;
constexpr uint16_t kSetpointAck = 1U << 12;
constexpr uint16_t kFollowingError = 1U << 13;

Cia402Input wanting_enabled(uint16_t statusword, int32_t actual = 0)
{
  Cia402Input in;
  in.statusword = statusword;
  in.actual_position = actual;
  in.armed = true;
  in.enable = true;
  return in;
}
}  // namespace

TEST(Cia402, DecodesStandardStatewords)
{
  EXPECT_EQ(decode_statusword(0x0000), Cia402State::NotReadyToSwitchOn);
  EXPECT_EQ(decode_statusword(kSwitchOnDisabled), Cia402State::SwitchOnDisabled);
  EXPECT_EQ(decode_statusword(kReadyToSwitchOn), Cia402State::ReadyToSwitchOn);
  EXPECT_EQ(decode_statusword(kSwitchedOn), Cia402State::SwitchedOn);
  EXPECT_EQ(decode_statusword(kOperationEnabled), Cia402State::OperationEnabled);
  EXPECT_EQ(decode_statusword(0x0007), Cia402State::QuickStopActive);
  EXPECT_EQ(decode_statusword(0x000F), Cia402State::FaultReactionActive);
  EXPECT_EQ(decode_statusword(kFault), Cia402State::Fault);
}

TEST(Cia402, IgnoresModeAndManufacturerBits)
{
  // Voltage enabled (4), remote (9), target reached (10), manufacturer (15).
  const uint16_t extra = (1U << 4) | (1U << 9) | kTargetReached | (1U << 15);
  EXPECT_EQ(decode_statusword(kOperationEnabled | extra), Cia402State::OperationEnabled);
  EXPECT_EQ(decode_statusword(kFault | extra), Cia402State::Fault);
}

TEST(Cia402, ClimbsToOperationEnabled)
{
  Cia402Axis axis(100, false);
  EXPECT_EQ(axis.step(wanting_enabled(kSwitchOnDisabled)).controlword, 0x0006);
  EXPECT_EQ(axis.step(wanting_enabled(kReadyToSwitchOn)).controlword, 0x0007);
  EXPECT_EQ(axis.step(wanting_enabled(kSwitchedOn)).controlword, 0x000F);
  const auto out = axis.step(wanting_enabled(kOperationEnabled));
  EXPECT_EQ(out.controlword, 0x000F);
  EXPECT_TRUE(out.enabled);
}

TEST(Cia402, DisarmedDeviceGetsDisableVoltage)
{
  Cia402Axis axis(100, false);
  auto in = wanting_enabled(kOperationEnabled, 42);
  in.armed = false;
  const auto out = axis.step(in);
  EXPECT_EQ(out.controlword, 0x0000);
  EXPECT_EQ(out.target_position, 42);
}

TEST(Cia402, EnableFalseGetsDisableVoltage)
{
  Cia402Axis axis(100, false);
  auto in = wanting_enabled(kOperationEnabled);
  in.enable = false;
  EXPECT_EQ(axis.step(in).controlword, 0x0000);
}

TEST(Cia402, LostFrameIsResentNextCycle)
{
  // The drive missed the Enable Operation frame: the next SYNC carries it again.
  Cia402Axis axis(100, false);
  EXPECT_EQ(axis.step(wanting_enabled(kSwitchedOn)).controlword, 0x000F);
  const auto out = axis.step(wanting_enabled(kSwitchedOn));
  EXPECT_EQ(out.controlword, 0x000F);
  EXPECT_FALSE(out.transition_timeout);
}

TEST(Cia402, EnableTimesOutAndLatches)
{
  Cia402Axis axis(3, false);
  for (int i = 0; i < 3; ++i)
  {
    EXPECT_EQ(axis.step(wanting_enabled(kSwitchOnDisabled)).controlword, 0x0006) << i;
  }
  auto out = axis.step(wanting_enabled(kSwitchOnDisabled));
  EXPECT_TRUE(out.transition_timeout);
  EXPECT_EQ(out.controlword, 0x0000);
  // Latched: no further climbing, even if the drive now answers.
  out = axis.step(wanting_enabled(kReadyToSwitchOn));
  EXPECT_TRUE(out.transition_timeout);
  EXPECT_EQ(out.controlword, 0x0000);
  // Dropping enable clears the latch; asking again restarts the climb.
  auto off = wanting_enabled(kReadyToSwitchOn);
  off.enable = false;
  axis.step(off);
  out = axis.step(wanting_enabled(kReadyToSwitchOn));
  EXPECT_FALSE(out.transition_timeout);
  EXPECT_EQ(out.controlword, 0x0007);
}

TEST(Cia402, FaultWaitsForAnExplicitReset)
{
  Cia402Axis axis(100, false);
  auto in = wanting_enabled(kFault);
  auto out = axis.step(in);
  EXPECT_TRUE(out.fault);
  EXPECT_EQ(out.controlword, 0x0000);
  EXPECT_EQ(axis.step(in).controlword, 0x0000);
  in.fault_reset_count = 1;
  EXPECT_EQ(axis.step(in).controlword, 0x0080);
  // One request is one reset pulse.
  EXPECT_EQ(axis.step(in).controlword, 0x0000);
}

TEST(Cia402, AResetLeftInFaultIsReportedRefused)
{
  Cia402Axis axis(3, false);
  auto in = wanting_enabled(kFault);
  axis.step(in);
  in.fault_reset_count = 1;
  EXPECT_EQ(axis.step(in).controlword, 0x0080);
  // The pulse counts as the first of the 3 cycles allowed.
  for (int k = 0; k < 2; ++k)
  {
    EXPECT_FALSE(axis.step(in).reset_refused) << k;
  }
  EXPECT_TRUE(axis.step(in).reset_refused);
  EXPECT_TRUE(axis.step(in).reset_refused);  // latched while in Fault
  // A new request retries and clears the report until it is refused again.
  in.fault_reset_count = 2;
  EXPECT_FALSE(axis.step(in).reset_refused);
}

TEST(Cia402, AnAcknowledgedResetIsNotRefused)
{
  Cia402Axis axis(3, false);
  auto in = wanting_enabled(kFault);
  in.fault_reset_count = 1;
  EXPECT_EQ(axis.step(in).controlword, 0x0080);
  EXPECT_FALSE(axis.step(in).reset_refused);
  in.statusword = kSwitchOnDisabled;
  for (int k = 0; k < 5; ++k)
  {
    EXPECT_FALSE(axis.step(in).reset_refused) << k;
  }
}

TEST(Cia402, FaultResetClearsTheTimeoutLatch)
{
  Cia402Axis axis(1, false);
  axis.step(wanting_enabled(kSwitchOnDisabled));
  EXPECT_TRUE(axis.step(wanting_enabled(kSwitchOnDisabled)).transition_timeout);
  auto in = wanting_enabled(kSwitchOnDisabled);
  in.fault_reset_count = 1;
  const auto out = axis.step(in);
  EXPECT_FALSE(out.transition_timeout);
  EXPECT_EQ(out.controlword, 0x0006);
}

TEST(Cia402, ModeIsProfilePositionEveryCycle)
{
  Cia402Axis axis(100, false);
  auto in = wanting_enabled(kSwitchOnDisabled);
  EXPECT_EQ(axis.step(in).mode, 1);
  in.armed = false;
  EXPECT_EQ(axis.step(in).mode, 1);
  EXPECT_EQ(axis.step(wanting_enabled(kFault)).mode, 1);
}

TEST(Cia402, TargetTracksActualUntilEnabled)
{
  // A target sent in an earlier session must never reach the drive again.
  Cia402Axis axis(100, false);
  auto in = wanting_enabled(kOperationEnabled, 0);
  in.has_target = true;
  in.target_position = 300;
  EXPECT_EQ(axis.step(in).target_position, 300);
  // Lost and back: the drive now reports 50, no target is commanded (NaN).
  in.armed = false;
  in.actual_position = 50;
  EXPECT_EQ(axis.step(in).target_position, 50);
  in.armed = true;
  in.has_target = false;
  in.statusword = kSwitchedOn;
  EXPECT_EQ(axis.step(in).target_position, 50);
  in.statusword = kOperationEnabled;
  EXPECT_EQ(axis.step(in).target_position, 50);
}

TEST(Cia402, WithoutHandshakeTheTargetIsStreamed)
{
  Cia402Axis axis(100, false);
  auto in = wanting_enabled(kOperationEnabled);
  in.has_target = true;
  in.target_position = 300;
  const auto out = axis.step(in);
  EXPECT_EQ(out.target_position, 300);
  EXPECT_EQ(out.controlword, 0x000F);
}

TEST(Cia402, HandshakeHoldsNewSetpointUntilAcknowledged)
{
  Cia402Axis axis(100, true);
  auto in = wanting_enabled(kOperationEnabled);
  in.has_target = true;
  in.target_position = 300;
  auto out = axis.step(in);
  EXPECT_EQ(out.target_position, 300);
  EXPECT_EQ(out.controlword, 0x000F | 0x0030);
  EXPECT_EQ(axis.step(in).controlword, 0x000F | 0x0030);
  // Acknowledged: bit 4 drops.
  in.statusword = kOperationEnabled | kSetpointAck;
  EXPECT_EQ(axis.step(in).controlword, 0x000F);
  // A new target waits until the drive clears its acknowledge.
  in.target_position = 500;
  out = axis.step(in);
  EXPECT_EQ(out.target_position, 300);
  EXPECT_EQ(out.controlword, 0x000F);
  in.statusword = kOperationEnabled;
  out = axis.step(in);
  EXPECT_EQ(out.target_position, 500);
  EXPECT_EQ(out.controlword, 0x000F | 0x0030);
}

TEST(Cia402, TargetReachedNeedsOperationEnabled)
{
  Cia402Axis axis(100, false);
  EXPECT_TRUE(axis.step(wanting_enabled(kOperationEnabled | kTargetReached)).target_reached);
  EXPECT_FALSE(axis.step(wanting_enabled(kSwitchedOn | kTargetReached)).target_reached);
}

TEST(Cia402, VelocityModeWritesModeThree)
{
  Cia402Axis axis(100, false, Cia402Mode::Velocity);
  auto in = wanting_enabled(kSwitchOnDisabled);
  EXPECT_EQ(axis.step(in).mode, 3);
  in.armed = false;
  EXPECT_EQ(axis.step(in).mode, 3);
  EXPECT_EQ(axis.step(wanting_enabled(kOperationEnabled)).mode, 3);
}

TEST(Cia402, ASwitchedModeHoldsUntilTheDriveDisplaysIt)
{
  Cia402Axis axis(100, false, Cia402Mode::Velocity);
  auto in = wanting_enabled(kOperationEnabled, 700);
  in.mode_display = 3;
  in.has_target = true;
  in.target_velocity = 500;
  in.target_position = 9000;
  EXPECT_EQ(axis.step(in).target_velocity, 500);

  axis.set_mode(Cia402Mode::Position, 0);
  // Still mode 3 in the drive: the new mode byte goes out, no command with it.
  auto out = axis.step(in);
  EXPECT_EQ(out.mode, 1);
  EXPECT_TRUE(out.switching_mode);
  EXPECT_EQ(out.controlword, 0x000F);
  EXPECT_EQ(out.target_velocity, 0);
  EXPECT_EQ(out.target_position, 700);
  EXPECT_TRUE(out.enabled);  // the power state is kept

  in.mode_display = 1;
  out = axis.step(in);
  EXPECT_FALSE(out.switching_mode);
  EXPECT_EQ(out.target_position, 9000);
  EXPECT_EQ(out.target_velocity, 0);
}

TEST(Cia402, AModeSwitchKeepsTheFaultLatches)
{
  Cia402Axis axis(100, false);
  auto in = wanting_enabled(kOperationEnabled | kFollowingError);
  in.mode_display = 1;
  EXPECT_TRUE(axis.step(in).following_error);
  axis.set_mode(Cia402Mode::Velocity, 0);
  in.mode_display = 3;
  in.statusword = kOperationEnabled;
  in.has_target = true;
  in.target_velocity = 500;
  const auto out = axis.step(in);
  EXPECT_TRUE(out.following_error);
  EXPECT_EQ(out.target_velocity, 0);
  EXPECT_NE(out.controlword, 0x000F);  // quick stop held until a fault reset
}

TEST(TorqueGuard, TripsAboveTheLimitAndLatchesUntilAFaultReset)
{
  ros2_canopen::cia402::TorqueGuard guard(0);
  const double none = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(guard.step(true, 5.0, none, 0));  // no limit
  EXPECT_FALSE(guard.step(true, -1.9, 2.0, 0));
  EXPECT_FALSE(guard.step(false, 9.0, 2.0, 0));          // not operating: not watched
  EXPECT_TRUE(guard.step(true, -2.1, 2.0, 0));           // either sign
  EXPECT_TRUE(guard.step(false, 0.0, 2.0, 0));           // latched through the stop
  EXPECT_FALSE(guard.step(false, 0.0, 2.0, 1));          // a fault reset request clears it
  EXPECT_FALSE(guard.step(true, std::nan(""), 2.0, 1));  // no effort read: no trip
}

TEST(TorqueGuard, ATripTimeFiltersShortPeaks)
{
  ros2_canopen::cia402::TorqueGuard guard(3);
  EXPECT_FALSE(guard.step(true, 3.0, 2.0, 0));
  EXPECT_FALSE(guard.step(true, 3.0, 2.0, 0));
  EXPECT_FALSE(guard.step(true, 1.0, 2.0, 0));  // back under: the count starts again
  EXPECT_FALSE(guard.step(true, 3.0, 2.0, 0));
  EXPECT_FALSE(guard.step(true, 3.0, 2.0, 0));
  EXPECT_TRUE(guard.step(true, 3.0, 2.0, 0));
}

TEST(Cia402, VelocityTargetOnlyWhenEnabled)
{
  Cia402Axis axis(100, false, Cia402Mode::Velocity);
  auto in = wanting_enabled(kSwitchedOn);
  in.has_target = true;
  in.target_velocity = 500;
  EXPECT_EQ(axis.step(in).target_velocity, 0);
  in.statusword = kOperationEnabled;
  const auto out = axis.step(in);
  EXPECT_EQ(out.target_velocity, 500);
  EXPECT_EQ(out.controlword, 0x000F);
  in.armed = false;
  EXPECT_EQ(axis.step(in).target_velocity, 0);
}

TEST(Cia402, VelocityNoTargetIsZero)
{
  // NaN stops a velocity drive (a position drive holds instead).
  Cia402Axis axis(100, false, Cia402Mode::Velocity);
  auto in = wanting_enabled(kOperationEnabled);
  in.has_target = true;
  in.target_velocity = 500;
  EXPECT_EQ(axis.step(in).target_velocity, 500);
  in.has_target = false;
  const auto out = axis.step(in);
  EXPECT_EQ(out.target_velocity, 0);
  EXPECT_EQ(out.controlword, 0x000F);
}

TEST(Cia402, EveryModeWritesItsModeByte)
{
  const std::pair<Cia402Mode, int8_t> modes[] = {
    {Cia402Mode::Position, 1},       {Cia402Mode::Velocity, 3},
    {Cia402Mode::Torque, 4},         {Cia402Mode::CyclicPosition, 8},
    {Cia402Mode::CyclicVelocity, 9}, {Cia402Mode::CyclicTorque, 10}};
  for (const auto & [mode, byte] : modes)
  {
    Cia402Axis axis(100, false, mode);
    EXPECT_EQ(axis.step(wanting_enabled(kSwitchOnDisabled)).mode, byte);
    EXPECT_EQ(axis.step(wanting_enabled(kOperationEnabled)).mode, byte);
  }
}

TEST(Cia402, TorqueTargetOnlyWhenEnabledAndNanIsZero)
{
  for (const auto mode : {Cia402Mode::Torque, Cia402Mode::CyclicTorque})
  {
    Cia402Axis axis(100, false, mode);
    auto in = wanting_enabled(kSwitchedOn);
    in.has_target = true;
    in.target_torque = -250;
    EXPECT_EQ(axis.step(in).target_torque, 0);
    in.statusword = kOperationEnabled;
    const auto out = axis.step(in);
    EXPECT_EQ(out.target_torque, -250);
    EXPECT_EQ(out.controlword, 0x000F);
    in.has_target = false;
    EXPECT_EQ(axis.step(in).target_torque, 0);
    in.has_target = true;
    in.homing = true;  // no torque while the bus homes the drive
    EXPECT_EQ(axis.step(in).target_torque, 0);
  }
}

TEST(Cia402, CyclicVelocityRampsFromZeroAndToZeroOnNan)
{
  Cia402Axis axis(100, false, Cia402Mode::CyclicVelocity, 100);
  auto in = wanting_enabled(kOperationEnabled);
  in.has_target = true;
  in.target_velocity = 250;  // left from before the enable: still ramps from 0
  auto out = axis.step(in);
  EXPECT_EQ(out.target_velocity, 100);
  EXPECT_TRUE(out.step_limited);
  EXPECT_EQ(axis.step(in).target_velocity, 200);
  out = axis.step(in);
  EXPECT_EQ(out.target_velocity, 250);
  EXPECT_FALSE(out.step_limited);
  in.has_target = false;  // NaN ramps down, no step to 0
  EXPECT_EQ(axis.step(in).target_velocity, 150);
  EXPECT_EQ(axis.step(in).target_velocity, 50);
  EXPECT_EQ(axis.step(in).target_velocity, 0);
}

TEST(Cia402, CyclicVelocityRestartsFromZeroAfterLeavingOperationEnabled)
{
  Cia402Axis axis(100, false, Cia402Mode::CyclicVelocity, 100);
  auto in = wanting_enabled(kOperationEnabled);
  in.has_target = true;
  in.target_velocity = 100;
  EXPECT_EQ(axis.step(in).target_velocity, 100);
  in.statusword = kSwitchedOn;  // dropped out (STO, quick stop)
  EXPECT_EQ(axis.step(in).target_velocity, 0);
  in.statusword = kOperationEnabled;
  in.target_velocity = 300;
  EXPECT_EQ(axis.step(in).target_velocity, 100);
}

TEST(Cia402, VelocityCommandIsNotLatchedAfterHoming)
{
  // Only a position is in the old frame after a homing.
  Cia402Axis axis(100, false, Cia402Mode::Velocity);
  auto in = wanting_enabled(kOperationEnabled);
  in.has_target = true;
  in.target_velocity = 500;
  in.homing = true;
  EXPECT_EQ(axis.step(in).target_velocity, 0);
  in.homing = false;
  EXPECT_EQ(axis.step(in).target_velocity, 500);
}

TEST(Cia402, CyclicPositionWritesModeEight)
{
  Cia402Axis axis(100, true, Cia402Mode::CyclicPosition);
  auto in = wanting_enabled(kSwitchOnDisabled);
  EXPECT_EQ(axis.step(in).mode, 8);
  in.armed = false;
  EXPECT_EQ(axis.step(in).mode, 8);
  EXPECT_EQ(axis.step(wanting_enabled(kOperationEnabled)).mode, 8);
}

TEST(Cia402, CyclicPositionStreamsWithoutSetpointBits)
{
  // pp_handshake is a profile-position setting: CSP never sets bit 4 or 5.
  Cia402Axis axis(100, true, Cia402Mode::CyclicPosition);
  auto in = wanting_enabled(kOperationEnabled);
  in.has_target = true;
  for (int32_t target : {300, 310, 320})
  {
    in.target_position = target;
    const auto out = axis.step(in);
    EXPECT_EQ(out.target_position, target);
    EXPECT_EQ(out.controlword, 0x000F);
  }
}

TEST(Cia402, CyclicPositionTargetTracksActualUntilEnabled)
{
  // The CSP entry: 0x607A equals 0x6064 when Operation Enabled starts.
  Cia402Axis axis(100, false, Cia402Mode::CyclicPosition);
  auto in = wanting_enabled(kSwitchedOn, 1234);
  in.has_target = true;
  in.target_position = 5000;
  EXPECT_EQ(axis.step(in).target_position, 1234);
  in.has_target = false;
  in.statusword = kOperationEnabled;
  EXPECT_EQ(axis.step(in).target_position, 1234);
}

TEST(Cia402, CyclicPositionNanHoldsTheLastTarget)
{
  Cia402Axis axis(100, false, Cia402Mode::CyclicPosition);
  auto in = wanting_enabled(kOperationEnabled);
  in.has_target = true;
  in.target_position = 300;
  EXPECT_EQ(axis.step(in).target_position, 300);
  in.has_target = false;
  in.actual_position = 290;
  const auto out = axis.step(in);
  EXPECT_EQ(out.target_position, 300);
  EXPECT_EQ(out.controlword, 0x000F);
}

TEST(Cia402, CyclicPositionStepIsLimited)
{
  // The drive does not ramp in CSP: the host caps the change per SYNC.
  Cia402Axis axis(100, false, Cia402Mode::CyclicPosition, 100);
  auto in = wanting_enabled(kOperationEnabled, 0);
  in.has_target = true;
  in.target_position = 0;  // caught on entry
  axis.step(in);
  in.target_position = 1000;
  auto out = axis.step(in);
  EXPECT_EQ(out.target_position, 100);
  EXPECT_TRUE(out.step_limited);
  EXPECT_EQ(axis.step(in).target_position, 200);
  in.target_position = 250;
  out = axis.step(in);
  EXPECT_EQ(out.target_position, 250);
  EXPECT_FALSE(out.step_limited);
  in.target_position = -1000;
  EXPECT_EQ(axis.step(in).target_position, 150);
  // Extreme targets do not overflow the difference.
  in.target_position = INT32_MIN;
  EXPECT_EQ(axis.step(in).target_position, 50);
}

TEST(Cia402, CyclicPositionReentryHoldsAFarCommandUntilItComesBack)
{
  // A stop mid-motion leaves the trajectory's command far away: re-enabling
  // must not drive the axis there (a recovery at 0.6 m/s).
  Cia402Axis axis(100, false, Cia402Mode::CyclicPosition, 100);
  auto in = wanting_enabled(kOperationEnabled, 0);
  in.has_target = true;
  in.target_position = 50;
  EXPECT_EQ(axis.step(in).target_position, 50);
  in.armed = false;
  in.actual_position = 5000;
  EXPECT_EQ(axis.step(in).target_position, 5000);
  in.armed = true;
  auto out = axis.step(in);
  EXPECT_EQ(out.target_position, 5000);
  EXPECT_TRUE(out.holding_far_command);
  in.target_position = 4950;  // a new trajectory from the actual position
  out = axis.step(in);
  EXPECT_EQ(out.target_position, 4950);
  EXPECT_FALSE(out.holding_far_command);
  in.target_position = 1000;  // caught: farther commands are step-limited again
  EXPECT_EQ(axis.step(in).target_position, 4850);
}

TEST(Cia402, CyclicPositionCommandAfterEntryRamps)
{
  Cia402Axis axis(100, false, Cia402Mode::CyclicPosition, 100);
  auto in = wanting_enabled(kOperationEnabled, 0);
  EXPECT_EQ(axis.step(in).target_position, 0);  // NaN on entry
  in.has_target = true;
  in.target_position = 1000;
  const auto out = axis.step(in);
  EXPECT_EQ(out.target_position, 100);
  EXPECT_FALSE(out.holding_far_command);
}

TEST(Cia402, NoLimitByDefault)
{
  Cia402Axis axis(100, false, Cia402Mode::CyclicPosition);
  auto in = wanting_enabled(kOperationEnabled, 0);
  in.has_target = true;
  in.target_position = 1000000;
  const auto out = axis.step(in);
  EXPECT_EQ(out.target_position, 1000000);
  EXPECT_FALSE(out.step_limited);
}

TEST(Cia402, FollowingErrorLatchesAQuickStopUntilReset)
{
  for (const auto mode : {Cia402Mode::CyclicPosition, Cia402Mode::Position})
  {
    Cia402Axis axis(100, false, mode);
    auto in = wanting_enabled(kOperationEnabled, 500);
    in.has_target = true;
    in.target_position = 600;
    EXPECT_FALSE(axis.step(in).following_error);
    in.statusword = kOperationEnabled | kFollowingError;
    auto out = axis.step(in);
    EXPECT_TRUE(out.following_error);
    EXPECT_TRUE(out.fault);
    EXPECT_EQ(out.controlword, 0x0002);
    EXPECT_EQ(out.target_position, 500);  // follows actual, no new set-point
    // The warning clearing, or enable cycling, does not resume the axis.
    in.statusword = kSwitchOnDisabled;
    in.enable = false;
    axis.step(in);
    in.enable = true;
    out = axis.step(in);
    EXPECT_TRUE(out.following_error);
    EXPECT_EQ(out.controlword, 0x0002);
    // Only a fault reset does; the climb then restarts.
    in.fault_reset_count = 1;
    out = axis.step(in);
    EXPECT_FALSE(out.following_error);
    EXPECT_FALSE(out.fault);
    EXPECT_EQ(out.controlword, 0x0006);
  }
}

TEST(Cia402, FollowingErrorIsLeftToADriveThatFaultsOnItsOwn)
{
  Cia402Axis axis(100, false, Cia402Mode::CyclicPosition, 0, 0, 0, false);
  const auto out = axis.step(wanting_enabled(kOperationEnabled | kFollowingError, 500));
  EXPECT_FALSE(out.following_error);
  EXPECT_FALSE(out.fault);
  EXPECT_EQ(out.controlword, 0x000F);
}

TEST(Cia402, FollowingErrorBitIsIgnoredInVelocityAndHoming)
{
  // Bit 13 is a following error in PP and CSP only.
  for (const auto mode :
       {Cia402Mode::Velocity, Cia402Mode::Torque, Cia402Mode::CyclicVelocity,
        Cia402Mode::CyclicTorque})
  {
    Cia402Axis axis(100, false, mode);
    EXPECT_FALSE(axis.step(wanting_enabled(kOperationEnabled | kFollowingError)).fault);
  }
  Cia402Axis homing(100, false, Cia402Mode::CyclicPosition);
  auto in = wanting_enabled(kOperationEnabled | kFollowingError);
  in.homing = true;  // bit 13 is "homing error" in mode 6
  EXPECT_FALSE(homing.step(in).following_error);
}

TEST(Cia402Axis, HomingHoldsEnableWithoutSetpointBits)
{
  // A pending PP acknowledge and a commanded target leave no set-point bit
  // while the bus homes the drive.
  Cia402Axis axis(100, true);
  auto in = wanting_enabled(kOperationEnabled);
  in.has_target = true;
  in.target_position = 300;
  ASSERT_EQ(axis.step(in).controlword, 0x000F | 0x0030);
  in.homing = true;
  in.target_position = 600;
  EXPECT_EQ(axis.step(in).controlword, 0x000F);
  EXPECT_EQ(axis.step(in).controlword, 0x000F);
}

TEST(Cia402Axis, HomingTargetFollowsActual)
{
  Cia402Axis axis(100, true);
  auto in = wanting_enabled(kOperationEnabled, 100);
  in.has_target = true;
  in.target_position = 300;
  in.homing = true;
  for (const int32_t actual : {100, 7, -2500, 1234})
  {
    in.actual_position = actual;
    EXPECT_EQ(axis.step(in).target_position, actual);
  }
}

TEST(Cia402Axis, AfterHomingTargetReseedsFromActual)
{
  // A target from before the homing must not reach the drive in the new frame.
  Cia402Axis axis(100, true);
  auto in = wanting_enabled(kOperationEnabled, 0);
  in.has_target = true;
  in.target_position = 5000;
  ASSERT_EQ(axis.step(in).target_position, 5000);
  in.statusword = kOperationEnabled | kSetpointAck;
  axis.step(in);
  in.homing = true;
  in.actual_position = 1234;
  in.statusword = kOperationEnabled;
  axis.step(in);
  in.homing = false;
  in.has_target = false;
  const auto out = axis.step(in);
  EXPECT_EQ(out.target_position, 1234);
  EXPECT_EQ(out.controlword, 0x000F);
}

namespace
{
/// PP at 5000, then a homing to 1234 with the command 5000 held throughout.
Cia402Input home_with_held_target(Cia402Axis & axis)
{
  auto in = wanting_enabled(kOperationEnabled, 0);
  in.has_target = true;
  in.target_position = 5000;
  EXPECT_EQ(axis.step(in).target_position, 5000);
  in.statusword = kOperationEnabled | kSetpointAck;
  axis.step(in);
  in.statusword = kOperationEnabled;
  in.actual_position = 5000;
  axis.step(in);
  in.homing = true;
  in.actual_position = 1234;
  axis.step(in);
  axis.step(in);
  in.homing = false;
  return in;
}
}  // namespace

TEST(Cia402Axis, HeldTargetAcrossHomingIsIgnored)
{
  // A controller holding its old-frame position would move the axis by the offset.
  Cia402Axis axis(100, true);
  const auto in = home_with_held_target(axis);
  for (int i = 0; i < 50; ++i)
  {
    const auto out = axis.step(in);
    EXPECT_EQ(out.target_position, 1234);
    EXPECT_EQ(out.controlword, 0x000F);
  }
}

TEST(Cia402Axis, NewTargetAfterHomingIsFollowed)
{
  Cia402Axis axis(100, true);
  auto in = home_with_held_target(axis);
  ASSERT_EQ(axis.step(in).target_position, 1234);
  in.target_position = 1300;
  EXPECT_EQ(axis.step(in).target_position, 1300);
}

TEST(Cia402Axis, NanClearsTheLatch)
{
  Cia402Axis axis(100, true);
  auto in = home_with_held_target(axis);
  ASSERT_EQ(axis.step(in).target_position, 1234);
  in.has_target = false;
  EXPECT_EQ(axis.step(in).target_position, 1234);
  in.has_target = true;  // the same value, now a new command
  EXPECT_EQ(axis.step(in).target_position, 5000);
}

TEST(CspCommandStream, StaleSyncRepeatsTheStepOnceThenHolds)
{
  ros2_canopen::cia402::CspCommandStream csp;
  EXPECT_EQ(csp.target(true, 1000, 1), 1000);
  EXPECT_EQ(csp.target(true, 1500, 2), 1500);
  EXPECT_EQ(csp.target(true, 1500, 2), 2000);  // no new command: one more step
  EXPECT_EQ(csp.target(true, 1500, 2), 2000);  // still none: hold
  EXPECT_EQ(csp.target(true, 2500, 3), 2500);  // the late command, one step on
  EXPECT_EQ(csp.target(true, 3500, 5), 3500);  // two writes between SYNCs
  EXPECT_EQ(csp.target(true, 3500, 5), 4000);  // repeats one write's step
  EXPECT_EQ(csp.target(false, 0, 6), 0);       // NaN: no prediction after it
  EXPECT_EQ(csp.target(true, 100, 6), 100);
  EXPECT_EQ(csp.target(true, 100, 6), 100);  // first command after NaN: step 0
}

TEST(Cia402, ManufacturerModeSendsTheExtensionBitsAndIgnoresTheCommand)
{
  Cia402Axis axis(100, false, Cia402Mode::Manufacturer, 10, -3);
  auto in = wanting_enabled(kOperationEnabled, 500);
  in.has_target = true;
  in.target_position = 9000;
  in.mode_bits = 0x0050;
  in.statusword |= kFollowingError;  // the drive guards its own following error
  const auto out = axis.step(in);
  EXPECT_EQ(out.mode, -3);
  EXPECT_EQ(out.controlword, 0x000F | 0x0050);
  EXPECT_EQ(out.target_position, 500);
  EXPECT_FALSE(out.following_error);
  EXPECT_FALSE(out.fault);
}

TEST(Cia402, ManufacturerModeBitsOnlyWhileOperating)
{
  Cia402Axis axis(100, false, Cia402Mode::Manufacturer, 10, -3);
  auto in = wanting_enabled(kSwitchedOn);
  in.mode_bits = 0x0050;
  EXPECT_EQ(axis.step(in).controlword, 0x000F);  // the climb's Enable Operation
}

TEST(Cia402, ExternalStopQuickStopsAndReadsAsFault)
{
  Cia402Axis axis(100, false, Cia402Mode::CyclicPosition);
  auto in = wanting_enabled(kOperationEnabled, 500);
  in.external_stop = true;
  auto out = axis.step(in);
  EXPECT_TRUE(out.fault);
  EXPECT_EQ(out.controlword, 0x0002);
  // A drive already faulting by itself is left to its own reaction.
  in.statusword = kFault;
  EXPECT_NE(axis.step(in).controlword, 0x0002);
  in.statusword = kOperationEnabled;
  in.external_stop = false;
  out = axis.step(in);
  EXPECT_FALSE(out.fault);
}

TEST(Cia402, InterpolatedPositionStreamsIntoModeSevenWithBitFour)
{
  Cia402Axis axis(100, false, Cia402Mode::InterpolatedPosition, 10);
  auto in = wanting_enabled(kOperationEnabled, 1000);
  auto out = axis.step(in);
  EXPECT_EQ(out.mode, 7);
  EXPECT_EQ(out.controlword, 0x001F);
  EXPECT_EQ(out.target_position, 1000);
  in.has_target = true;
  in.target_position = 1500;  // capped like csp: the drive does not ramp
  out = axis.step(in);
  EXPECT_EQ(out.target_position, 1010);
  EXPECT_TRUE(out.step_limited);
  // Bit 13 is reserved in ip mode: no following-error quick stop.
  in.statusword = kOperationEnabled | kFollowingError;
  out = axis.step(in);
  EXPECT_FALSE(out.following_error);
  EXPECT_EQ(out.controlword, 0x001F);
  // No bit 4 while the bus homes the drive: it would start a homing in mode 6.
  in.homing = true;
  EXPECT_EQ(axis.step(in).controlword, 0x000F);
}

TEST(Cia402, QuickStopBeforeDisableIsBoundedAndOnlyOnAPoweredDrive)
{
  Cia402Axis axis(100, false, Cia402Mode::CyclicPosition, 10, 0, 3);
  auto in = wanting_enabled(kOperationEnabled);
  EXPECT_EQ(axis.step(in).controlword, 0x000F);
  in.enable = false;
  in.quick_stop = true;
  EXPECT_EQ(axis.step(in).controlword, 0x0002);
  in.statusword = 0x0007;  // Quick Stop Active: still ramping
  EXPECT_EQ(axis.step(in).controlword, 0x0002);
  EXPECT_EQ(axis.step(in).controlword, 0x0002);
  // Budget spent: a drive that stays in Quick Stop Active loses its power anyway.
  EXPECT_EQ(axis.step(in).controlword, 0x0000);
  // The budget is back after a new enable; a drive without power is cut at once.
  in.enable = true;
  in.statusword = kOperationEnabled;
  axis.step(in);
  in.enable = false;
  in.statusword = kSwitchOnDisabled;
  EXPECT_EQ(axis.step(in).controlword, 0x0000);
}

TEST(Cia402, DisableWithoutQuickStopOrWhenDisarmedIsDisableVoltage)
{
  Cia402Axis axis(100, false, Cia402Mode::CyclicPosition, 10, 0, 3);
  auto in = wanting_enabled(kOperationEnabled);
  axis.step(in);
  in.enable = false;
  EXPECT_EQ(axis.step(in).controlword, 0x0000);
  in.quick_stop = true;
  in.armed = false;
  EXPECT_EQ(axis.step(in).controlword, 0x0000);
}

TEST(CommandWatch, ACommandNoWriteRenewsGoesStale)
{
  ros2_canopen::cia402::CommandWatch watch(3);
  EXPECT_FALSE(watch.step(1, true));  // a new write
  EXPECT_FALSE(watch.step(1, true));
  EXPECT_FALSE(watch.step(1, true));
  EXPECT_TRUE(watch.step(1, true));    // three SYNCs without one
  EXPECT_TRUE(watch.step(1, true));    // held, the count does not run on
  EXPECT_FALSE(watch.step(1, false));  // nothing commanded: nothing to drop
  EXPECT_FALSE(watch.step(2, true));   // the next write lifts it
  EXPECT_FALSE(watch.step(2, true));
  watch.reset();  // a mode switch starts the count again
  EXPECT_FALSE(watch.step(2, true));
  EXPECT_FALSE(watch.step(2, true));
  EXPECT_TRUE(watch.step(2, true));
}

TEST(ModeSwitchGate, WaitsForStandstillWithinItsBudget)
{
  using Step = ros2_canopen::cia402::ModeSwitchGate::Step;
  ros2_canopen::cia402::ModeSwitchGate gate(2);
  EXPECT_EQ(gate.step(false, true), Step::None);
  EXPECT_EQ(gate.step(true, false), Step::Switch);  // at rest: at once
  EXPECT_EQ(gate.step(true, true), Step::Wait);
  EXPECT_EQ(gate.step(true, false), Step::Switch);  // stopped within the budget
  EXPECT_EQ(gate.step(true, true), Step::Wait);
  EXPECT_EQ(gate.step(true, true), Step::Wait);
  EXPECT_EQ(gate.step(true, true), Step::SwitchMoving);  // budget spent
  // A wish withdrawn while waiting gives the next one its whole budget.
  EXPECT_EQ(gate.step(true, true), Step::Wait);
  EXPECT_EQ(gate.step(false, true), Step::None);
  EXPECT_EQ(gate.step(true, true), Step::Wait);
  EXPECT_EQ(gate.step(true, true), Step::Wait);
}
