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

#ifndef CANOPEN_FAKE_SLAVES__HOME_IN_PLACE_SLAVE_HPP_
#define CANOPEN_FAKE_SLAVES__HOME_IN_PLACE_SLAVE_HPP_

#include <atomic>
#include <cstdint>
#include <string>

#include "canopen_fake_slaves/slave_runner.hpp"

namespace ros2_canopen
{
/// How a homing started on a HomeInPlaceSlave ends.
enum class HomingOutcome : uint8_t
{
  Attain,  ///< methods 35 and 37: the position becomes the home offset; others: error
  Error,   ///< homing error (statusword bit 13)
  Silent,  ///< nothing yet: the homing stays pending
};

/// Parse "attain", "error" or "silent"; false (outcome unchanged) for anything else.
inline bool parse_homing_outcome(const std::string & text, HomingOutcome & outcome)
{
  if (text == "attain")
  {
    outcome = HomingOutcome::Attain;
  }
  else if (text == "error")
  {
    outcome = HomingOutcome::Error;
  }
  else if (text == "silent")
  {
    outcome = HomingOutcome::Silent;
  }
  else
  {
    return false;
  }
  return true;
}

/// A CiA 402 slave that homes on its current position.
///
/// - Controlword state machine: 0x06 shutdown, 0x07 switch on, 0x0F enable
///   operation, bit 1 low (0x00, fault reset 0x80) to Switch On Disabled. No
///   fault state.
/// - Profile position (1) and cyclic synchronous position (8): a 0x607A write
///   in Operation Enabled sets 0x6064 at once, with statusword bit 10.
/// - Homing (6): a controlword bit 4 in Operation Enabled ends as the outcome
///   says. Attain: 0x6064 := 0x607C with bits 10 and 12 if 0x6098 is 35 or 37,
///   else bit 13. Error: bit 13. Silent: nothing yet; each later controlword
///   write with bit 4 high applies the outcome again, so a pending homing ends
///   at the next SYNC once the outcome changes. Bit 4 low clears bits 12 and 13.
/// - A mode change clears bits 10, 12 and 13 and echoes 0x6061.
/// - The boot-up frame goes out 1 s after DelayedReset().
///
/// Unlike CIA402MockSlave, every object access runs on the lely loop thread
/// (no motion thread), so no lock is needed. A derived slave adds a
/// manufacturer's behaviour through power_inhibited() and on_controlword().
class HomeInPlaceSlave : public DelayedSlave
{
public:
  HomeInPlaceSlave(
    lely::io::TimerBase & timer, lely::io::CanChannelBase & chan, const std::string & dcf_txt,
    uint8_t id, const std::atomic<HomingOutcome> & outcome)
  : DelayedSlave(timer, chan, dcf_txt, "", id), outcome_(outcome)
  {
  }

protected:
  static constexpr uint16_t kControlword = 0x6040;
  static constexpr uint16_t kStatusword = 0x6041;
  static constexpr uint16_t kModesOfOperation = 0x6060;
  static constexpr uint16_t kModesOfOperationDisplay = 0x6061;
  static constexpr uint16_t kPositionActual = 0x6064;
  static constexpr uint16_t kTargetPosition = 0x607A;
  static constexpr uint16_t kHomeOffset = 0x607C;
  static constexpr uint16_t kHomingMethod = 0x6098;

  static constexpr int8_t kProfilePosition = 1;
  static constexpr int8_t kHoming = 6;
  static constexpr int8_t kCyclicPosition = 8;

  // Statusword state bits (0-3, 5, 6) and the mode-specific ones.
  static constexpr uint16_t kSwitchOnDisabled = 0x0040;
  static constexpr uint16_t kReadyToSwitchOn = 0x0021;
  static constexpr uint16_t kSwitchedOn = 0x0023;
  static constexpr uint16_t kOperationEnabled = 0x0027;
  static constexpr uint16_t kStateMask = 0x006F;
  static constexpr uint16_t kTargetReached = 1U << 10;
  static constexpr uint16_t kHomingAttained = 1U << 12;
  static constexpr uint16_t kHomingError = 1U << 13;
  static constexpr uint16_t kHomingStart = 1U << 4;  // controlword

  /// Whether the power stage is unavailable (held in Switch On Disabled).
  /// Called on every controlword write, before the state machine.
  virtual bool power_inhibited() { return false; }

  /// A controlword write after the state machine ran; mode_ and last_cw_
  /// (the previous controlword) are current. Return true when handled, which
  /// skips homing. The default handles nothing.
  virtual bool on_controlword(uint16_t /*cw*/) { return false; }

  /// The mode just changed; the default clears nothing more.
  virtual void on_mode_change() {}

  void OnWrite(uint16_t idx, uint8_t subidx) noexcept override
  {
    if (subidx != 0)
    {
      return;
    }
    const uint16_t before = status_;
    if (idx == kControlword)
    {
      controlword((*this)[kControlword][0]);
    }
    else if (idx == kModesOfOperation)
    {
      const int8_t mode = (*this)[kModesOfOperation][0];
      if (mode != mode_)
      {
        mode_ = mode;
        status_ &= static_cast<uint16_t>(~(kTargetReached | kHomingAttained | kHomingError));
        on_mode_change();
      }
      (*this)[kModesOfOperationDisplay][0] = mode_;
      TpdoEvent(1);
    }
    else if (idx == kTargetPosition && enabled() && follows_target())
    {
      (*this)[kPositionActual][0] = static_cast<int32_t>((*this)[kTargetPosition][0]);
      status_ |= kTargetReached;
    }
    // Written on every access: an NMT reset restores the dictionary default.
    (*this)[kStatusword][0] = status_;
    if (status_ != before)
    {
      TpdoEvent(1);
    }
  }

  bool enabled() const { return (status_ & kStateMask) == kOperationEnabled; }

  uint16_t status_{kSwitchOnDisabled};
  int8_t mode_{0};
  uint16_t last_cw_{0};

private:
  bool follows_target() const { return mode_ == kProfilePosition || mode_ == kCyclicPosition; }

  void set_state(uint16_t state)
  {
    status_ = static_cast<uint16_t>((status_ & ~kStateMask) | state);
  }

  void controlword(uint16_t cw)
  {
    const uint16_t state = status_ & kStateMask;
    if (power_inhibited() || (cw & 0x0002) == 0)
    {
      set_state(kSwitchOnDisabled);
    }
    else if ((cw & 0x0087) == 0x0006)
    {
      set_state(kReadyToSwitchOn);
    }
    else if ((cw & 0x008F) == 0x0007)
    {
      if (state == kReadyToSwitchOn || state == kOperationEnabled)
      {
        set_state(kSwitchedOn);
      }
    }
    else if ((cw & 0x008F) == 0x000F)
    {
      if (state == kSwitchedOn)
      {
        set_state(kOperationEnabled);
      }
    }
    const bool handled = on_controlword(cw);
    last_cw_ = cw;
    if (handled)
    {
      return;
    }
    if ((cw & kHomingStart) == 0)
    {
      status_ &= static_cast<uint16_t>(~(kHomingAttained | kHomingError));
    }
    else if (enabled() && mode_ == kHoming && (status_ & (kHomingAttained | kHomingError)) == 0)
    {
      home();
    }
  }

  void home()
  {
    switch (outcome_.load())
    {
      case HomingOutcome::Attain:
      {
        const int8_t method = (*this)[kHomingMethod][0];
        if (method == 35 || method == 37)
        {
          (*this)[kPositionActual][0] = static_cast<int32_t>((*this)[kHomeOffset][0]);
          status_ |= kTargetReached | kHomingAttained;
        }
        else
        {
          status_ |= kHomingError;
        }
        break;
      }
      case HomingOutcome::Error:
        status_ |= kHomingError;
        break;
      case HomingOutcome::Silent:
        break;
    }
  }

  const std::atomic<HomingOutcome> & outcome_;
};

}  // namespace ros2_canopen

#endif  // CANOPEN_FAKE_SLAVES__HOME_IN_PLACE_SLAVE_HPP_
