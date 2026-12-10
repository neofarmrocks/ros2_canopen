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

#include "canopen_402_driver/home_on_current_position.hpp"

namespace ros2_canopen::cia402
{

namespace
{
constexpr int8_t kHomingMode = 6;
constexpr uint16_t kHomingAttained = 1U << 12;  // statusword bit 12
constexpr uint16_t kHomingError = 1U << 13;     // statusword bit 13
}  // namespace

HomeOnCurrentPosition::HomeOnCurrentPosition(
  uint32_t mode_switch_cycles, uint32_t homing_cycles, int8_t return_mode, uint32_t save_cycles)
: mode_switch_cycles_(mode_switch_cycles),
  homing_cycles_(homing_cycles),
  return_mode_(return_mode),
  save_cycles_(save_cycles)
{
}

void HomeOnCurrentPosition::enter(Phase phase)
{
  phase_ = phase;
  cycles_ = 1;  // the entering step is the phase's first step
}

void HomeOnCurrentPosition::finish(HomingResult result)
{
  // An attained homing to be saved stays Running until the save is confirmed.
  save_pending_ = result == HomingResult::Attained && save_cycles_ > 0;
  result_ = save_pending_ ? HomingResult::Running : result;
  enter(Phase::Release);
}

void HomeOnCurrentPosition::end(HomingResult result)
{
  result_ = result;
  phase_ = Phase::Idle;
  ++done_count_;
}

HomingOutput HomeOnCurrentPosition::step(const HomingInput & in)
{
  const bool request = in.request_count != last_request_count_;
  last_request_count_ = in.request_count;  // consumed in every phase
  const bool enabled = decode_statusword(in.statusword) == Cia402State::OperationEnabled;

  HomingOutput out;
  switch (phase_)
  {
    case Phase::Idle:
      if (!request)
      {
        break;
      }
      if (!enabled)
      {
        result_ = HomingResult::Refused;
        ++done_count_;
        break;
      }
      result_ = HomingResult::Running;
      enter(Phase::Write);
      out.write_objects = true;
      break;
    case Phase::Write:
      if (!enabled || in.objects_failed)
      {
        finish(HomingResult::Error);
      }
      else if (in.objects_written)
      {
        enter(Phase::ToHoming);
      }
      else if (++cycles_ > mode_switch_cycles_)
      {
        finish(HomingResult::Timeout);
      }
      break;
    case Phase::ToHoming:
      if (!enabled)
      {
        finish(HomingResult::Error);
      }
      else if (in.mode_display == kHomingMode)
      {
        enter(Phase::Started);
      }
      else if (++cycles_ > mode_switch_cycles_)
      {
        finish(HomingResult::Timeout);
      }
      break;
    case Phase::Started:
      // The step that entered Started sent the rising edge without reading
      // bits 12 and 13, so a bit left from before the edge is never a result.
      if (!enabled || (in.statusword & kHomingError) != 0)
      {
        finish(HomingResult::Error);  // error wins over attained, as ROS 1
      }
      else if ((in.statusword & kHomingAttained) != 0)
      {
        finish(HomingResult::Attained);
      }
      else if (++cycles_ > homing_cycles_)
      {
        finish(HomingResult::Timeout);
      }
      break;
    case Phase::Release:
      // Over budget the result is kept; the bus sees done_count bump while
      // mode_display still differs from return_mode.
      if (in.mode_display == return_mode_ || ++cycles_ > mode_switch_cycles_)
      {
        if (save_pending_)
        {
          save_pending_ = false;
          enter(Phase::Save);
          out.write_save = true;
        }
        else
        {
          end(result_);
        }
      }
      break;
    case Phase::Save:
      // The zero is set whatever the drive state; only the write decides.
      if (in.objects_failed)
      {
        end(HomingResult::Error);
      }
      else if (in.objects_written)
      {
        end(HomingResult::Attained);
      }
      else if (++cycles_ > save_cycles_)
      {
        end(HomingResult::Timeout);
      }
      break;
  }

  // start_bit is set in Started only, so every exit releases it.
  switch (phase_)
  {
    case Phase::Idle:
    case Phase::Write:
    case Phase::Save:  // back in return_mode: the bus drives the axis again
      break;
    case Phase::ToHoming:
      out.active = true;
      out.mode = kHomingMode;
      break;
    case Phase::Started:
      out.active = true;
      out.mode = kHomingMode;
      out.start_bit = true;
      break;
    case Phase::Release:
      out.active = true;
      out.mode = return_mode_;
      break;
  }
  out.result = result_;
  out.done_count = done_count_;
  return out;
}

uint32_t HomeRequests::step(uint32_t home_count, bool blocked, bool running)
{
  if (home_count == last_count_)
  {
    return forwarded_;
  }
  const uint32_t requests = home_count - last_count_;
  last_count_ = home_count;
  refused_ = blocked && !running;
  if (blocked || running)
  {
    refused_count_ += requests;
  }
  else
  {
    ++forwarded_;
    refused_count_ += requests - 1;
  }
  return forwarded_;
}

}  // namespace ros2_canopen::cia402
