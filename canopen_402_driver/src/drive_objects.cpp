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

#include "canopen_402_driver/drive_objects.hpp"

#include <algorithm>
#include <cmath>

namespace ros2_canopen
{
namespace cia402
{

bool StoMonitor::poll(bool present)
{
  if (!configured() || !present || pending_) return false;
  if (++cycles_ < std::max<uint32_t>(config_.period_cycles, 1)) return false;
  cycles_ = 0;
  pending_ = true;
  return true;
}

StoMonitor::Event StoMonitor::on_read(bool ok, uint32_t raw)
{
  pending_ = false;
  if (!ok)
  {
    const bool first = !failed_;
    failed_ = true;
    return first ? Event::ReadFailed : Event::None;
  }
  failed_ = false;
  const bool path_fault = (raw & config_.fault_mask) != 0;
  const uint32_t bits = raw & config_.mask;
  const bool now = path_fault || (config_.active_low ? bits != config_.mask : bits == config_.mask);
  Event event = Event::None;
  if (raw != raw_ || now != active_)
  {
    if (path_fault)
      event = Event::PathFault;
    else if (now)
      event = Event::Active;
    else if (active_)
      event = Event::Released;
  }
  if (active_ && !now && config_.reset_on_release) reset_pending_ = true;
  raw_ = raw;
  active_ = now;
  return event;
}

bool StoMonitor::take_fault_reset(bool enable_wanted, bool armed)
{
  if (!reset_pending_ || !enable_wanted || !armed || active_) return false;
  reset_pending_ = false;
  return true;
}

uint16_t TorqueLimitWriter::value(double limit) const
{
  if (std::isnan(limit)) limit = config_.fallback;
  const double raw = limit * 1e3 / config_.rated_torque * config_.full_scale;
  const double max = static_cast<double>(config_.max);
  return static_cast<uint16_t>(std::isfinite(raw) ? std::clamp(std::round(raw), 0.0, max) : max);
}

std::optional<uint16_t> TorqueLimitWriter::step(bool present, double limit)
{
  if (!configured()) return std::nullopt;
  if (!present)
  {
    // Lost: whatever is in flight is dropped, and the limit is written again
    // once back.
    if (pending_ || written_)
    {
      ++generation_;
      pending_ = false;
      written_.reset();
    }
    return std::nullopt;
  }
  const uint16_t want = value(limit);
  if (pending_ || written_ == want) return std::nullopt;
  pending_ = true;
  ++generation_;
  return want;
}

void TorqueLimitWriter::on_written(uint32_t generation, uint16_t value)
{
  if (generation != generation_) return;
  pending_ = false;
  written_ = value;
}

std::optional<uint32_t> FaultCodeReader::step(bool faulted)
{
  if (faulted == faulted_) return std::nullopt;
  faulted_ = faulted;
  ++generation_;  // a read still in flight belongs to the last fault
  cia_ = 0;
  manufacturer_ = 0;
  if (!faulted) return std::nullopt;
  return generation_;
}

void FaultCodeReader::on_read(uint32_t generation, bool manufacturer, bool ok, uint32_t value)
{
  if (!ok || generation != generation_) return;
  (manufacturer ? manufacturer_ : cia_) = value;
}

}  // namespace cia402
}  // namespace ros2_canopen
