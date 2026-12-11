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

#ifndef CANOPEN_402_DRIVER__DRIVE_OBJECTS_HPP_
#define CANOPEN_402_DRIVER__DRIVE_OBJECTS_HPP_

#include <atomic>
#include <cstdint>
#include <limits>
#include <optional>

namespace ros2_canopen
{
namespace cia402
{

/// STO feedback in an object read by SDO (a manufacturer object on most drives).
struct StoConfig
{
  uint16_t index{0};  ///< 0: no STO feedback
  uint8_t sub_index{0};
  uint32_t mask{0};        ///< STO active when all set (all clear with active_low)
  uint32_t fault_mask{0};  ///< any set: an STO path fault, read as STO active
  bool active_low{false};
  /// A drive that faults on STO gets one fault reset once released and enable
  /// is wanted again; it never re-enables on its own.
  bool reset_on_release{false};
  uint32_t period_cycles{50};  ///< SYNCs between two reads
};

/// Polls the STO object and blocks the climb to Operation Enabled while STO is
/// active: the drive could not enable and would time out. Stepped once per SYNC;
/// the read itself is the caller's, answered through on_read.
class StoMonitor
{
public:
  enum class Event : uint8_t
  {
    None,
    Active,
    PathFault,
    Released,
    ReadFailed,  ///< first of a failing streak; the last state stays
  };

  explicit StoMonitor(const StoConfig & config) : config_(config) {}

  bool configured() const { return config_.index != 0; }
  /// One SYNC. \return send a read of the object now
  bool poll(bool present);
  /// The answer of the read poll asked for.
  Event on_read(bool ok, uint32_t raw);
  bool active() const { return active_; }
  uint32_t raw() const { return raw_; }
  /// One fault reset, after a release, once enable is wanted on an armed drive.
  bool take_fault_reset(bool enable_wanted, bool armed);

private:
  StoConfig config_;
  uint32_t cycles_{0};
  bool pending_{false};
  bool failed_{false};
  bool active_{false};
  uint32_t raw_{0};
  bool reset_pending_{false};
};

/// A torque limit the drive applies itself, in an object written by SDO (0x6072,
/// or a manufacturer one such as the ACU's P.730).
struct TorqueLimitConfig
{
  uint16_t index{0};  ///< 0: no torque limit object
  uint8_t sub_index{0};
  uint32_t full_scale{1000};  ///< the value that means the rated torque
  uint32_t max{0xFFFF};
  uint32_t rated_torque{0};  ///< mN·m
  /// N·m, written while no limit is commanded; NaN: max.
  double fallback{std::numeric_limits<double>::quiet_NaN()};
};

/// Writes the commanded limit when it changes, and again after the device was
/// lost (a rebooted drive reloads its stored limit). One write in flight at most.
class TorqueLimitWriter
{
public:
  explicit TorqueLimitWriter(const TorqueLimitConfig & config) : config_(config) {}

  bool configured() const { return config_.index != 0; }
  /// The object value for a limit in N·m; NaN: the fallback; infinite: max.
  uint16_t value(double limit) const;
  /// One SYNC. \return the value to write now; generation() names the write
  std::optional<uint16_t> step(bool present, double limit);
  uint32_t generation() const { return generation_; }
  /// The answer of a write; one of an earlier generation is ignored. A refused
  /// value counts as written: it is not sent again as it is.
  void on_written(uint32_t generation, uint16_t value);

private:
  TorqueLimitConfig config_;
  uint32_t generation_{0};
  bool pending_{false};
  std::optional<uint16_t> written_;
};

/// A manufacturer object holding the drive's own fault code, read by SDO
/// besides 0x603F when the drive is found in Fault.
struct FaultCodeConfig
{
  uint16_t index{0};  ///< 0: none, only 0x603F is read
  uint8_t sub_index{0};
};

/// The fault codes of a drive in Fault, read by SDO: a drive already in Fault
/// when the bus started sends no EMCY. Read once per entry into Fault, cleared
/// when the drive leaves it. Stepped and answered on the CANopen thread, the
/// codes read from any thread.
class FaultCodeReader
{
public:
  /// One SYNC. \return the generation to read under, on an entry into Fault
  std::optional<uint32_t> step(bool faulted);
  /// The answer of a read; a failed one, or one of an earlier fault, is ignored.
  void on_read(uint32_t generation, bool manufacturer, bool ok, uint32_t value);
  /// 0x603F, 0 while unread.
  uint32_t cia() const { return cia_.load(); }
  /// The manufacturer object, 0 while unread.
  uint32_t manufacturer() const { return manufacturer_.load(); }

private:
  bool faulted_{false};
  uint32_t generation_{0};
  std::atomic<uint32_t> cia_{0};
  std::atomic<uint32_t> manufacturer_{0};
};

}  // namespace cia402
}  // namespace ros2_canopen

#endif  // CANOPEN_402_DRIVER__DRIVE_OBJECTS_HPP_
