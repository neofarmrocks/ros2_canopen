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

#ifndef CANOPEN_BASE_DRIVER__DEVICE_LINK_HPP_
#define CANOPEN_BASE_DRIVER__DEVICE_LINK_HPP_

namespace ros2_canopen
{

/// Presence and arming of one CANopen device.
///
/// Present: booted, alive (heartbeat) and a PDO received in this session.
/// Armed: the device may receive commands.
///
/// Any loss (failed boot, heartbeat timeout, boot-up message) disarms. With
/// require_rearm, a device that boots again stays disarmed until a re-arm
/// request arrives while it is present, so a controller left active through an
/// unplug cannot replay its last command when the device returns. The first
/// boot arms it only when arm_on_first_boot is set (always-present axes), never
/// for hotplug devices. Without require_rearm every successful boot arms.
///
/// Not thread-safe: the owner serialises calls.
class DeviceLink
{
public:
  DeviceLink(bool arm_on_first_boot, bool require_rearm)
  : arm_on_first_boot_(arm_on_first_boot), require_rearm_(require_rearm)
  {
  }

  /// Boot attempts per plug-in: one try and two retries.
  static constexpr int kBootAttempts = 3;

  /// Boot process finished; ok is false when it failed.
  void on_boot(bool ok)
  {
    if (!ok)
    {
      ++failed_boots_;
      end_session();
      return;
    }
    failed_boots_ = 0;
    session_booted_ = true;
    alive_ = true;
    if (!require_rearm_ || (!booted_once_ && arm_on_first_boot_))
    {
      armed_ = true;
    }
    booted_once_ = true;
  }

  /// Heartbeat consumer event: lost is true on timeout, false when it resumes.
  /// A resumed heartbeat restores presence only within a session whose boot
  /// completed: after a boot-up message the boot process may still be running.
  void on_heartbeat(bool lost)
  {
    if (lost)
    {
      failed_boots_ = 0;  // unplugged: the next plug-in gets every attempt again
      lose();
    }
    else
    {
      alive_ = session_booted_;
      if (alive_ && !require_rearm_)
      {
        armed_ = true;
      }
    }
  }

  /// The device sent a boot-up message: whatever it held is gone.
  void on_reboot() { end_session(); }

  /// The supervisor reset the device's controllers and asks for commands again.
  void on_rearm_request()
  {
    if (alive_)
    {
      armed_ = true;
    }
  }

  /// A PDO from the device arrived. Counts only once booted: a self-started
  /// device sends PDOs before its boot process ends.
  void on_pdo()
  {
    if (alive_)
    {
      pdo_seen_ = true;
    }
  }

  /// The last boot failed and attempts remain: the owner should reset the node.
  bool retry_boot() const { return failed_boots_ > 0 && failed_boots_ < kBootAttempts; }

  /// Booted, alive and a PDO received in this session: nothing starts a
  /// controller on a position not yet read.
  bool present() const { return alive_ && pdo_seen_; }
  bool armed() const { return armed_; }

private:
  void lose()
  {
    alive_ = false;
    pdo_seen_ = false;
    armed_ = false;
  }

  void end_session()
  {
    session_booted_ = false;
    lose();
  }

  bool arm_on_first_boot_;
  bool require_rearm_;
  bool booted_once_{false};
  bool session_booted_{false};  ///< on_boot(true) since the last reboot or failed boot
  bool alive_{false};
  bool armed_{false};
  bool pdo_seen_{false};  ///< on_pdo() while alive, since the last loss
  int failed_boots_{0};   ///< consecutive failed boots since the last success or unplug
};

}  // namespace ros2_canopen

#endif  // CANOPEN_BASE_DRIVER__DEVICE_LINK_HPP_
