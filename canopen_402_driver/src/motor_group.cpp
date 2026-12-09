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

#include "canopen_402_driver/motor_group.hpp"

#include <algorithm>
#include <mutex>
#include <stdexcept>

namespace ros2_canopen
{

namespace
{
struct Entry
{
  std::map<std::string, std::string> params;
  std::weak_ptr<MotorGroupHandle> handle;
};
}  // namespace

std::shared_ptr<MotorGroupHandle> find_or_make_group(
  const std::string & plugin, const std::string & name,
  const std::map<std::string, std::string> & params,
  const std::function<std::shared_ptr<MotorGroupHandle>()> & make)
{
  static std::mutex mutex;
  static std::map<std::string, Entry> registry;
  std::scoped_lock lock(mutex);
  auto & entry = registry[plugin + "/" + name];
  if (auto handle = entry.handle.lock())
  {
    if (entry.params != params)
    {
      throw std::runtime_error("group " + name + ": every member needs the same params");
    }
    return handle;
  }
  auto handle = make();
  entry = Entry{params, handle};
  return handle;
}

MemberCommand restrict(const MemberCommand & own, const MemberCommand & group)
{
  MemberCommand out = group;
  out.fault_reset_count = std::min(own.fault_reset_count, group.fault_reset_count);
  out.homing_allowed = own.homing_allowed && group.homing_allowed;
  return out;
}

}  // namespace ros2_canopen
