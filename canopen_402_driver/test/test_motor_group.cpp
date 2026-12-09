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

#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "canopen_402_driver/motor_group.hpp"

using ros2_canopen::find_or_make_group;
using ros2_canopen::MemberCommand;
using ros2_canopen::MemberLink;
using ros2_canopen::MemberOverride;
using ros2_canopen::MemberSample;
using ros2_canopen::MotorGroup;
using ros2_canopen::MotorGroupHandle;
using ros2_canopen::restrict;

namespace
{
class FakeGroup : public MotorGroup
{
public:
  void configure(double, const std::map<std::string, std::string> &, Log) override {}
  std::vector<std::string> members() const override { return {"a", "b"}; }
  void join(size_t, const MemberLink &) override {}
  void leave(size_t) override {}
  void after(size_t, const MemberSample &, MemberOverride &) override {}
};

std::shared_ptr<MotorGroupHandle> make(int & made)
{
  ++made;
  auto handle = std::make_shared<MotorGroupHandle>();
  handle->group = std::make_shared<FakeGroup>();
  return handle;
}
}  // namespace

TEST(MotorGroup, MembersOfOneNameShareOneGroup)
{
  int made = 0;
  const std::map<std::string, std::string> params{{"k", "1"}};
  auto a = find_or_make_group("fake", "x", params, [&] { return make(made); });
  auto b = find_or_make_group("fake", "x", params, [&] { return make(made); });
  EXPECT_EQ(a, b);
  EXPECT_EQ(made, 1);
  // Another name, or another plugin of that name, is another group.
  auto c = find_or_make_group("fake", "y", params, [&] { return make(made); });
  auto d = find_or_make_group("other", "x", params, [&] { return make(made); });
  EXPECT_NE(a, c);
  EXPECT_NE(a, d);
  EXPECT_EQ(made, 3);
}

TEST(MotorGroup, OtherParamsForAnExistingGroupAreRefused)
{
  int made = 0;
  auto a = find_or_make_group("fake", "p", {{"k", "1"}}, [&] { return make(made); });
  EXPECT_THROW(
    find_or_make_group("fake", "p", {{"k", "2"}}, [&] { return make(made); }), std::runtime_error);
}

TEST(MotorGroup, TheLastMemberGoneTheNextOneMakesItAgain)
{
  int made = 0;
  find_or_make_group("fake", "z", {}, [&] { return make(made); });
  // Released at once: nothing keeps the first one, and other params are fine now.
  find_or_make_group("fake", "z", {{"k", "2"}}, [&] { return make(made); });
  EXPECT_EQ(made, 2);
}

TEST(MotorGroup, RestrictKeepsTheCommandAndOnlyHoldsTheRest)
{
  const MemberCommand own{{1.0, 4}, 7, true};
  MemberCommand group{{2.0, 9}, 9, true};
  // The command may be replaced (another member's); a reset never added.
  auto out = restrict(own, group);
  EXPECT_EQ(out.request.target, 2.0);
  EXPECT_EQ(out.request.write_count, 9u);
  EXPECT_EQ(out.fault_reset_count, 7u);
  // A held reset and a forbidden homing go through.
  group.fault_reset_count = 5;
  group.homing_allowed = false;
  out = restrict(own, group);
  EXPECT_EQ(out.fault_reset_count, 5u);
  EXPECT_FALSE(out.homing_allowed);
  // A homing the member forbade stays forbidden.
  const MemberCommand no_homing{{1.0, 4}, 7, false};
  EXPECT_FALSE(restrict(no_homing, MemberCommand{{1.0, 4}, 7, true}).homing_allowed);
}
