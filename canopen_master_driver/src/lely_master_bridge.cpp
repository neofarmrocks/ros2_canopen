//    Copyright 2022 Harshavadan Deshpande
//                   Christoph Hellmann Santos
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
#include "canopen_master_driver/lely_master_bridge.hpp"
#include <lely/co/dev.h>
#include <lely/co/sdo.h>
#include <chrono>
#include <lely/can/net.hpp>
#include <lely/co/dcf.hpp>

using namespace std::literals::chrono_literals;

namespace ros2_canopen /* constant-expression */
{
LelyMasterBridge::~LelyMasterBridge()
{
  std::lock_guard<lely::util::BasicLockable> lock(*this);
  auto * const device = reinterpret_cast<co_dev_t *>(dev());
  can_msg abort = CAN_MSG_INIT;
  abort.len = 8;
  abort.data[0] = 0x80;
  for (int i = 0; i < 4; ++i) abort.data[4 + i] = (CO_SDO_AC_ERROR >> 8 * i) & 0xFF;
  for (uint8_t id = 1; id <= 127; ++id)
  {
    // Out of the network list: lely neither configures nor starts it when its boot ends.
    co_dev_set_val_u32(device, 0x1F81, id, 0);
    abort.id = 0x580 + id;
    // As if the slave refused the request. Twice: a refused read of the program control (1F51)
    // is followed by a write.
    for (int i = 0; i < 2; ++i) can_net_recv(reinterpret_cast<can_net_t *>(net()), &abort);
  }
}

void LelyMasterBridge::OnCommand(lely::canopen::NmtCommand cs) noexcept
{
  // Cancels the SDO requests and tells the drivers.
  lely::canopen::AsyncMaster::OnCommand(cs);
  constexpr uint16_t kSlaveAssignment = 0x1F81;
  constexpr uint32_t kMandatory = 0x08;
  // The C API: lely holds the node's lock here, which Device's accessors take.
  // In C++ lely declares the same C struct under two names.
  auto * const device = reinterpret_cast<co_dev_t *>(dev());
  if (cs == lely::canopen::NmtCommand::RESET_COMM)
  {
    mandatory_.clear();
    for (uint8_t id = 1; id <= 127; ++id)
    {
      const auto assignment = co_dev_get_val_u32(device, kSlaveAssignment, id);
      if (!(assignment & kMandatory)) continue;
      co_dev_set_val_u32(device, kSlaveAssignment, id, assignment & ~kMandatory);
      mandatory_.push_back(id);
    }
  }
  else if (cs == lely::canopen::NmtCommand::START)
  {
    for (const auto id : mandatory_)
    {
      const auto assignment = co_dev_get_val_u32(device, kSlaveAssignment, id);
      co_dev_set_val_u32(device, kSlaveAssignment, id, assignment | kMandatory);
    }
    mandatory_.clear();
  }
}

std::future<bool> LelyMasterBridge::async_write_sdo(uint8_t id, COData data, uint8_t datatype)
{
  std::unique_lock<std::mutex> lck(sdo_mutex);
  if (running)
  {
    sdo_cond.wait(lck);
  }
  running = true;

  sdo_write_data_promise = std::make_shared<std::promise<bool>>();
  try
  {
    switch (datatype)
    {
      case CO_DEFTYPE_INTEGER8:
        submit_write_sdo<int8_t>(id, data.index_, data.subindex_, data.data_);
        break;
      case CO_DEFTYPE_INTEGER16:
        submit_write_sdo<int16_t>(id, data.index_, data.subindex_, data.data_);
        break;
      case CO_DEFTYPE_INTEGER32:
        submit_write_sdo<int32_t>(id, data.index_, data.subindex_, data.data_);
        break;
      case CO_DEFTYPE_UNSIGNED8:
        submit_write_sdo<uint8_t>(id, data.index_, data.subindex_, data.data_);
        break;
      case CO_DEFTYPE_UNSIGNED16:
        submit_write_sdo<uint16_t>(id, data.index_, data.subindex_, data.data_);
        break;
      case CO_DEFTYPE_UNSIGNED32:
        submit_write_sdo<uint32_t>(id, data.index_, data.subindex_, data.data_);
        break;
      default:
        throw lely::canopen::SdoError(
          id, data.index_, data.subindex_, lely::canopen::SdoErrc::ERROR, "Unknown datatype");
        break;
    }
  }
  catch (...)
  {
    this->sdo_write_data_promise->set_exception(std::current_exception());
    this->running = false;
  }

  return sdo_write_data_promise->get_future();
}

std::future<COData> LelyMasterBridge::async_read_sdo(uint8_t id, COData data, uint8_t datatype)
{
  std::unique_lock<std::mutex> lck(sdo_mutex);
  if (running)
  {
    sdo_cond.wait(lck);
  }
  running = true;

  sdo_read_data_promise = std::make_shared<std::promise<COData>>();
  try
  {
    switch (datatype)
    {
      case CO_DEFTYPE_INTEGER8:
        submit_read_sdo<int8_t>(id, data.index_, data.subindex_);
        break;
      case CO_DEFTYPE_INTEGER16:
        submit_read_sdo<int16_t>(id, data.index_, data.subindex_);
        break;
      case CO_DEFTYPE_INTEGER32:
        submit_read_sdo<int32_t>(id, data.index_, data.subindex_);
        break;
      case CO_DEFTYPE_UNSIGNED8:
        submit_read_sdo<uint8_t>(id, data.index_, data.subindex_);
        break;
      case CO_DEFTYPE_UNSIGNED16:
        submit_read_sdo<uint16_t>(id, data.index_, data.subindex_);
        break;
      case CO_DEFTYPE_UNSIGNED32:
        submit_read_sdo<uint32_t>(id, data.index_, data.subindex_);
        break;
      default:
        throw lely::canopen::SdoError(
          id, data.index_, data.subindex_, lely::canopen::SdoErrc::ERROR, "Unknown datatype");
        break;
    }
  }
  catch (...)
  {
    this->sdo_read_data_promise->set_exception(std::current_exception());
    this->running = false;
  }
  return sdo_read_data_promise->get_future();
}

std::future<bool> LelyMasterBridge::async_write_nmt(uint8_t id, uint8_t command)
{
  lely::canopen::NmtCommand command_ = static_cast<lely::canopen::NmtCommand>(command);
  switch (command_)
  {
    case lely::canopen::NmtCommand::ENTER_PREOP:
    case lely::canopen::NmtCommand::RESET_COMM:
    case lely::canopen::NmtCommand::RESET_NODE:
    case lely::canopen::NmtCommand::START:
    case lely::canopen::NmtCommand::STOP:
      this->Command(command_, id);
      break;
    default:
      break;
  }

  nmt_promise.set_value(true);
  return nmt_promise.get_future();
}
}  // namespace ros2_canopen
