//  Copyright 2026 Walter Lucetti
//
//  Licensed under the Apache License, Version 2.0 (the "License");
//  you may not use this file except in compliance with the License.
//  You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
//  Unless required by applicable law or agreed to in writing, software
//  distributed under the License is distributed on an "AS IS" BASIS,
//  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//  See the License for the specific language governing permissions and
//  limitations under the License.
////////////////////////////////////////////////////////////////////////////////

#include "dcdc_usb_driver.hpp"

#include <chrono>
#include <utility>

namespace dcdc
{

namespace
{
constexpr int FLUSH_TIMEOUT_MSEC = 20;
constexpr int FLUSH_MAX_MESSAGES = 16;
}  // namespace

DcdcUsbDriver::DcdcUsbDriver(std::unique_ptr<UsbTransport> transport)
: _transport(std::move(transport))
{
}

Error DcdcUsbDriver::connect(int timeout_msec)
{
  _timeout_msec = timeout_msec;
  const Error err = _transport->open();
  if (err == Error::NONE) {
    flush();
  }
  return err;
}

void DcdcUsbDriver::disconnect()
{
  _transport->close();
}

bool DcdcUsbDriver::isConnected() const
{
  return _transport->isOpen();
}

void DcdcUsbDriver::flush()
{
  std::vector<uint8_t> msg;
  for (int i = 0; i < FLUSH_MAX_MESSAGES; i++) {
    if (_transport->read(msg, FLUSH_TIMEOUT_MSEC) != Error::NONE) {
      break;
    }
  }
}

Error DcdcUsbDriver::waitReply(uint8_t msg_id, uint8_t cmd, std::vector<uint8_t> & reply)
{
  using clock = std::chrono::steady_clock;
  const auto deadline = clock::now() + std::chrono::milliseconds(_timeout_msec);

  while (true) {
    const auto left =
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - clock::now()).count();
    if (left <= 0) {
      return Error::TIMEOUT;  // Note: a zero timeout means "forever" for libusb
    }

    const Error err = _transport->read(reply, static_cast<int>(left));
    if (err != Error::NONE) {
      return err;
    }

    if (reply.empty() || reply[0] != msg_id) {
      continue;
    }
    if (msg_id == protocol::MSG_CMD_IN) {
      if (reply.size() < protocol::CMD_REPLY_MIN_SIZE) {
        return Error::INVALID_REPLY;
      }
      if (reply[2] != cmd) {
        continue;
      }
    }
    return Error::NONE;
  }
}

Error DcdcUsbDriver::sendCommand(uint8_t cmd, uint8_t value, std::vector<uint8_t> & reply)
{
  Error err = _transport->write({protocol::MSG_CMD_OUT, cmd, value}, _timeout_msec);
  if (err == Error::NONE) {
    err = waitReply(protocol::MSG_CMD_IN, cmd, reply);
  }
  if (err == Error::NONE && reply[1] != 0) {
    err = Error::REJECTED;
  }
  return err;
}

Error DcdcUsbDriver::readStatus(protocol::Status & status)
{
  std::vector<uint8_t> reply;
  Error err = _transport->write({protocol::MSG_GET_ALL_VALUES, 0}, _timeout_msec);
  if (err == Error::NONE) {
    err = waitReply(protocol::MSG_RECV_ALL_VALUES, 0, reply);
  }
  if (err != Error::NONE) {
    return err;
  }

  const auto parsed = protocol::parseStatus(reply);
  if (!parsed) {
    return Error::INVALID_REPLY;
  }
  status = *parsed;
  return Error::NONE;
}

Error DcdcUsbDriver::readSetpoint(double & voltage)
{
  std::vector<uint8_t> reply;
  const Error err = sendCommand(protocol::CMD_READ_VOUT, 0, reply);
  if (err != Error::NONE) {
    return err;
  }
  if (reply.size() < protocol::VOUT_REPLY_MIN_SIZE) {
    return Error::INVALID_REPLY;
  }
  voltage = protocol::codeToVoltage(reply[3]);
  return Error::NONE;
}

Error DcdcUsbDriver::setVoltage(
  double voltage, double min_voltage, double max_voltage, double & applied)
{
  const auto code = protocol::voltageToCode(voltage, min_voltage, max_voltage);
  if (!code) {
    return Error::OUT_OF_RANGE;
  }

  std::vector<uint8_t> reply;
  const Error err = sendCommand(protocol::CMD_WRITE_VOUT, *code, reply);
  if (err == Error::NONE) {
    applied = protocol::codeToVoltage(*code);
  }
  return err;
}

Error DcdcUsbDriver::setSwitch(Switch output, bool on)
{
  std::vector<uint8_t> reply;
  return sendCommand(static_cast<uint8_t>(output), on ? 1 : 0, reply);
}

}  // namespace dcdc
