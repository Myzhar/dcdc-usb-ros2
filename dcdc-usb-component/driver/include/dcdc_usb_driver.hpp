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

#ifndef DCDC_USB_DRIVER_HPP_
#define DCDC_USB_DRIVER_HPP_

#include <cstdint>
#include <memory>
#include <vector>

#include "dcdc_usb_protocol.hpp"
#include "usb_transport.hpp"

namespace dcdc
{

/// \brief Outputs that can be switched on and off
enum class Switch : uint8_t
{
  AUX_OUTPUT = protocol::CMD_SET_AUX,
  POWER_SWITCH = protocol::CMD_SET_POWER_SWITCH,
  MAIN_OUTPUT = protocol::CMD_SET_OUTPUT
};

/// \brief Driver of the DCDC-USB converter. Not thread safe.
class DcdcUsbDriver
{
public:
  explicit DcdcUsbDriver(std::unique_ptr<UsbTransport> transport);

  Error connect(int timeout_msec);
  void disconnect();
  bool isConnected() const;

  /// \brief Read the status of the converter
  Error readStatus(protocol::Status & status);

  /// \brief Read the output voltage set point [V]
  /// \note Since the version 2.0 the firmware adjusts the set point to regulate the output: the
  /// value can differ from the requested one.
  Error readSetpoint(double & voltage);

  /// \brief Change the output voltage. The change is lost when the converter is power cycled.
  /// \param[in] voltage requested voltage [V]
  /// \param[in] min_voltage lower limit [V]
  /// \param[in] max_voltage upper limit [V]
  /// \param[out] applied voltage really sent to the converter, inside the limits [V]
  /// \return Error::NONE only if the converter acknowledged the command
  Error setVoltage(double voltage, double min_voltage, double max_voltage, double & applied);

  /// \brief Switch an output on or off
  /// \return Error::NONE only if the converter acknowledged the command
  Error setSwitch(Switch output, bool on);

private:
  /// \brief Discard the messages not read by a previous connection
  void flush();

  /// \brief Wait for a message, discarding the unrelated ones
  /// \param[in] msg_id expected message
  /// \param[in] cmd expected command, used only for command replies
  Error waitReply(uint8_t msg_id, uint8_t cmd, std::vector<uint8_t> & reply);

  Error sendCommand(uint8_t cmd, uint8_t value, std::vector<uint8_t> & reply);

  std::unique_ptr<UsbTransport> _transport;
  int _timeout_msec = 1000;
};

}  // namespace dcdc

#endif  // DCDC_USB_DRIVER_HPP_
