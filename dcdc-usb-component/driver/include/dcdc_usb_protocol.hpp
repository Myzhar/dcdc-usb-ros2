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

#ifndef DCDC_USB_PROTOCOL_HPP_
#define DCDC_USB_PROTOCOL_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace dcdc
{
namespace protocol
{

// ----> USB identifiers
constexpr uint16_t USB_VID = 0x04d8;
constexpr uint16_t USB_PID = 0xd003;
// <---- USB identifiers

// ----> Messages
constexpr uint8_t MSG_GET_ALL_VALUES = 0x81;   //!< Host -> device: status request
constexpr uint8_t MSG_RECV_ALL_VALUES = 0x82;  //!< Device -> host: status
constexpr uint8_t MSG_CMD_OUT = 0xB1;          //!< Host -> device: command
constexpr uint8_t MSG_CMD_IN = 0xB2;           //!< Device -> host: reply to a command

// Commands to switch the outputs. Value: 0 -> off, 1 -> on
constexpr uint8_t CMD_SET_AUX = 0x01;           //!< Auxiliary output (Vaux)
constexpr uint8_t CMD_SET_POWER_SWITCH = 0x02;  //!< Motherboard power switch (PSW)
constexpr uint8_t CMD_SET_OUTPUT = 0x03;        //!< Main output (Vout)

constexpr uint8_t CMD_WRITE_VOUT = 0x06;  //!< Change the output voltage (volatile)
constexpr uint8_t CMD_READ_VOUT = 0x07;   //!< Read the output voltage set point (volatile)

constexpr size_t STATUS_MSG_SIZE = 24;
constexpr size_t CMD_REPLY_MIN_SIZE = 3;   //!< Message ID, error code, command
constexpr size_t VOUT_REPLY_MIN_SIZE = 4;  //!< Message ID, error code, command, value
// <---- Messages

// Output voltage limits of the converter
constexpr double VOUT_MIN = 5.0;
constexpr double VOUT_MAX = 24.0;

/// \brief Status of the converter
struct Status
{
  uint8_t mode = 0;   //!< 0: dumb, 1: automotive, 2: script, 3: UPS
  uint8_t state = 0;  //!< Internal state (raw value)
  double input_voltage = 0.0;     //!< [V]
  double ignition_voltage = 0.0;  //!< [V]
  double output_voltage = 0.0;    //!< [V]
  bool power_switch = false;
  bool output_enabled = false;
  bool aux_enabled = false;
  int version_major = 0;
  int version_minor = 0;
};

/// \brief Decode a status message
/// \return an empty value if the message is not a complete status message
std::optional<Status> parseStatus(const std::vector<uint8_t> & msg);

/// \brief Convert the code of the digital potentiometer that sets the output to a voltage [V]
double codeToVoltage(uint8_t code);

/// \brief Find the code giving the output voltage nearest to the requested one.
/// \note Higher codes give lower voltages. The resolution goes from about 0.02 V at 5 V to
/// about 0.5 V at 24 V, so the result is searched only among the codes inside the limits: the
/// rounding can never exceed them.
/// \return an empty value if the request is not valid or if no code satisfies the limits
std::optional<uint8_t> voltageToCode(double voltage, double min_voltage, double max_voltage);

/// \brief Name of the operating mode
std::string modeToString(uint8_t mode);

}  // namespace protocol
}  // namespace dcdc

#endif  // DCDC_USB_PROTOCOL_HPP_
