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

#include "dcdc_usb_protocol.hpp"

#include <algorithm>
#include <cmath>

namespace dcdc
{
namespace protocol
{

namespace
{
// ----> ADC scale factors [V/count]
constexpr double INPUT_SCALE = 0.1558;
constexpr double OUTPUT_SCALE = 0.1170;
// <---- ADC scale factors [V/count]

// ----> Feedback network of the output regulator
constexpr double V_REF = 0.8;         // Reference voltage [V]
constexpr double R_TOP = 49900.0;     // High side resistor [Ohm]
constexpr double R_BOTTOM = 1500.0;   // Low side resistor, in series with the potentiometer [Ohm]
constexpr double R_WIPER = 75.0;      // Wiper resistance of the potentiometer [Ohm]
constexpr double R_POT = 10000.0;     // Full scale resistance of the potentiometer [Ohm]
constexpr double POT_STEPS = 257.0;
// <---- Feedback network of the output regulator
}  // namespace

std::optional<Status> parseStatus(const std::vector<uint8_t> & msg)
{
  if (msg.size() < STATUS_MSG_SIZE || msg[0] != MSG_RECV_ALL_VALUES) {
    return std::nullopt;
  }

  Status status;
  status.mode = msg[1] & 0x03;
  status.state = msg[2];
  status.input_voltage = msg[3] * INPUT_SCALE;
  status.ignition_voltage = msg[4] * INPUT_SCALE;
  status.output_voltage = msg[5] * OUTPUT_SCALE;
  status.power_switch = (msg[6] & 0x04) != 0;
  status.output_enabled = (msg[6] & 0x08) != 0;
  status.aux_enabled = (msg[6] & 0x10) != 0;
  status.version_major = (msg[23] >> 5) & 0x07;
  status.version_minor = msg[23] & 0x1F;
  return status;
}

double codeToVoltage(uint8_t code)
{
  const double r_pot = code * R_POT / POT_STEPS + R_WIPER;
  return V_REF * (1.0 + R_TOP / (r_pot + R_BOTTOM));
}

std::optional<uint8_t> voltageToCode(double voltage, double min_voltage, double max_voltage)
{
  const double low = std::max(min_voltage, VOUT_MIN);
  const double high = std::min(max_voltage, VOUT_MAX);

  // Note: written to be false also for NaN values
  if (!(voltage >= low && voltage <= high)) {
    return std::nullopt;
  }

  std::optional<uint8_t> best;
  double best_err = 0.0;
  for (int code = 0; code <= 255; code++) {
    const double value = codeToVoltage(static_cast<uint8_t>(code));
    if (value < low || value > high) {
      continue;
    }
    const double err = std::fabs(value - voltage);
    if (!best || err < best_err) {
      best = static_cast<uint8_t>(code);
      best_err = err;
    }
  }
  return best;
}

std::string modeToString(uint8_t mode)
{
  switch (mode) {
    case 0:
      return "Dumb";
    case 1:
      return "Automotive";
    case 2:
      return "Script";
    case 3:
      return "UPS";
    default:
      return "Unknown";
  }
}

}  // namespace protocol
}  // namespace dcdc
