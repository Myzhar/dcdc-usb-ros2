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

#include "dcdc_battery_logic.hpp"

#include <algorithm>

namespace dcdc
{
namespace tools
{

void BatteryLogic::setState(State state, double now)
{
  _state = state;
  _since = now;
}

BatteryLogic::State BatteryLogic::update(double now, const std::optional<double> & voltage)
{
  switch (_state) {
    case State::NORMAL:
      if (voltage && *voltage < _cfg.shutdown_voltage) {
        setState(State::LOW, now);
      }
      break;

    case State::LOW:
      if (!voltage || *voltage >= _cfg.shutdown_voltage) {
        setState(State::NORMAL, now);
      } else if (now - _since >= _cfg.confirm_time) {
        setState(State::PENDING, now);
      }
      break;

    case State::PENDING:
      if (voltage && *voltage >= _cfg.shutdown_voltage + _cfg.hysteresis) {
        setState(State::NORMAL, now);  // e.g. battery replaced or charger connected
      } else if (now - _since >= _cfg.grace_time) {
        setState(State::SHUTTING_DOWN, now);
      }
      break;

    case State::SHUTTING_DOWN:
      break;
  }
  return _state;
}

std::optional<double> BatteryLogic::timeToShutdown(double now) const
{
  if (_state != State::PENDING) {
    return std::nullopt;
  }
  return std::max(0.0, _cfg.grace_time - (now - _since));
}

}  // namespace tools
}  // namespace dcdc
