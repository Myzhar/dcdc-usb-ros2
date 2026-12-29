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

#ifndef DCDC_BATTERY_LOGIC_HPP_
#define DCDC_BATTERY_LOGIC_HPP_

#include <optional>

namespace dcdc
{
namespace tools
{

/// \brief Decide when the battery is too low to keep the computer running
class BatteryLogic
{
public:
  enum class State
  {
    NORMAL,        //!< Voltage OK, or not available
    LOW,           //!< Voltage low, not confirmed yet: it can be a drop caused by the motors
    PENDING,       //!< Low battery confirmed, shutdown countdown running
    SHUTTING_DOWN  //!< Final state
  };

  struct Config
  {
    double shutdown_voltage = 11.4;  //!< [V]
    double hysteresis = 0.6;         //!< Recovery over `shutdown_voltage` to stop the countdown [V]
    double confirm_time = 10.0;      //!< Time below `shutdown_voltage` to confirm [sec]
    double grace_time = 30.0;        //!< Duration of the countdown [sec]
  };

  explicit BatteryLogic(const Config & config)
  : _cfg(config) {}

  /// \brief Update the state
  /// \param[in] now monotonic time [sec]
  /// \param[in] voltage battery voltage [V], empty if not available. A missing voltage never
  ///            starts a shutdown, but it does not stop a countdown already running.
  State update(double now, const std::optional<double> & voltage);

  State state() const {return _state;}

  /// \return the time left before the shutdown [sec], empty if the countdown is not running
  std::optional<double> timeToShutdown(double now) const;

private:
  void setState(State state, double now);

  Config _cfg;
  State _state = State::NORMAL;
  double _since = 0.0;  //!< Time of the last change of state [sec]
};

}  // namespace tools
}  // namespace dcdc

#endif  // DCDC_BATTERY_LOGIC_HPP_
