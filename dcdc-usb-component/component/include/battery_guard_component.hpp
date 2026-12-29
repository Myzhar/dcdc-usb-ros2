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

#ifndef BATTERY_GUARD_COMPONENT_HPP_
#define BATTERY_GUARD_COMPONENT_HPP_

#include <sys/types.h>

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <dcdc_usb_interfaces/msg/dcdc_usb_status.hpp>
#include <dcdc_usb_interfaces/msg/shutdown_status.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>

#include "dcdc_battery_logic.hpp"
#include "visibility_control.hpp"

namespace lc = rclcpp_lifecycle;

namespace dcdc
{
/*!
 * @brief ROS 2 Lifecycle Component that shuts down the computer running it when the battery
 *        connected to the input of the DCDC-USB converter is low
 */
class BatteryGuardComponent : public nav2_util::LifecycleNode
{
public:
  using StatusMsg = dcdc_usb_interfaces::msg::DcdcUsbStatus;
  using ShutdownMsg = dcdc_usb_interfaces::msg::ShutdownStatus;

  /// \brief Default constructor
  DCDC_USB_COMPONENTS_EXPORT
  explicit BatteryGuardComponent(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  // ----> Lifecycle callbacks
  nav2_util::CallbackReturn on_configure(const lc::State & prev_state) override;
  nav2_util::CallbackReturn on_activate(const lc::State & prev_state) override;
  /// \note The deactivation stops a countdown already running. If the node is handled by a Nav2
  /// lifecycle manager use its PAUSE command: it reactivates a node deactivated directly.
  nav2_util::CallbackReturn on_deactivate(const lc::State & prev_state) override;
  nav2_util::CallbackReturn on_cleanup(const lc::State & prev_state) override;
  nav2_util::CallbackReturn on_shutdown(const lc::State & prev_state) override;
  nav2_util::CallbackReturn on_error(const lc::State & prev_state) override;
  // <---- Lifecycle callbacks

protected:
  void release();

  // ----> Node Parameters
  template<typename T>
  void getParam(const std::string & name, T & value, const std::string & description);
  /// \return false if a parameter has an invalid value
  bool getParameters();
  // <---- Node Parameters

  // ----> Shutdown
  /// \brief Check if `sudo` can run the shutdown command without asking for a password
  bool checkPermissions();
  /// \brief Start a command, without waiting for its end
  /// \return the process ID, -1 in case of error
  static pid_t startCommand(const std::vector<std::string> & command);
  /// \brief Send the shutdown command, and repeat it if it fails
  void handleShutdown(double now);
  // <---- Shutdown

  // ----> Callbacks
  void callback_status(const StatusMsg::ConstSharedPtr msg);
  void callback_timer();
  void callback_updateDiagnostic(diagnostic_updater::DiagnosticStatusWrapper & stat);
  // <---- Callbacks

  /// \return the last battery voltage, empty if it is missing, too old, or not plausible
  std::optional<double> batteryVoltage(double now) const;
  void publishStatus(double now);

private:
  // Note: all the callbacks belong to the same mutually exclusive group, no mutex is required
  diagnostic_updater::Updater _diagUpdater;

  // ----> Parameters
  tools::BatteryLogic::Config _cfg;
  double _minValidVoltage = 6.0;  //!< Lower values are ignored [V]
  double _statusTimeout = 5.0;    //!< [sec]
  bool _dryRun = false;
  std::vector<std::string> _command = {"sudo", "-n", "/usr/bin/systemctl", "poweroff"};
  // <---- Parameters

  std::unique_ptr<tools::BatteryLogic> _logic;

  // ----> Last status received
  std::optional<double> _voltage;
  double _voltageTime = 0.0;  //!< [sec]
  // <---- Last status received

  // ----> Shutdown command
  bool _permissionsOk = true;
  pid_t _pid = -1;             //!< Running command, -1 if none
  bool _commandSent = false;   //!< The last command was successful
  double _nextAttempt = 0.0;   //!< [sec]
  int _failures = 0;
  // <---- Shutdown command

  double _nextPublish = 0.0;  //!< [sec]

  rclcpp::Subscription<StatusMsg>::SharedPtr _statusSub;
  lc::LifecyclePublisher<ShutdownMsg>::SharedPtr _shutdownPub;
  rclcpp::TimerBase::SharedPtr _timer;
};

}  // namespace dcdc

#endif  // BATTERY_GUARD_COMPONENT_HPP_
