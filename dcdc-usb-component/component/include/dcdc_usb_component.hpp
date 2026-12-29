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

#ifndef DCDC_USB_COMPONENT_HPP_
#define DCDC_USB_COMPONENT_HPP_

#include <chrono>
#include <condition_variable>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <dcdc_usb_interfaces/msg/dcdc_usb_status.hpp>
#include <dcdc_usb_interfaces/srv/set_output_voltage.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "dcdc_usb_driver.hpp"
#include "dcdc_win_avg.hpp"
#include "visibility_control.hpp"

namespace lc = rclcpp_lifecycle;

namespace dcdc
{
/*!
 * @brief ROS 2 Lifecycle Component to monitor and control a DCDC-USB converter
 */
class DcdcUsbComponent : public nav2_util::LifecycleNode
{
public:
  using StatusMsg = dcdc_usb_interfaces::msg::DcdcUsbStatus;
  using SetVoltageSrv = dcdc_usb_interfaces::srv::SetOutputVoltage;
  using SetBoolSrv = std_srvs::srv::SetBool;

  /// \brief Default constructor
  DCDC_USB_COMPONENTS_EXPORT
  explicit DcdcUsbComponent(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~DcdcUsbComponent();

  /// \brief Callback from transition to "configuring" state.
  /// \param[in] state The current state that the node is in.
  nav2_util::CallbackReturn on_configure(const lc::State & prev_state) override;

  /// \brief Callback from transition to "activating" state.
  /// \param[in] state The current state that the node is in.
  nav2_util::CallbackReturn on_activate(const lc::State & prev_state) override;

  /// \brief Callback from transition to "deactivating" state.
  /// \param[in] state The current state that the node is in.
  nav2_util::CallbackReturn on_deactivate(const lc::State & prev_state) override;

  /// \brief Callback from transition to "unconfigured" state.
  /// \param[in] state The current state that the node is in.
  nav2_util::CallbackReturn on_cleanup(const lc::State & prev_state) override;

  /// \brief Callback from transition to "shutdown" state.
  /// \param[in] state The current state that the node is in.
  nav2_util::CallbackReturn on_shutdown(const lc::State & prev_state) override;

  /// \brief Callback from transition to "error" state.
  /// \param[in] state The current state that the node is in.
  nav2_util::CallbackReturn on_error(const lc::State & prev_state) override;

protected:
  // ----> Main thread
  void startMainThread();
  void stopMainThread();
  void mainThreadFunc();
  // <---- Main thread

  // ----> Converter
  /// \brief Connect to the converter, if the reconnection interval is elapsed, and read the
  ///        output set point. `_driverMux` must be locked.
  void tryConnect();
  /// \brief Close the connection after an error. `_driverMux` must be locked.
  void handleCommError(const std::string & action, Error err);
  /// \brief Create the services enabled by the parameters
  void createServices();
  void resetServices();
  /// \brief Stop the main thread and close the connection. The output voltage is not changed.
  ///        Safe to call in any state, and more than once.
  void release();
  // <---- Converter

  // ----> Node Parameters
  template<typename T>
  void getParam(
    std::string paramName, T defValue, T & outVal,
    const std::string & description = "", bool read_only = true,
    std::string log_info = std::string());

  /// \return false if a parameter has an invalid value
  bool getParameters();
  void getDebugParams();
  void getCommParams();
  void getMonitorParams();
  void getControlParams();
  // <---- Node Parameters

  // ----> Callbacks
  void callback_setOutputVoltage(
    const std::shared_ptr<SetVoltageSrv::Request> req,
    std::shared_ptr<SetVoltageSrv::Response> res);

  /// \param[in] output output to be switched
  /// \param[in] name name of the output, for the log
  void callback_setSwitch(
    Switch output, const std::string & name,
    const std::shared_ptr<SetBoolSrv::Request> req,
    std::shared_ptr<SetBoolSrv::Response> res);

  /// \brief Callback for diagnostic updater
  /// \param[in] stat The current diagnostic status
  void callback_updateDiagnostic(diagnostic_updater::DiagnosticStatusWrapper & stat);
  // <---- Callbacks

private:
  // Diagnostic updater
  diagnostic_updater::Updater _diagUpdater;

  // ----> Threads
  std::thread _mainThread;  //!< Main thread
  std::mutex _threadMux;
  std::condition_variable _threadCond;  //!< Used to interrupt the sleep of the main thread
  bool _threadStop = false;             //!< Protected by `_threadMux`
  // <---- Threads

  // ----> Parameters
  bool _debugMode = false;
  double _updateFreq = 10.0;  //!< Main thread frequency [Hz]
  std::string _frameId = "dcdc_usb";

  int _timeout_msec = 1000;             //!< Timeout of a single USB transaction [msec]
  double _reconnectInterval_sec = 1.0;  //!< Time between two connection attempts [sec]

  double _inputCriticalLow = 11.4;  //!< [V]
  double _inputWarningLow = 12.0;   //!< [V]
  double _outputNominal = 12.0;     //!< Output voltage configured with the jumpers [V]
  double _outputTolerance = 0.3;    //!< [V]

  bool _controlEnabled = false;
  bool _switchesEnabled = false;
  double _controlMin = 11.4;  //!< [V]
  double _controlMax = 12.6;  //!< [V]
  // <---- Parameters

  // ----> Converter, protected by `_driverMux`
  std::mutex _driverMux;
  DcdcUsbDriver _driver;
  std::chrono::steady_clock::time_point _nextConnection;
  // <---- Converter, protected by `_driverMux`

  // ----> Last status, protected by `_statusMux`
  // Note: when both are required `_driverMux` must be locked before `_statusMux`
  std::mutex _statusMux;
  std::optional<protocol::Status> _status;  //!< Empty if the converter is not available
  Error _lastError = Error::NONE;
  double _setpoint = std::numeric_limits<double>::quiet_NaN();  //!< [V]
  std::optional<double> _commanded;  //!< Last voltage set with the service [V]
  // <---- Last status, protected by `_statusMux`

  std::unique_ptr<tools::WinAvg> _avgMainThreadPeriod_sec;
  rclcpp::Clock _steadyClock{RCL_STEADY_TIME};  //!< Used for throttled logging

  // ----> Publishers and services
  lc::LifecyclePublisher<StatusMsg>::SharedPtr _statusPub;
  rclcpp::Service<SetVoltageSrv>::SharedPtr _setVoltageSrv;
  rclcpp::Service<SetBoolSrv>::SharedPtr _setOutputSrv;
  rclcpp::Service<SetBoolSrv>::SharedPtr _setAuxSrv;
  rclcpp::Service<SetBoolSrv>::SharedPtr _setPowerSwitchSrv;
  // <---- Publishers and services
};

}  // namespace dcdc

#endif  // DCDC_USB_COMPONENT_HPP_
