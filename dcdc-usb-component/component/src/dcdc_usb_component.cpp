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

#include "dcdc_usb_component.hpp"

#include <rcutils/logging_macros.h>

#include <cmath>
#include <sstream>
#include <utility>

using std::placeholders::_1;
using std::placeholders::_2;

namespace dcdc
{

const int QOS_QUEUE_SIZE = 10;
const int LOG_THROTTLE_MSEC = 10000;
const double NaN = std::numeric_limits<double>::quiet_NaN();

DcdcUsbComponent::DcdcUsbComponent(const rclcpp::NodeOptions & options)
: nav2_util::LifecycleNode("dcdc_usb", "", options),
  _diagUpdater(this),
  _driver(std::make_unique<LibusbTransport>())
{
  RCLCPP_INFO(get_logger(), "***********************************************");
  RCLCPP_INFO(get_logger(), "    DCDC-USB Converter Lifecycle Component     ");
  RCLCPP_INFO(get_logger(), "***********************************************");
  RCLCPP_INFO(get_logger(), " * namespace: %s", get_namespace());
  RCLCPP_INFO(get_logger(), " * node name: %s", get_name());
  RCLCPP_INFO(get_logger(), "***********************************************");
  RCLCPP_INFO(
    get_logger(),
    " + State: 'unconfigured [1]'. Use lifecycle commands "
    "to configure [1] or shutdown [5]");

  // ----> Diagnostic
  _diagUpdater.add(
    "DCDC-USB Converter Diagnostic", this,
    &DcdcUsbComponent::callback_updateDiagnostic);
  _diagUpdater.setHardwareID("DCDC-USB");
  // <---- Diagnostic
}

DcdcUsbComponent::~DcdcUsbComponent()
{
  // Join the thread even if the node is destroyed while active (a joinable
  // std::thread in the destructor would call std::terminate)
  release();
}

nav2_util::CallbackReturn DcdcUsbComponent::on_configure(const lc::State & prev_state)
{
  RCLCPP_DEBUG_STREAM(
    get_logger(),
    "on_configure: " << prev_state.label() << " ["
                     << static_cast<int>(prev_state.id())
                     << "] -> Inactive");

  // Initialize parameters from yaml file
  try {
    if (!getParameters()) {
      return nav2_util::CallbackReturn::FAILURE;
    }
  } catch (const std::exception & ex) {
    // e.g. a parameter with the wrong type in the YAML file
    RCLCPP_ERROR_STREAM(get_logger(), "Error reading the parameters: " << ex.what());
    return nav2_util::CallbackReturn::FAILURE;
  }

  _avgMainThreadPeriod_sec =
    std::make_unique<tools::WinAvg>(static_cast<size_t>(std::ceil(_updateFreq)));

  // ----> Create publisher
  rclcpp::QoS qos(QOS_QUEUE_SIZE);
  rclcpp::PublisherOptions pub_opt;
  pub_opt.qos_overriding_options = rclcpp::QosOverridingOptions::with_default_policies();
  _statusPub = create_publisher<StatusMsg>("~/status", qos, pub_opt);
  RCLCPP_INFO_STREAM(get_logger(), "Publishing on topic '" << _statusPub->get_topic_name() << "'");
  // <---- Create publisher

  RCLCPP_INFO(
    get_logger(),
    " + State: 'inactive [2]'. Use lifecycle commands to "
    "activate [3], cleanup [2] or shutdown "
    "[6]");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn DcdcUsbComponent::on_activate(const lc::State & prev_state)
{
  RCLCPP_DEBUG_STREAM(
    get_logger(),
    "on_activate: " << prev_state.label() << " ["
                    << static_cast<int>(prev_state.id())
                    << "] -> Active");

  _statusPub->on_activate();

  // Note: the activation does not fail if the converter is not available. The
  // main thread keeps trying to connect and the diagnostic reports the error.
  startMainThread();

  createServices();

  // create bond connection
  createBond();

  RCLCPP_INFO(
    get_logger(),
    " + State: 'active [3]'. Use lifecycle commands to "
    "deactivate [4] or shutdown [7]");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn DcdcUsbComponent::on_deactivate(const lc::State & prev_state)
{
  RCLCPP_DEBUG_STREAM(
    get_logger(),
    "on_deactivate: " << prev_state.label() << " ["
                      << static_cast<int>(prev_state.id())
                      << "] -> Inactive");

  resetServices();
  release();
  _statusPub->on_deactivate();

  // destroy bond connection
  destroyBond();

  RCLCPP_INFO(
    get_logger(),
    " + State: 'inactive [2]'. Use lifecycle commands to "
    "activate [3], cleanup [2] or shutdown "
    "[6]");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn DcdcUsbComponent::on_cleanup(const lc::State & prev_state)
{
  RCLCPP_DEBUG_STREAM(
    get_logger(),
    "on_cleanup: " << prev_state.label() << " ["
                   << static_cast<int>(prev_state.id())
                   << "] -> Unconfigured");

  release();
  _statusPub.reset();
  _avgMainThreadPeriod_sec.reset();

  RCLCPP_INFO(
    get_logger(),
    " + State: 'unconfigured [1]'. Use lifecycle commands "
    "to configure [1] or shutdown [5]");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn DcdcUsbComponent::on_shutdown(const lc::State & prev_state)
{
  RCLCPP_DEBUG_STREAM(
    get_logger(),
    "on_shutdown: " << prev_state.label() << " ["
                    << static_cast<int>(prev_state.id())
                    << "] -> Finalized");

  // The 'shutdown' transition can be triggered directly from the 'active' state
  resetServices();
  release();
  _statusPub.reset();
  destroyBond();

  RCLCPP_INFO_STREAM(
    get_logger(),
    " + State: 'finalized [4]'. Press Ctrl+C to kill...");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn DcdcUsbComponent::on_error(const lc::State & prev_state)
{
  RCLCPP_DEBUG_STREAM(
    get_logger(),
    "on_error: " << prev_state.label() << " ["
                 << static_cast<int>(prev_state.id())
                 << "] -> Finalized");

  resetServices();
  release();
  _statusPub.reset();
  destroyBond();

  RCLCPP_INFO_STREAM(
    get_logger(),
    " + State: 'finalized [4]'. Press Ctrl+C to kill...");
  return nav2_util::CallbackReturn::FAILURE;
}

void DcdcUsbComponent::createServices()
{
  if (_controlEnabled) {
    _setVoltageSrv = create_service<SetVoltageSrv>(
      "~/set_output_voltage",
      std::bind(&DcdcUsbComponent::callback_setOutputVoltage, this, _1, _2));
    RCLCPP_INFO_STREAM(
      get_logger(), "Advertised service '" << _setVoltageSrv->get_service_name() << "'");
  }

  if (_switchesEnabled) {
    auto create = [this](const std::string & srv_name, Switch output, const std::string & name) {
        auto srv = create_service<SetBoolSrv>(
          srv_name,
          [this, output, name](
            const std::shared_ptr<SetBoolSrv::Request> req,
            std::shared_ptr<SetBoolSrv::Response> res) {
            callback_setSwitch(output, name, req, res);
          });
        RCLCPP_INFO_STREAM(get_logger(), "Advertised service '" << srv->get_service_name() << "'");
        return srv;
      };
    _setOutputSrv = create("~/set_output", Switch::MAIN_OUTPUT, "Main output");
    _setAuxSrv = create("~/set_aux_output", Switch::AUX_OUTPUT, "Auxiliary output");
    _setPowerSwitchSrv = create("~/set_power_switch", Switch::POWER_SWITCH, "Power switch");
  }
}

void DcdcUsbComponent::resetServices()
{
  _setVoltageSrv.reset();
  _setOutputSrv.reset();
  _setAuxSrv.reset();
  _setPowerSwitchSrv.reset();
}

void DcdcUsbComponent::release()
{
  stopMainThread();

  std::lock_guard<std::mutex> driver_lock(_driverMux);
  _driver.disconnect();

  std::lock_guard<std::mutex> status_lock(_statusMux);
  _status.reset();
  _lastError = Error::NONE;
  _setpoint = NaN;
}

void DcdcUsbComponent::tryConnect()
{
  const auto now = std::chrono::steady_clock::now();
  if (now < _nextConnection) {
    return;
  }
  _nextConnection = now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(_reconnectInterval_sec));

  Error err = _driver.connect(_timeout_msec);
  double setpoint = NaN;
  if (err == Error::NONE) {
    err = _driver.readSetpoint(setpoint);
    if (err == Error::REJECTED || err == Error::INVALID_REPLY) {
      // Not critical: the measured voltages are still available
      RCLCPP_WARN_STREAM(
        get_logger(), "Cannot read the output voltage set point: " << toString(err));
      err = Error::NONE;
    }
  }
  protocol::Status status;
  if (err == Error::NONE) {
    err = _driver.readStatus(status);
  }
  if (err != Error::NONE) {
    handleCommError("Cannot connect to the converter", err);
    return;
  }

  RCLCPP_INFO(get_logger(), "DCDC-USB connected. Output voltage set point: %.2f V", setpoint);

  std::lock_guard<std::mutex> lock(_statusMux);
  _lastError = Error::NONE;
  _setpoint = setpoint;
  // Note: the measured voltage is used because the firmware adjusts the set point
  if (_commanded && !(std::fabs(status.output_voltage - *_commanded) <= _outputTolerance)) {
    // The converter has been power cycled: the voltage set with the service is lost
    RCLCPP_WARN(
      get_logger(),
      "The output voltage set with the service (%.2f V) is no longer active", *_commanded);
    _commanded.reset();
  }
}

void DcdcUsbComponent::handleCommError(const std::string & action, Error err)
{
  // Always restart from a clean connection: a late reply would be used as the
  // reply to the next request
  _driver.disconnect();

  RCLCPP_ERROR_STREAM_THROTTLE(
    get_logger(), _steadyClock, LOG_THROTTLE_MSEC, action << ": " << toString(err));

  std::lock_guard<std::mutex> lock(_statusMux);
  _status.reset();
  _lastError = err;
  _setpoint = NaN;
}

void DcdcUsbComponent::startMainThread()
{
  // Never overwrite a joinable thread (std::terminate)
  stopMainThread();

  _threadStop = false;
  _nextConnection = std::chrono::steady_clock::now();
  _mainThread = std::thread(&DcdcUsbComponent::mainThreadFunc, this);
}

void DcdcUsbComponent::stopMainThread()
{
  {
    std::lock_guard<std::mutex> lock(_threadMux);
    _threadStop = true;
  }
  _threadCond.notify_all();

  if (_mainThread.joinable()) {
    RCLCPP_DEBUG(get_logger(), "Stopping main thread...");
    _mainThread.join();
    RCLCPP_DEBUG(get_logger(), "... stopped");
  }
}

void DcdcUsbComponent::mainThreadFunc()
{
  RCLCPP_DEBUG(get_logger(), "*** Main thread begin ***");

  // Use a monotonic clock for the loop timing: the node clock can be the
  // simulation time, or jump.
  using clock = std::chrono::steady_clock;
  const auto thread_period = std::chrono::duration_cast<clock::duration>(
    std::chrono::duration<double>(1.0 / _updateFreq));
  auto next_cycle = clock::now();
  auto last_cycle = next_cycle;

  while (rclcpp::ok()) {
    // ----> Read the status of the converter
    auto msg = std::make_unique<StatusMsg>();
    {
      std::lock_guard<std::mutex> driver_lock(_driverMux);
      if (!_driver.isConnected()) {
        tryConnect();
      }
      if (_driver.isConnected()) {
        protocol::Status status;
        const Error err = _driver.readStatus(status);
        if (err != Error::NONE) {
          handleCommError("Error reading the status of the converter", err);
        } else {
          std::lock_guard<std::mutex> lock(_statusMux);
          _status = status;
        }
      }
    }
    // <---- Read the status of the converter

    // ----> Publish the status
    msg->header.stamp = now();
    msg->header.frame_id = _frameId;
    {
      std::lock_guard<std::mutex> lock(_statusMux);
      msg->ready = _status.has_value();
      const protocol::Status status = _status.value_or(protocol::Status());
      msg->input_voltage = _status ? status.input_voltage : NaN;
      msg->output_voltage = _status ? status.output_voltage : NaN;
      msg->ignition_voltage = _status ? status.ignition_voltage : NaN;
      msg->output_setpoint = _setpoint;
      msg->mode = status.mode;
      msg->state = status.state;
      msg->output_enabled = status.output_enabled;
      msg->aux_output_enabled = status.aux_enabled;
      msg->power_switch_on = status.power_switch;
      if (_status) {
        msg->firmware_version =
          std::to_string(status.version_major) + "." + std::to_string(status.version_minor);
      }
    }
    try {
      _statusPub->publish(std::move(msg));
    } catch (const std::exception & ex) {
      // e.g. the context is shut down between the check and the publishing
      RCLCPP_DEBUG_STREAM(get_logger(), "Status publishing error: " << ex.what());
    }
    // <---- Publish the status

    // ----> Thread sleep
    next_cycle += thread_period;
    if (next_cycle < clock::now()) {
      // Overrun: do not try to catch up with a burst of cycles
      next_cycle = clock::now();
    }
    {
      std::unique_lock<std::mutex> lock(_threadMux);
      if (_threadCond.wait_until(lock, next_cycle, [this]() {return _threadStop;})) {
        break;
      }
    }
    // <---- Thread sleep

    // ----> Thread frequency statistics
    const auto cycle = clock::now();
    _avgMainThreadPeriod_sec->addValue(std::chrono::duration<double>(cycle - last_cycle).count());
    last_cycle = cycle;
    // <---- Thread frequency statistics
  }

  RCLCPP_DEBUG(get_logger(), "*** Main thread end ***");
}

void DcdcUsbComponent::callback_setOutputVoltage(
  const std::shared_ptr<SetVoltageSrv::Request> req,
  std::shared_ptr<SetVoltageSrv::Response> res)
{
  res->success = false;
  res->applied_voltage = NaN;

  std::stringstream ss;
  ss.precision(2);
  ss << std::fixed;

  std::lock_guard<std::mutex> driver_lock(_driverMux);

  double applied = NaN;
  const Error err = _driver.isConnected() ?
    _driver.setVoltage(req->voltage, _controlMin, _controlMax, applied) :
    Error::NOT_FOUND;

  if (err != Error::NONE) {
    ss << "Output voltage not changed to " << req->voltage << " V: " << toString(err);
    if (err == Error::OUT_OF_RANGE) {
      ss << ". Allowed range: [" << _controlMin << ", " << _controlMax << "] V";
    } else if (err != Error::NOT_FOUND && err != Error::REJECTED) {
      // The command could have been received even if the reply is missing
      ss.str("");
      ss << "Request of " << req->voltage << " V not confirmed, check the output voltage: "
         << toString(err);
      handleCommError("Error setting the output voltage", err);
    }
    res->message = ss.str();
    RCLCPP_WARN_STREAM(get_logger(), res->message);
    return;
  }

  // ----> Read back the set point
  double setpoint = NaN;
  const Error read_err = _driver.readSetpoint(setpoint);
  {
    std::lock_guard<std::mutex> lock(_statusMux);
    _commanded = applied;
    _setpoint = setpoint;
  }
  if (read_err != Error::NONE) {
    RCLCPP_WARN_STREAM(
      get_logger(), "Cannot read back the output voltage set point: " << toString(read_err));
    if (read_err != Error::REJECTED && read_err != Error::INVALID_REPLY) {
      handleCommError("Error reading the output voltage set point", read_err);
    }
  }
  // <---- Read back the set point

  res->success = true;
  res->applied_voltage = applied;
  ss << "Output voltage set to " << applied << " V (requested " << req->voltage << " V)";
  res->message = ss.str();
  RCLCPP_INFO_STREAM(get_logger(), res->message);
}

void DcdcUsbComponent::callback_setSwitch(
  Switch output, const std::string & name,
  const std::shared_ptr<SetBoolSrv::Request> req,
  std::shared_ptr<SetBoolSrv::Response> res)
{
  std::lock_guard<std::mutex> driver_lock(_driverMux);

  const std::string action = name + (req->data ? " ON" : " OFF");
  const Error err =
    _driver.isConnected() ? _driver.setSwitch(output, req->data) : Error::NOT_FOUND;

  res->success = err == Error::NONE;
  if (res->success) {
    res->message = action + ": accepted by the converter";
    RCLCPP_INFO_STREAM(get_logger(), res->message);
    return;
  }

  if (err == Error::NOT_FOUND || err == Error::REJECTED) {
    res->message = action + " failed: " + toString(err);
  } else {
    // The command could have been received even if the reply is missing
    res->message = action + " not confirmed, check the status of the converter: " + toString(err);
    handleCommError("Error switching an output", err);
  }
  RCLCPP_WARN_STREAM(get_logger(), res->message);
}

void DcdcUsbComponent::callback_updateDiagnostic(
  diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  using diagnostic_msgs::msg::DiagnosticStatus;

  // ----> Lifecycle state
  auto state = this->get_current_state();
  if (state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    stat.summaryf(
      DiagnosticStatus::WARN, "Lifecycle state: %s [%d]", state.label().c_str(),
      static_cast<int>(state.id()));
    return;
  }
  // <---- Lifecycle state

  // ----> Copy the last status
  std::optional<protocol::Status> status;
  std::optional<double> commanded;
  Error last_error;
  double setpoint;
  {
    std::lock_guard<std::mutex> lock(_statusMux);
    status = _status;
    commanded = _commanded;
    last_error = _lastError;
    setpoint = _setpoint;
  }
  // <---- Copy the last status

  stat.add("Connected", status.has_value());
  if (!status) {
    if (last_error == Error::NONE) {
      stat.summary(DiagnosticStatus::WARN, "Connecting to the converter");
    } else {
      stat.summary(DiagnosticStatus::ERROR, "Converter not available: " + toString(last_error));
    }
    return;
  }

  stat.summary(DiagnosticStatus::OK, "Converter connected");

  // ----> Input voltage
  const double in_v = status->input_voltage;
  if (in_v < _inputCriticalLow) {
    stat.mergeSummaryf(DiagnosticStatus::ERROR, "Critical low input voltage: %.2f V", in_v);
  } else if (in_v < _inputWarningLow) {
    stat.mergeSummaryf(DiagnosticStatus::WARN, "Low input voltage: %.2f V", in_v);
  }
  // <---- Input voltage

  // ----> Output voltage
  const double out_v = status->output_voltage;
  const double expected = commanded.value_or(_outputNominal);
  if (!status->output_enabled) {
    stat.mergeSummary(DiagnosticStatus::WARN, "Output disabled");
  } else if (out_v > expected + _outputTolerance) {
    stat.mergeSummaryf(DiagnosticStatus::ERROR, "Output voltage OVER tolerance: %.2f V", out_v);
  } else if (out_v < expected - _outputTolerance) {
    stat.mergeSummaryf(DiagnosticStatus::ERROR, "Output voltage UNDER tolerance: %.2f V", out_v);
  }
  // <---- Output voltage

  // ----> Values
  stat.addf("Input [V]", "%.2f", in_v);
  stat.addf("Ignition [V]", "%.2f", status->ignition_voltage);
  stat.addf("Output [V]", "%.2f", out_v);
  stat.addf("Expected output [V]", "%.2f", expected);
  stat.addf("Output set point [V]", "%.2f", setpoint);
  stat.add("Output enabled", status->output_enabled);
  stat.add("Aux output enabled", status->aux_enabled);
  stat.add("Power switch", status->power_switch);
  stat.add("Mode", protocol::modeToString(status->mode));
  stat.addf("State", "%d", static_cast<int>(status->state));
  stat.addf("Firmware version", "%d.%d", status->version_major, status->version_minor);
  // <---- Values

  // ----> Main thread frequency
  if (_avgMainThreadPeriod_sec && _avgMainThreadPeriod_sec->size() > 0) {
    const double freq = 1.0 / _avgMainThreadPeriod_sec->getAvg();
    stat.addf(
      "Update thread", "Mean Frequency: %.1f Hz (%.1f%%)", freq, 100. * freq / _updateFreq);
    if (freq < 0.8 * _updateFreq) {
      stat.mergeSummary(
        DiagnosticStatus::WARN,
        "Update frequency too low. Consider lowering the value of 'general.update_freq'");
    }
  }
  // <---- Main thread frequency
}

template<typename T>
void DcdcUsbComponent::getParam(
  std::string paramName, T defValue, T & outVal,
  const std::string & description,
  bool read_only, std::string log_info)
{
  try {
    add_parameter(
      paramName, rclcpp::ParameterValue(defValue), description, "",
      read_only);
  } catch (const rclcpp::exceptions::ParameterAlreadyDeclaredException & ex) {
    RCLCPP_DEBUG_STREAM(get_logger(), "Exception: " << ex.what());
  }

  if (!get_parameter(paramName, outVal)) {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "The parameter '"
        << paramName
        << "' is not available or is not valid, using the default value: "
        << defValue);
  }

  if (!log_info.empty()) {
    RCLCPP_INFO_STREAM(get_logger(), log_info << outVal);
  }
}

bool DcdcUsbComponent::getParameters()
{
  RCLCPP_INFO_STREAM(get_logger(), "****** NODE PARAMETERS ******");

  // DEBUG and general parameters
  getDebugParams();

  // COMMUNICATION parameters
  getCommParams();

  // MONITORING parameters
  getMonitorParams();

  // OUTPUT CONTROL parameters
  getControlParams();

  // ----> Validation
  // Note: the conditions are written to detect also NaN values
  bool ok = true;
  auto invalid = [this, &ok](const std::string & msg) {
      RCLCPP_ERROR_STREAM(get_logger(), "Invalid parameter: " << msg);
      ok = false;
    };

  if (!(_updateFreq >= 0.1 && _updateFreq <= 100.0)) {
    invalid("'general.update_freq' must be in [0.1, 100] Hz");
  }
  if (_timeout_msec < 10 || _timeout_msec > 10000) {
    invalid("'comm.timeout_msec' must be in [10, 10000] msec");
  }
  if (!(_reconnectInterval_sec >= 0.1 && _reconnectInterval_sec <= 3600.0)) {
    invalid("'comm.reconnect_interval_sec' must be in [0.1, 3600] sec");
  }
  if (!(_inputCriticalLow >= 0.0 && _inputCriticalLow <= _inputWarningLow &&
    std::isfinite(_inputWarningLow)))
  {
    invalid("'input.critical_low' must be >= 0 and <= 'input.warning_low'");
  }
  if (!(_outputNominal >= protocol::VOUT_MIN && _outputNominal <= protocol::VOUT_MAX)) {
    invalid("'output.nominal_voltage' must be in [5, 24] V");
  }
  if (!(_outputTolerance > 0.0 && std::isfinite(_outputTolerance))) {
    invalid("'output.tolerance' must be > 0");
  }
  if (!(_controlMin >= protocol::VOUT_MIN && _controlMin < _controlMax &&
    _controlMax <= protocol::VOUT_MAX))
  {
    invalid("'control.min_voltage' and 'control.max_voltage' must be in [5, 24] V, with min < max");
  }
  // <---- Validation

  return ok;
}

void DcdcUsbComponent::getDebugParams()
{
  // ----> Debug mode initialization from parameters
  getParam(
    "general.debug_mode", _debugMode, _debugMode,
    "Enable debug messages");

  rcutils_ret_t res = rcutils_logging_set_logger_level(
    get_logger().get_name(), _debugMode ? RCUTILS_LOG_SEVERITY_DEBUG : RCUTILS_LOG_SEVERITY_INFO);
  if (res != RCUTILS_RET_OK) {
    RCLCPP_INFO(get_logger(), "Error setting the logger level");
  } else if (_debugMode) {
    RCLCPP_INFO(get_logger(), "*** Debug Mode enabled ***");
  }

  RCLCPP_DEBUG(
    get_logger(), "[ROS2] Using RMW_IMPLEMENTATION = %s",
    rmw_get_implementation_identifier());
  // <---- Debug mode initialization from parameters

  getParam(
    "general.update_freq", _updateFreq, _updateFreq,
    "Frequency of the status readings [Hz]", true, " * Update frequency [Hz]: ");

  getParam(
    "general.frame_id", _frameId, _frameId,
    "Frame id of the status messages", true, " * Frame id: ");
}

void DcdcUsbComponent::getCommParams()
{
  RCLCPP_INFO(get_logger(), "+++ COMMUNICATION PARAMETERS +++");

  getParam(
    "comm.timeout_msec", _timeout_msec, _timeout_msec,
    "Timeout of a single USB transaction [msec]", true, " * Timeout [msec]: ");

  getParam(
    "comm.reconnect_interval_sec", _reconnectInterval_sec, _reconnectInterval_sec,
    "Time between two connection attempts [sec]", true, " * Reconnection interval [sec]: ");
}

void DcdcUsbComponent::getMonitorParams()
{
  RCLCPP_INFO(get_logger(), "+++ MONITORING PARAMETERS +++");

  getParam(
    "input.critical_low", _inputCriticalLow, _inputCriticalLow,
    "Below this input voltage the diagnostic status is ERROR [V]", true,
    " * Critical low input voltage [V]: ");

  getParam(
    "input.warning_low", _inputWarningLow, _inputWarningLow,
    "Below this input voltage the diagnostic status is WARN [V]", true,
    " * Warning low input voltage [V]: ");

  getParam(
    "output.nominal_voltage", _outputNominal, _outputNominal,
    "Expected output voltage, as configured with the jumpers [V]", true,
    " * Nominal output voltage [V]: ");

  getParam(
    "output.tolerance", _outputTolerance, _outputTolerance,
    "Tolerance on the output voltage [V]", true, " * Output voltage tolerance [V]: +/- ");
}

void DcdcUsbComponent::getControlParams()
{
  RCLCPP_INFO(get_logger(), "+++ OUTPUT CONTROL PARAMETERS +++");

  getParam(
    "control.enabled", _controlEnabled, _controlEnabled,
    "Allow changing the output voltage with the 'set_output_voltage' service");
  RCLCPP_INFO_STREAM(
    get_logger(), " * Output voltage control: " << (_controlEnabled ? "ENABLED" : "disabled"));

  getParam(
    "control.switches_enabled", _switchesEnabled, _switchesEnabled,
    "Allow switching the outputs with the 'set_output', 'set_aux_output' and "
    "'set_power_switch' services");
  RCLCPP_INFO_STREAM(
    get_logger(), " * Output switches control: " << (_switchesEnabled ? "ENABLED" : "disabled"));

  getParam(
    "control.min_voltage", _controlMin, _controlMin,
    "Minimum output voltage that can be requested [V]", true, " * Min. output voltage [V]: ");

  getParam(
    "control.max_voltage", _controlMax, _controlMax,
    "Maximum output voltage that can be requested [V]", true, " * Max. output voltage [V]: ");
}

}  // namespace dcdc

#include <rclcpp_components/register_node_macro.hpp>  // NOLINT
RCLCPP_COMPONENTS_REGISTER_NODE(dcdc::DcdcUsbComponent)
