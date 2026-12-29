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

#include "battery_guard_component.hpp"

#include <spawn.h>
#include <sys/wait.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <utility>

using std::placeholders::_1;

extern char ** environ;

namespace dcdc
{

using State = tools::BatteryLogic::State;

namespace
{
constexpr double NaN = std::numeric_limits<double>::quiet_NaN();
constexpr std::chrono::milliseconds TIMER_PERIOD(200);
constexpr double PUBLISH_PERIOD_SEC = 1.0;
constexpr double RETRY_PERIOD_SEC = 10.0;

// Monotonic clock: a jump of the system time must not cause, or delay, a shutdown
double steadyNow()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
         .count();
}

std::string toText(const std::vector<std::string> & command)
{
  std::string text;
  for (const auto & arg : command) {
    text += (text.empty() ? "" : " ") + arg;
  }
  return text;
}
}  // namespace

BatteryGuardComponent::BatteryGuardComponent(const rclcpp::NodeOptions & options)
: nav2_util::LifecycleNode("dcdc_usb_battery_guard", "", options),
  _diagUpdater(this)
{
  RCLCPP_INFO(get_logger(), "***********************************************");
  RCLCPP_INFO(get_logger(), "  DCDC-USB Battery Guard Lifecycle Component   ");
  RCLCPP_INFO(get_logger(), "***********************************************");
  RCLCPP_INFO(get_logger(), " * namespace: %s", get_namespace());
  RCLCPP_INFO(get_logger(), " * node name: %s", get_name());
  RCLCPP_INFO(get_logger(), "***********************************************");

  _diagUpdater.add(
    "DCDC-USB Battery Guard Diagnostic", this,
    &BatteryGuardComponent::callback_updateDiagnostic);
  _diagUpdater.setHardwareID("DCDC-USB");
}

nav2_util::CallbackReturn BatteryGuardComponent::on_configure(const lc::State &)
{
  try {
    if (!getParameters()) {
      return nav2_util::CallbackReturn::FAILURE;
    }
  } catch (const std::exception & ex) {
    // e.g. a parameter with the wrong type in the YAML file
    RCLCPP_ERROR_STREAM(get_logger(), "Error reading the parameters: " << ex.what());
    return nav2_util::CallbackReturn::FAILURE;
  }

  _permissionsOk = _dryRun || checkPermissions();
  if (!_permissionsOk) {
    RCLCPP_ERROR(
      get_logger(),
      "The user cannot shut down the computer: run 'scripts/allow_shutdown.sh'. The low battery "
      "warnings are active, but the shutdown will fail");
  }

  // Latched: a node started during the countdown receives the last status
  rclcpp::PublisherOptions pub_opt;
  pub_opt.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  _shutdownPub = create_publisher<ShutdownMsg>(
    "~/shutdown_status", rclcpp::QoS(1).transient_local(), pub_opt);

  RCLCPP_INFO(get_logger(), " + State: 'inactive [2]'");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn BatteryGuardComponent::on_activate(const lc::State &)
{
  _logic = std::make_unique<tools::BatteryLogic>(_cfg);
  _voltage.reset();
  _commandSent = false;
  _failures = 0;
  _nextAttempt = 0.0;
  _nextPublish = 0.0;

  _shutdownPub->on_activate();
  _statusSub = create_subscription<StatusMsg>(
    "dcdc_usb/status", rclcpp::QoS(10),
    std::bind(&BatteryGuardComponent::callback_status, this, _1));
  _timer = create_wall_timer(
    TIMER_PERIOD, std::bind(&BatteryGuardComponent::callback_timer, this));

  createBond();

  RCLCPP_INFO_STREAM(
    get_logger(), "Monitoring the battery voltage on '" << _statusSub->get_topic_name() << "'");
  RCLCPP_INFO(get_logger(), " + State: 'active [3]'");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn BatteryGuardComponent::on_deactivate(const lc::State &)
{
  if (_logic && _logic->state() == State::PENDING) {
    RCLCPP_WARN(get_logger(), "Node deactivated: shutdown countdown stopped");
    // Do not leave a latched countdown
    _logic = std::make_unique<tools::BatteryLogic>(_cfg);
    publishStatus(steadyNow());
  }
  release();
  _shutdownPub->on_deactivate();
  destroyBond();

  RCLCPP_INFO(get_logger(), " + State: 'inactive [2]'");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn BatteryGuardComponent::on_cleanup(const lc::State &)
{
  release();
  _shutdownPub.reset();

  RCLCPP_INFO(get_logger(), " + State: 'unconfigured [1]'");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn BatteryGuardComponent::on_shutdown(const lc::State &)
{
  release();
  _shutdownPub.reset();
  destroyBond();

  RCLCPP_INFO(get_logger(), " + State: 'finalized [4]'");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn BatteryGuardComponent::on_error(const lc::State &)
{
  release();
  _shutdownPub.reset();
  destroyBond();

  RCLCPP_ERROR(get_logger(), " + State: 'finalized [4]' after an error");
  return nav2_util::CallbackReturn::FAILURE;
}

void BatteryGuardComponent::release()
{
  _timer.reset();
  _statusSub.reset();
  _logic.reset();
  _voltage.reset();
}

void BatteryGuardComponent::callback_status(const StatusMsg::ConstSharedPtr msg)
{
  if (msg->ready && std::isfinite(msg->input_voltage)) {
    _voltage = msg->input_voltage;
    _voltageTime = steadyNow();
  } else {
    _voltage.reset();
  }
}

std::optional<double> BatteryGuardComponent::batteryVoltage(double now) const
{
  if (!_voltage || now - _voltageTime > _statusTimeout || *_voltage < _minValidVoltage) {
    return std::nullopt;
  }
  return _voltage;
}

void BatteryGuardComponent::callback_timer()
{
  const double now = steadyNow();
  const auto voltage = batteryVoltage(now);
  const State prev = _logic->state();
  const State state = _logic->update(now, voltage);

  if (state != prev) {
    switch (state) {
      case State::NORMAL:
        if (prev == State::PENDING) {
          RCLCPP_WARN(get_logger(), "Battery voltage recovered: shutdown canceled");
        } else {
          RCLCPP_INFO(get_logger(), "Low battery not confirmed");
        }
        break;
      case State::LOW:
        RCLCPP_WARN(
          get_logger(), "Low battery: %.2f V. Waiting %.0f sec for confirmation",
          voltage.value_or(NaN), _cfg.confirm_time);
        break;
      case State::PENDING:
        RCLCPP_ERROR(
          get_logger(), "LOW BATTERY CONFIRMED: %.2f V. The computer will be shut down in %.0f sec",
          voltage.value_or(NaN), _cfg.grace_time);
        break;
      case State::SHUTTING_DOWN:
        RCLCPP_FATAL(get_logger(), "LOW BATTERY: shutting down the computer");
        break;
    }
    _diagUpdater.force_update();
  }

  // Publish before sending the command, to inform the other nodes
  if (state != prev || now >= _nextPublish) {
    publishStatus(now);
    _nextPublish = now + PUBLISH_PERIOD_SEC;
  }

  if (state == State::SHUTTING_DOWN) {
    handleShutdown(now);
  }
}

void BatteryGuardComponent::publishStatus(double now)
{
  auto msg = std::make_unique<ShutdownMsg>();
  msg->header.stamp = this->now();
  switch (_logic->state()) {
    case State::NORMAL:
      msg->state = ShutdownMsg::STATE_NORMAL;
      break;
    case State::LOW:
      msg->state = ShutdownMsg::STATE_LOW;
      break;
    case State::PENDING:
      msg->state = ShutdownMsg::STATE_PENDING;
      break;
    case State::SHUTTING_DOWN:
      msg->state = ShutdownMsg::STATE_SHUTTING_DOWN;
      break;
  }
  msg->battery_voltage = batteryVoltage(now).value_or(NaN);
  msg->shutdown_voltage = _cfg.shutdown_voltage;
  msg->time_to_shutdown = _logic->timeToShutdown(now).value_or(NaN);
  msg->dry_run = _dryRun;
  _shutdownPub->publish(std::move(msg));
}

pid_t BatteryGuardComponent::startCommand(const std::vector<std::string> & command)
{
  // No shell is involved: the arguments are used as they are
  std::vector<char *> argv;
  for (const auto & arg : command) {
    argv.push_back(const_cast<char *>(arg.c_str()));
  }
  argv.push_back(nullptr);

  pid_t pid = -1;
  return posix_spawnp(&pid, argv[0], nullptr, nullptr, argv.data(), environ) == 0 ? pid : -1;
}

bool BatteryGuardComponent::checkPermissions()
{
  if (_command.size() < 2 || _command[0] != "sudo") {
    return true;  // Custom command: it cannot be verified without running it
  }

  // `sudo -l <command>` only verifies the permission, the command is not executed
  std::vector<std::string> check = {"sudo", "-n", "-l"};
  for (size_t i = 1; i < _command.size(); i++) {
    if (_command[i] != "-n") {
      check.push_back(_command[i]);
    }
  }
  const pid_t pid = startCommand(check);
  int status = 0;
  return pid > 0 && waitpid(pid, &status, 0) == pid && WIFEXITED(status) &&
         WEXITSTATUS(status) == 0;
}

void BatteryGuardComponent::handleShutdown(double now)
{
  // ----> Result of the running command
  if (_pid > 0) {
    int status = 0;
    const pid_t res = waitpid(_pid, &status, WNOHANG);
    if (res == 0) {
      return;  // Still running
    }
    _pid = -1;
    _commandSent = res > 0 && WIFEXITED(status) && WEXITSTATUS(status) == 0;
    if (!_commandSent) {
      _failures++;
      RCLCPP_FATAL_STREAM(
        get_logger(), "SHUTDOWN FAILED. Command: '" << toText(_command) << "'. New attempt in "
                                                    << RETRY_PERIOD_SEC << " sec");
    }
  }
  // <---- Result of the running command

  if (_commandSent || now < _nextAttempt) {
    return;
  }
  _nextAttempt = now + RETRY_PERIOD_SEC;

  if (_dryRun) {
    RCLCPP_WARN_STREAM(get_logger(), "DRY RUN, command not executed: '" << toText(_command) << "'");
    _commandSent = true;
    return;
  }

  _pid = startCommand(_command);
  if (_pid < 0) {
    _failures++;
    RCLCPP_FATAL_STREAM(
      get_logger(), "SHUTDOWN FAILED. Cannot start the command: '" << toText(_command) << "'");
  }
}

void BatteryGuardComponent::callback_updateDiagnostic(
  diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  using diagnostic_msgs::msg::DiagnosticStatus;

  auto state = this->get_current_state();
  if (state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE || !_logic) {
    stat.summaryf(
      DiagnosticStatus::WARN, "Lifecycle state: %s [%d]", state.label().c_str(),
      static_cast<int>(state.id()));
    return;
  }

  const double now = steadyNow();
  const auto voltage = batteryVoltage(now);

  switch (_logic->state()) {
    case State::NORMAL:
      stat.summary(DiagnosticStatus::OK, "Battery OK");
      break;
    case State::LOW:
      stat.summary(DiagnosticStatus::WARN, "Low battery, waiting for confirmation");
      break;
    case State::PENDING:
      stat.summaryf(
        DiagnosticStatus::ERROR, "Low battery: shutdown in %.0f sec",
        _logic->timeToShutdown(now).value_or(0.0));
      break;
    case State::SHUTTING_DOWN:
      stat.summary(DiagnosticStatus::ERROR, "Low battery: shutting down");
      break;
  }

  if (!voltage) {
    if (_voltage && *_voltage < _minValidVoltage) {
      stat.mergeSummaryf(
        DiagnosticStatus::WARN, "Battery voltage not plausible, ignored: %.2f V", *_voltage);
    } else {
      stat.mergeSummary(
        DiagnosticStatus::ERROR, "Battery voltage not available: the computer is NOT protected");
    }
  }
  if (!_permissionsOk) {
    stat.mergeSummary(DiagnosticStatus::ERROR, "No permission to shut down the computer");
  }
  if (_failures > 0) {
    stat.mergeSummaryf(DiagnosticStatus::ERROR, "Shutdown command failed %d times", _failures);
  }
  if (_dryRun) {
    stat.mergeSummary(DiagnosticStatus::WARN, "Dry run: the computer is NOT protected");
  }

  stat.addf("Battery [V]", "%.2f", voltage.value_or(NaN));
  stat.addf("Shutdown voltage [V]", "%.2f", _cfg.shutdown_voltage);
}

template<typename T>
void BatteryGuardComponent::getParam(
  const std::string & name, T & value, const std::string & description)
{
  if (!has_parameter(name)) {
    add_parameter(name, rclcpp::ParameterValue(value), description, "", true);
  }
  get_parameter(name, value);
}

bool BatteryGuardComponent::getParameters()
{
  RCLCPP_INFO(get_logger(), "****** NODE PARAMETERS ******");

  getParam(
    "battery.shutdown_voltage", _cfg.shutdown_voltage,
    "Below this voltage the shutdown procedure starts [V]");
  getParam(
    "battery.hysteresis", _cfg.hysteresis,
    "The countdown stops if the voltage goes back over 'shutdown_voltage + hysteresis' [V]");
  getParam(
    "battery.min_valid_voltage", _minValidVoltage,
    "Lower voltages are ignored: the computer is not powered by the battery [V]");
  getParam(
    "battery.status_timeout_sec", _statusTimeout,
    "The voltage is not available if no status is received for this time [sec]");
  getParam(
    "shutdown.confirm_time_sec", _cfg.confirm_time,
    "The voltage must be low for this time to start the countdown [sec]");
  getParam(
    "shutdown.grace_time_sec", _cfg.grace_time,
    "Duration of the countdown before the shutdown [sec]");
  getParam("shutdown.dry_run", _dryRun, "Do everything except the shutdown");
  getParam("shutdown.command", _command, "Shutdown command, one element for each argument");

  RCLCPP_INFO(
    get_logger(), " * Shutdown voltage: %.2f V (+ %.2f V to recover)", _cfg.shutdown_voltage,
    _cfg.hysteresis);
  RCLCPP_INFO(get_logger(), " * Min. valid voltage: %.2f V", _minValidVoltage);
  RCLCPP_INFO(get_logger(), " * Status timeout: %.1f sec", _statusTimeout);
  RCLCPP_INFO(
    get_logger(), " * Confirmation: %.1f sec - Countdown: %.1f sec", _cfg.confirm_time,
    _cfg.grace_time);
  RCLCPP_INFO_STREAM(
    get_logger(), " * Command: '" << toText(_command) << "'" << (_dryRun ? " [DRY RUN]" : ""));

  // ----> Validation
  // Note: the conditions are written to detect also NaN values
  bool ok = true;
  auto invalid = [this, &ok](const std::string & msg) {
      RCLCPP_ERROR_STREAM(get_logger(), "Invalid parameter: " << msg);
      ok = false;
    };

  if (!(_minValidVoltage >= 0.0 && _minValidVoltage < _cfg.shutdown_voltage &&
    _cfg.shutdown_voltage <= 34.0))
  {
    invalid(
      "'battery.min_valid_voltage' must be >= 0 and < 'battery.shutdown_voltage', that must be "
      "<= 34 V");
  }
  if (!(_cfg.hysteresis >= 0.0 && _cfg.hysteresis <= 10.0)) {
    invalid("'battery.hysteresis' must be in [0, 10] V");
  }
  if (!(_statusTimeout >= 0.5 && _statusTimeout <= 60.0)) {
    invalid("'battery.status_timeout_sec' must be in [0.5, 60] sec");
  }
  if (!(_cfg.confirm_time >= 0.0 && _cfg.confirm_time <= 600.0)) {
    invalid("'shutdown.confirm_time_sec' must be in [0, 600] sec");
  }
  if (!(_cfg.grace_time >= 0.0 && _cfg.grace_time <= 600.0)) {
    invalid("'shutdown.grace_time_sec' must be in [0, 600] sec");
  }
  if (_command.empty() || _command[0].empty()) {
    invalid("'shutdown.command' cannot be empty");
  }
  // <---- Validation

  return ok;
}

}  // namespace dcdc

#include <rclcpp_components/register_node_macro.hpp>  // NOLINT
RCLCPP_COMPONENTS_REGISTER_NODE(dcdc::BatteryGuardComponent)
