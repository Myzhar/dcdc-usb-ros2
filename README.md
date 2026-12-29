# dcdc-usb-ros2
ROS 2 node to monitor and control the DCDC-USB intelligent DC-DC converter with USB interface: https://www.mini-box.com/DCDC-USB

It replaces the ROS 1 package [ros_dcdc_usb](https://github.com/Myzhar/ros_dcdc_usb).

> **Warning**: the control services have been tested only with a simulated converter. Verify them
> on the bench, with no load connected, before using them on a robot.

## Packages

| Package | Content |
| --- | --- |
| `dcdc_usb_component` | Lifecycle components: driver of the converter and battery guard |
| `dcdc_usb_interfaces` | Messages and services |
| `dcdc_usb_bringup` | Launch files and default parameters |
| `dcdc_usb_ros2` | Meta package |

## Installation

Developed and tested on ROS 2 Jazzy. Other distributions give a warning during the build.

```bash
cd ~/ros2_ws/src
git clone https://github.com/Myzhar/dcdc-usb-ros2.git
cd ..
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args=-DCMAKE_BUILD_TYPE=Release
source ./install/local_setup.bash
```

### udev rule

Install the udev rule to use the converter without `sudo`:

```bash
cd ~/ros2_ws/src/dcdc-usb-ros2/scripts
./create_udev_rules.sh
```

The user must belong to the `plugdev` group: `sudo usermod -aG plugdev $USER`, then log out and
log in again. Use `./delete_udev_rules.sh` to remove the rule.

## Usage

Start the node and activate it automatically with the Nav2 lifecycle manager:

```bash
ros2 launch dcdc_usb_bringup dcdc_usb_with_mgr.launch.py
```

or start only the node, and handle its lifecycle manually:

```bash
ros2 launch dcdc_usb_bringup dcdc_usb.launch.py
ros2 lifecycle set /dcdc_usb configure
ros2 lifecycle set /dcdc_usb activate
```

> **Warning**: both launch files also start the [battery guard](#battery-guard), that **shuts down the
> computer running it** when the battery is low. Add `battery_guard:=false` to disable it, for example
> when the converter is connected to a development computer.

| Launch argument | Default | Description |
| --- | --- | --- |
| `cfg_path` | `params/default_params.yaml` | Configuration file of the driver |
| `battery_guard` | `true` | Start the battery guard |
| `guard_cfg_path` | `params/battery_guard.yaml` | Configuration file of the battery guard |
| `node_name` | `dcdc_usb` | Name of the driver node, only for `dcdc_usb.launch.py` |

The nodes run directly on the computer connected to the converter, **not inside a Docker container**:
from a container, the default shutdown command of the battery guard does not turn off the computer.

The node can be activated before the converter is connected, and it reconnects automatically if the
converter is unplugged. If more than one converter is connected, only the first one found is used.

### Lifecycle

![Lifecycle of the dcdc_usb node](docs/lifecycle.svg)

### Topics

| Topic | Type | Description |
| --- | --- | --- |
| `~/status` | `dcdc_usb_interfaces/msg/DcdcUsbStatus` | Voltages and status of the converter. `ready` is false, and the voltages are NaN, when the converter is not available |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Connection, input voltage and output voltage checks |

### Output voltage control

| Service | Type |
| --- | --- |
| `~/set_output_voltage` | `dcdc_usb_interfaces/srv/SetOutputVoltage` |

**A wrong output voltage can damage the devices powered by the converter**, so the service is
available only if `control.enabled` is `true`, and requests outside
[`control.min_voltage`, `control.max_voltage`] are rejected.

```bash
ros2 service call /dcdc_usb/set_output_voltage dcdc_usb_interfaces/srv/SetOutputVoltage "{voltage: 12.2}"
```

- The change is volatile: the voltage set with the jumpers is restored when the converter is power
  cycled. Stopping the node does not change the output voltage.
- The converter supports 256 discrete levels, with steps from about 0.02 V at 5 V to 0.5 V at 24 V.
  The nearest level inside the limits is used, and returned in `applied_voltage`.

### Output switches

| Service | Type | Description |
| --- | --- | --- |
| `~/set_output` | `std_srvs/srv/SetBool` | Main output (Vout) |
| `~/set_aux_output` | `std_srvs/srv/SetBool` | Auxiliary output (Vaux) |
| `~/set_power_switch` | `std_srvs/srv/SetBool` | Motherboard power switch (PSW) |

**If the computer running the node is powered by the converter, these services can turn it off, and
it cannot turn itself on again.** They are available only if `control.switches_enabled` is `true`.

```bash
ros2 service call /dcdc_usb/set_aux_output std_srvs/srv/SetBool "{data: true}"
```

- A successful reply means that the converter accepted the command: check the result on `~/status`.
- `~/set_power_switch` does not generate a pulse: send `true`, then `false`, to press and release
  the power button.

To change the permanent settings of the converter use the
[Mini-Box software](https://www.mini-box.com/DCDC-USB). The node never writes them: the flash memory
of the converter supports only 10000 writes.

### Parameters

| Parameter | Default | Description |
| --- | --- | --- |
| `general.update_freq` | `10.0` | Frequency of the status readings [Hz] |
| `general.frame_id` | `dcdc_usb` | Frame id of the status messages |
| `general.debug_mode` | `false` | Enable debug messages |
| `comm.timeout_msec` | `1000` | Timeout of a single USB transaction [msec] |
| `comm.reconnect_interval_sec` | `1.0` | Time between two connection attempts [sec] |
| `input.critical_low` | `11.4` | Below this input voltage the diagnostic is ERROR [V] |
| `input.warning_low` | `12.0` | Below this input voltage the diagnostic is WARN [V] |
| `output.nominal_voltage` | `12.0` | Expected output voltage, as configured with the jumpers [V] |
| `output.tolerance` | `0.3` | Tolerance on the output voltage [V] |
| `control.enabled` | `false` | Enable the `set_output_voltage` service |
| `control.switches_enabled` | `false` | Enable the `set_output`, `set_aux_output` and `set_power_switch` services |
| `control.min_voltage` | `11.4` | Minimum voltage that can be requested [V], at least 5 |
| `control.max_voltage` | `12.6` | Maximum voltage that can be requested [V], at most 24 |

The default input thresholds are for a 4S LiFePO4 battery (12.8 V nominal): change them for other
batteries.

## Battery guard

The `dcdc_usb_battery_guard` node shuts down the computer running it (e.g. an NVIDIA
Jetson) when the battery connected to the input of the converter is low. It starts with the
driver, unless `battery_guard:=false` is used, and must run **on the computer to be shut down**.

Allow the user to run `systemctl poweroff` without password, only once. Without this permission the
node only gives the low battery warnings:

```bash
cd ~/ros2_ws/src/dcdc-usb-ros2/scripts
./allow_shutdown.sh
```

The guard has its own lifecycle manager, so it is active even if the driver is not, and a failure of
the driver does not stop a countdown.

| State | Condition | Next |
| --- | --- | --- |
| `NORMAL` | Voltage OK, or not available | `LOW` below `battery.shutdown_voltage` |
| `LOW` | Low voltage, not confirmed | `PENDING` after `shutdown.confirm_time_sec`, `NORMAL` if the voltage recovers |
| `PENDING` | Low battery confirmed, countdown running | `SHUTTING_DOWN` after `shutdown.grace_time_sec`, `NORMAL` if the voltage recovers |
| `SHUTTING_DOWN` | Shutdown command sent, repeated if it fails | |

The state and the countdown are published on `~/shutdown_status`
(`dcdc_usb_interfaces/msg/ShutdownStatus`, latched). The other nodes should subscribe to it, and stop
the robot and save their data when the state is `PENDING`.

To stop the countdown manually, pause the node with its lifecycle manager (`command: 2` to resume):

```bash
ros2 service call /lifecycle_manager_battery_guard/manage_nodes nav2_msgs/srv/ManageLifecycleNodes "{command: 1}"
```

Do not use `ros2 lifecycle set ... deactivate`: the lifecycle manager activates the node again, and the
countdown restarts.

A missing voltage never starts a shutdown, but it does not stop a countdown already running: check
`/diagnostics` to be sure that the computer is protected.

| Parameter | Default | Description |
| --- | --- | --- |
| `battery.shutdown_voltage` | `11.4` | Below this voltage the shutdown procedure starts [V] |
| `battery.hysteresis` | `0.6` | The countdown stops over `shutdown_voltage + hysteresis` [V] |
| `battery.min_valid_voltage` | `6.0` | Lower voltages are ignored: the computer has another power source [V] |
| `battery.status_timeout_sec` | `5.0` | Maximum age of the battery voltage [sec] |
| `shutdown.confirm_time_sec` | `10.0` | Time to confirm the low battery, to ignore the drops caused by the motors [sec] |
| `shutdown.grace_time_sec` | `30.0` | Duration of the countdown [sec] |
| `shutdown.dry_run` | `false` | Do everything except the shutdown |
| `shutdown.command` | `sudo -n /usr/bin/systemctl poweroff` | Shutdown command, as a list of arguments |

- **Test it before relying on it**: first with `shutdown.dry_run`, then with a real shutdown.
- The default values are for a 4S LiFePO4 battery with a 10 V discharge cut-off: a shutdown at 11.4 V,
  canceled only if the voltage goes back to 12.0 V.
- The converter measures its input in steps of about 0.16 V: compare the reading with a multimeter
  near the shutdown voltage.
- Set `battery.shutdown_voltage` over the voltage at which the converter, or the battery protection
  circuit, cuts the power, with enough margin for the whole procedure.
- The converter stays on after the shutdown and keeps using the battery: disconnect it.
- Do not run it inside a Docker container: the default command does not shut down the host.

## Hardware notes

From the Mini-Box [knowledge base](https://minibox.official.support/kb/search?q=DCDC-USB):

- The converter has **no reverse polarity protection**: check the wiring before connecting the
  battery ([source](https://minibox.official.support/kb/article/56-Does-the-DCDC-USB-Open-UPS-and-the-picoPSU-series-have-reverse-polarity-protection)).
- Do not connect the outputs of two converters in parallel
  ([source](https://minibox.official.support/kb/article/41-Can-two-DCDC-USB-can-be-used-in-parallel)).
- The converter does not signal over USB that it is about to shut down
  ([source](https://minibox.official.support/kb/article/71-Is-there-any-way-to-get-the-USB-port-to-provide-signaling-to-a-computer-when-shutdown-is-approaching)).
  Use the [battery guard](#battery-guard) to shut down the computer in time.
- In automotive mode the output is switched off after the HARDOFF time, regardless of the node.
- The UPS mode does not charge the battery
  ([source](https://minibox.official.support/kb/article/19-The-DCDC-USB-has-an-UPS-mode.-Will-it-charge-batteries)).

## From ROS 1

| `ros_dcdc_usb` | `dcdc-usb-ros2` |
| --- | --- |
| Topic `dcdc_usb_status` | `~/status` |
| `criticalLowInput` | `input.critical_low` |
| `warningLowInput` | `input.warning_low` |
| `output` | `output.nominal_voltage` |
| `outputToll` | `output.tolerance` |

## References

- [DCDC-USB quick installation guide](https://resources.mini-box.com/online/PWR-DCDC-USB/PWR-DCDC-USB-manual.pdf)
- [DCDC-USB advanced USB configuration manual](https://resources.mini-box.com/online/PWR-DCDC-USB/PWR-DCDC-USB-Advanced-USB-configuration-manual.pdf)
- [DCDC-USB LED blink codes](https://resources.mini-box.com/online/PWR-DCDC-USB/DCDC-USB-blink-codes.pdf)
- [DCDC-USB Windows software source code, with the USB messages](https://resources.mini-box.com/online/PWR-DCDC-USB/DCDC-USB-Pro-src.zip)
- [Mini-Box Linux tool](https://github.com/mini-box/dcdc-usb)
