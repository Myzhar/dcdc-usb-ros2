^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for the dcdc-usb-ros2 packages
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Unreleased
----------
* First ROS 2 version of the DCDC-USB driver, replacing the ROS 1 package
  ``ros_dcdc_usb``.
* ``dcdc_usb_component`` lifecycle component: status topic, diagnostics and
  automatic reconnection to the converter.
* New ``set_output_voltage`` service to change the output voltage, disabled by
  default and restricted to a configurable range.
* New ``set_output``, ``set_aux_output`` and ``set_power_switch`` services,
  disabled by default.
* ``dcdc_usb_interfaces`` package with the ``DcdcUsbStatus`` message and the
  ``SetOutputVoltage`` service.
* ``dcdc_usb_bringup`` package with the launch files and the default
  parameters.
* udev rule, and scripts to install and remove it, to run the node without
  ``sudo``.
* README with an animated diagram of the node lifecycle.
