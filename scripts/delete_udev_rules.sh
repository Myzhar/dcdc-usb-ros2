#!/bin/bash -e

echo "Removing /etc/udev/rules.d/60-dcdc-usb.rules"
sudo rm -f /etc/udev/rules.d/60-dcdc-usb.rules

echo "Reloading the udev rules"
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb

echo "Done"
