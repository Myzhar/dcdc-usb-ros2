#!/bin/bash -e

RULES_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../rules" && pwd)"

echo "Copying 60-dcdc-usb.rules to /etc/udev/rules.d/"
sudo cp "${RULES_DIR}/60-dcdc-usb.rules" /etc/udev/rules.d/

echo "Reloading the udev rules"
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb

echo "Done. The user must belong to the 'plugdev' group: sudo usermod -aG plugdev \$USER"
