#!/bin/bash -e

echo "Removing /etc/sudoers.d/dcdc-usb-shutdown"
sudo rm -f /etc/sudoers.d/dcdc-usb-shutdown

echo "Done"
