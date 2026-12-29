#!/bin/bash -e
#
# Allow a user to shut down the computer without password, as required by the
# `dcdc_usb_battery_guard` node. Only the `systemctl poweroff` command is allowed.
#
# Usage: ./allow_shutdown.sh [user]     (default: current user)

TARGET_USER="${1:-${SUDO_USER:-$(id -un)}}"
RULE_FILE="/etc/sudoers.d/dcdc-usb-shutdown"

id -u "${TARGET_USER}" > /dev/null

TMP_FILE="$(mktemp)"
trap 'rm -f "${TMP_FILE}"' EXIT
echo "${TARGET_USER} ALL=(root) NOPASSWD: /usr/bin/systemctl poweroff" > "${TMP_FILE}"

# A wrong file in /etc/sudoers.d can block sudo: verify it before the installation
/usr/sbin/visudo -cf "${TMP_FILE}"

sudo install -o root -g root -m 0440 "${TMP_FILE}" "${RULE_FILE}"
echo "Done. '${TARGET_USER}' can run 'sudo systemctl poweroff' without password"
