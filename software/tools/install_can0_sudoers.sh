#!/usr/bin/env bash
# One-time install: allow the can0 rebuild script to run with sudo without a password.
# Usage: sudo bash install_can0_sudoers.sh
set -eu
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
USER_NAME="${SUDO_USER:-$(id -un)}"
DST=/usr/local/sbin/linkerhand-can0-restart
[ "$(id -u)" -eq 0 ] || { echo "Please run with sudo: sudo bash $0"; exit 1; }
install -o root -g root -m 0755 "$HERE/can0_restart.sh" "$DST"
echo "$USER_NAME ALL=(root) NOPASSWD: $DST" > /etc/sudoers.d/linkerhand-can0
chmod 0440 /etc/sudoers.d/linkerhand-can0
visudo -cf /etc/sudoers.d/linkerhand-can0
echo "✅ Installed: $USER_NAME can now run  sudo $DST  without a password"
echo "   After updating can0_restart.sh, rerun this script to sync it."
