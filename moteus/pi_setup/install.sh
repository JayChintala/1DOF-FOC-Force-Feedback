#!/bin/sh
# Install the moteus CAN setup on the Pi (run from this folder, needs sudo).
#
#   10-moteusN.link          name each fdcanusb by its serial -> moteus1 / moteus2
#   moteus-can-up@.service   bring the link up as CAN-FD on boot and on USB hot-plug
#   moteus-can-check         after bring-up, log which moteus ID answered
#
# The adapter serials are in the .link files. If an adapter is replaced,
# edit its serial there (find it with: udevadm info /sys/class/net/<if> | grep SERIAL_SHORT).
#
# Undo:
#   sudo systemctl disable moteus-can-up@moteus1 moteus-can-up@moteus2
#   sudo rm /etc/systemd/network/10-moteus[12].link /etc/systemd/system/moteus-can-up@.service \
#           /usr/local/bin/moteus-can-check
#   sudo systemctl daemon-reload && sudo udevadm control --reload
set -e
cd "$(dirname "$0")"
sudo install -m 644 10-moteus1.link 10-moteus2.link /etc/systemd/network/
sudo install -m 755 moteus-can-check /usr/local/bin/
sudo install -m 644 moteus-can-up@.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable moteus-can-up@moteus1.service moteus-can-up@moteus2.service
sudo udevadm control --reload
echo "Installed. Replug the adapters (or reboot) to apply the names."
