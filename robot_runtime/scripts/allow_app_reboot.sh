#!/usr/bin/env bash
# Run once on the robot: lets the app's "Perkrauti" button restart it without a password.
# It allows exactly one command, "systemctl reboot", for this user and nothing else.
set -e
rule=$(mktemp)
echo "$(id -un) ALL=(root) NOPASSWD: /usr/bin/systemctl reboot" > "$rule"
sudo visudo -cf "$rule"
sudo install -m 440 -o root -g root "$rule" /etc/sudoers.d/picarx-reboot
rm -f "$rule"
echo "Done. To undo: sudo rm /etc/sudoers.d/picarx-reboot"
