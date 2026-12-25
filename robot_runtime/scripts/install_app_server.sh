#!/usr/bin/env bash
# Run once on the robot: starts the app server now and at every boot (as this user).
# Undo: systemctl --user disable --now picarx-app
set -e
UNIT="$HOME/.config/systemd/user/picarx-app.service"
mkdir -p "$(dirname "$UNIT")"
cat >"$UNIT" <<UNIT_END
[Unit]
Description=PiCar-X Android app server

[Service]
ExecStart=$HOME/robot_runtime/scripts/start_app_server.sh
# stops everything it started too: the robot must not drive on without STOP
KillMode=control-group
Restart=on-failure
RestartSec=3

[Install]
WantedBy=default.target
UNIT_END
loginctl enable-linger "$USER" || sudo loginctl enable-linger "$USER"
systemctl --user daemon-reload
systemctl --user enable picarx-app
systemctl --user restart picarx-app
for _ in $(seq 20); do [ -s "$HOME/robot_runtime/app_key" ] && break; sleep 1; done
systemctl --user --no-pager --lines=5 status picarx-app || true
echo
echo "Adresas: $(hostname -I | awk '{print $1}')"
echo "Prieigos raktas: $(cat "$HOME/robot_runtime/app_key")"
