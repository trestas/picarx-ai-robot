#!/usr/bin/env bash
# Run once on the robot: switches the speaker amplifier on at every start.
# The script run as root is copied to /usr/local/sbin, so that only root can change it.
set -e
here=$(cd "$(dirname "$0")" && pwd)
sudo install -m 755 -o root -g root "$here/speaker_amp.py" /usr/local/sbin/picarx_speaker_amp.py
sudo tee /etc/systemd/system/picarx-speaker.service >/dev/null <<'UNIT'
[Unit]
Description=PiCar-X speaker amplifier (GPIO 20 high)
After=sound.target

[Service]
Type=oneshot
ExecStart=/usr/bin/python3 /usr/local/sbin/picarx_speaker_amp.py on
# half a second of silence, as the maker's library does after switching the amplifier on
ExecStartPost=-/usr/bin/sox -q -n -t alsa plughw:CARD=sndrpihifiberry trim 0 0.5

[Install]
WantedBy=multi-user.target
UNIT
sudo systemctl daemon-reload
sudo systemctl enable --now picarx-speaker.service
echo "Done. To undo: sudo systemctl disable picarx-speaker.service"
