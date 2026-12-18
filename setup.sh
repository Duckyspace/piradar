#!/bin/bash
# One-time Pi setup: point the radar service at this repo folder.
set -e
DIR="$(cd "$(dirname "$0")" && pwd)"
sudo tee /etc/systemd/system/radar.service >/dev/null <<SVC
[Unit]
Description=Pi Radar
After=network.target
[Service]
ExecStart=/usr/bin/python3 $DIR/radar_web.py --port /dev/serial0
WorkingDirectory=$DIR
Restart=always
User=$USER
[Install]
WantedBy=multi-user.target
SVC
sudo systemctl daemon-reload
sudo systemctl enable --now radar.service
sudo systemctl restart radar.service
echo ""
echo "Done. The radar now runs from this repo."
echo "From now on: Claude pushes to GitHub, you tap the update button in the radar."
