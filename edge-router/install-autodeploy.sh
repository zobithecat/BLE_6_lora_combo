#!/bin/sh
# Installs the auto-deploy timer on the Pi. Run once, on the Pi, as pi.
set -eu

REPO="$(cd "$(dirname "$0")/.." && pwd)"

sudo tee /etc/systemd/system/edge-autodeploy.service >/dev/null <<EOF
[Unit]
Description=Deploy edge-router from git when edge-router/ changes on main
After=network-online.target
Wants=network-online.target

[Service]
Type=oneshot
User=pi
ExecStart=$REPO/edge-router/autodeploy.sh
EOF

sudo tee /etc/systemd/system/edge-autodeploy.timer >/dev/null <<EOF
[Unit]
Description=Poll origin/main every 2 minutes for edge-router changes

[Timer]
OnBootSec=1min
OnUnitActiveSec=2min
AccuracySec=15s

[Install]
WantedBy=timers.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable --now edge-autodeploy.timer
systemctl list-timers edge-autodeploy.timer --no-pager
