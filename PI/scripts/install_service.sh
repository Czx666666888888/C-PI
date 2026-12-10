#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "$0")/.." && pwd)
[[ "$root" == /home/pi/cpi-vision ]] || { echo 'Deploy to /home/pi/cpi-vision first'; exit 1; }
[[ -x /home/pi/opencv_test/.venv/bin/python ]] || { echo 'Existing venv missing'; exit 1; }
sudo install -m 644 "$root/systemd/cpi-vision.service" /etc/systemd/system/cpi-vision.service
sudo install -m 644 "$root/systemd/cpi-preview.service" /etc/systemd/system/cpi-preview.service
sudo install -m 644 "$root/systemd/cpi-block-debug.service" /etc/systemd/system/cpi-block-debug.service
sudo systemctl daemon-reload
echo 'Units installed only; services were not enabled, stopped or restarted.'
echo 'Verify the USB CDC device path in config/default.json before starting cpi-vision.'
