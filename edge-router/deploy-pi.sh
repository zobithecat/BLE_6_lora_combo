#!/bin/sh
# Deploy the edge daemon on the Pi that runs it. Run ON the Pi:
#
#     ~/BLE_6_lora_combo/edge-router/deploy-pi.sh
#
# or from anywhere with ssh access:
#
#     ssh pi@02-pizeroatoffice-2.tail1112bc.ts.net BLE_6_lora_combo/edge-router/deploy-pi.sh
#
# The service unit points straight at this clone, so a deploy is a pull and
# a restart - no scp, no /tmp, no copying into /opt. The clone is read-only
# on the Pi (deploy key); edit on the Mac, push, then run this.
set -eu

REPO="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO"

before=$(git rev-parse --short HEAD)
git pull --ff-only --quiet
after=$(git rev-parse --short HEAD)

if [ "$before" = "$after" ]; then
    echo "already at $after - restarting anyway"
else
    echo "$before -> $after"
    git log --oneline "$before..$after" | sed 's/^/  /'
fi

python3 -m py_compile edge-router/edged.py

sudo systemctl restart edge-router
sleep 4
printf 'edge-router: %s\n' "$(systemctl is-active edge-router)"
curl -s -o /dev/null -w 'dashboard: HTTP %{http_code}\n' --max-time 10 http://localhost:8080/status
