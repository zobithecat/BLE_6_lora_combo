#!/bin/sh
# Pull-based auto-deploy, run by edge-autodeploy.timer every 2 minutes on
# the Pi. A push to main that touches edge-router/ becomes a running daemon
# within one tick; a push that touches only firmware or docs fast-forwards
# the clone and leaves the daemon alone. No inbound access to the Pi is
# needed, which is the whole point on a tailnet-only box.
#
# Install once:  edge-router/install-autodeploy.sh
# Watch:         journalctl -u edge-autodeploy -f
set -eu

REPO="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO"

# ls-remote first: a full fetch cost the Pi Zero 9.6 s of CPU per tick even
# when nothing had changed. Asking for one ref hash is a handshake.
local_rev=$(git rev-parse HEAD)
remote_rev=$(git ls-remote --quiet origin refs/heads/main | cut -f1)

[ -n "$remote_rev" ] || { echo "ls-remote returned nothing, skipping"; exit 0; }
[ "$local_rev" = "$remote_rev" ] && exit 0

git fetch --quiet origin main

if git diff --quiet "$local_rev" "$remote_rev" -- edge-router/; then
    git merge --ff-only --quiet origin/main
    echo "fast-forwarded to $(git rev-parse --short HEAD), daemon untouched"
    exit 0
fi

echo "edge-router/ changed upstream, deploying"
exec "$REPO/edge-router/deploy-pi.sh"
