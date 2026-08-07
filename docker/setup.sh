#!/usr/bin/env bash
#
# One-time setup: fetch nRF Connect SDK into a named Docker volume.
#
# This downloads several GB and takes a while. It only has to run once per
# NCS_VERSION; after that `docker/build.sh` reuses the volume.
#
#   ./docker/setup.sh
#   NCS_VERSION=v3.3.3 ./docker/setup.sh    # a different SDK version
#
set -euo pipefail

NCS_VERSION="${NCS_VERSION:-v3.4.0}"
IMAGE="ghcr.io/nrfconnect/sdk-nrf-toolchain:${NCS_VERSION}"
VOLUME="ncs-${NCS_VERSION}"
PLATFORM="${PLATFORM:-linux/amd64}"

echo "Setting up nRF Connect SDK ${NCS_VERSION} in Docker volume ${VOLUME}"
echo "This downloads several GB — expect it to take a while."
echo

docker volume create "${VOLUME}" >/dev/null

# A plain string rather than an array: macOS still ships bash 3.2, where
# expanding an empty array under `set -u` is an error.
TTY_ARGS=""
if [ -t 0 ] && [ -t 1 ]; then
	TTY_ARGS="-it"
fi

# shellcheck disable=SC2086  # TTY_ARGS is intentionally word-split
docker run --rm ${TTY_ARGS} \
	--platform "${PLATFORM}" \
	-v "${VOLUME}:/workdir" \
	-w /workdir \
	"${IMAGE}" \
	"set -euo pipefail
	 if [ -d /workdir/ncs/.west ]; then
	   echo 'Workspace already initialised, updating instead.'
	 else
	   mkdir -p /workdir/ncs
	   cd /workdir/ncs
	   west init -m https://github.com/nrfconnect/sdk-nrf --mr ${NCS_VERSION} .
	 fi
	 cd /workdir/ncs
	 west update --narrow -o=--depth=1
	 west zephyr-export
	 west blobs fetch hal_nordic"

echo
echo "Done. Build with:  ./docker/build.sh initiator"
