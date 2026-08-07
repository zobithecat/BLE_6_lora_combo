#!/usr/bin/env bash
#
# Runs a command inside the nRF Connect SDK toolchain container.
#
# The NCS source tree lives in a named Docker volume (ncs-$NCS_VERSION) rather
# than in the image, so `docker/setup.sh` downloads it once and every later
# build reuses it. The repo itself is bind-mounted, so build artefacts land on
# the host where the debugger can reach them.
#
#   ./docker/ncs.sh west build -b me25ls02/nrf54l15/cpuapp app
#   ./docker/ncs.sh bash          # interactive
#
set -euo pipefail

NCS_VERSION="${NCS_VERSION:-v3.4.0}"
IMAGE="ghcr.io/nrfconnect/sdk-nrf-toolchain:${NCS_VERSION}"
VOLUME="ncs-${NCS_VERSION}"

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# The published toolchain images are amd64 only. On Apple silicon this runs
# under emulation — correct, but several times slower than native. If that
# becomes the bottleneck, install the toolchain natively with nrfutil instead;
# see README.md.
PLATFORM="${PLATFORM:-linux/amd64}"

if [ "$#" -eq 0 ]; then
	set -- bash
fi

# The image's entrypoint is `bash -c`, so the command has to arrive as one
# string. printf %q keeps arguments with spaces intact.
CMD=""
for arg in "$@"; do
	CMD+="$(printf '%q' "$arg") "
done

# -it only when there actually is a terminal, so CI and background runs work.
# A plain string rather than an array: macOS still ships bash 3.2, where
# expanding an empty array under `set -u` is an error.
TTY_ARGS=""
if [ -t 0 ] && [ -t 1 ]; then
	TTY_ARGS="-it"
fi

# --init: a real PID-1 reaps children. Without it the containerised build
# occasionally finishes its work and then hangs on exit under QEMU emulation,
# which leaves the calling script waiting forever on a done build.
# shellcheck disable=SC2086  # TTY_ARGS is intentionally word-split
exec docker run --rm --init ${TTY_ARGS} \
	--platform "${PLATFORM}" \
	-v "${VOLUME}:/workdir" \
	-v "${REPO_ROOT}:/workdir/project" \
	-w /workdir/project \
	-e ZEPHYR_BASE=/workdir/ncs/zephyr \
	"${IMAGE}" \
	"source /workdir/ncs/zephyr/zephyr-env.sh 2>/dev/null || true; ${CMD}"
