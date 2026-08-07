#!/usr/bin/env bash
#
# Builds one of the two Channel Sounding roles.
#
#   ./docker/build.sh initiator     # scans, connects, computes distance
#   ./docker/build.sh reflector     # advertises and answers
#   ./docker/build.sh lora-only     # no Bluetooth at all
#
# Output lands in build-<role>/ on the host; the hex is
# build-<role>/app/zephyr/zephyr.hex.
#
set -euo pipefail

ROLE="${1:-initiator}"
BOARD="me25ls02/nrf54l15/cpuapp"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Path to this repo *inside the container* — where ncs.sh bind-mounts it.
# sysbuild resolves the board before the application CMakeLists is read, so
# BOARD_ROOT has to arrive on the command line.
BOARD_ROOT_PATH="${BOARD_ROOT_PATH:-/workdir/project}"

case "${ROLE}" in
	initiator) EXTRA_ARGS=(-DEXTRA_CONF_FILE=initiator.conf) ;;
	reflector) EXTRA_ARGS=(-DEXTRA_CONF_FILE=reflector.conf) ;;
	lora-only) EXTRA_ARGS=(-DCONFIG_APP_CS_ROLE_NONE=y) ;;
	*)
		echo "Unknown role '${ROLE}'. Use: initiator | reflector | lora-only" >&2
		exit 1
		;;
esac

shift || true

exec "${SCRIPT_DIR}/ncs.sh" west build \
	-b "${BOARD}" \
	-d "build-${ROLE}" \
	-p auto \
	app \
	-- "-DBOARD_ROOT=${BOARD_ROOT_PATH}" "${EXTRA_ARGS[@]}" "$@"
