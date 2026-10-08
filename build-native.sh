#!/usr/bin/env bash
#
# Builds one of the three roles NATIVELY on macOS (Apple Silicon) — no Docker,
# no emulation. Roughly 5-10x faster than docker/build.sh and immune to the
# QEMU exit-hang. Requires the one-time setup already done on this machine:
#
#   - nrfutil at ~/bin/nrfutil, with the sdk-manager plugin
#   - the v3.4.0 toolchain:  nrfutil sdk-manager toolchain install --ncs-version v3.4.0
#   - the NCS source tree at ~/ncs/v3.4.0 (copied out of the ncs-v3.4.0
#     docker volume, west workspace included)
#
#   ./build-native.sh initiator | reflector | dual | lora-only
#   ./build-native.sh reflector -DEXTRA_CONF_FILE="reflector.conf;mesh-test.conf"   (mask node)
#
# Output lands in build-<role>/ exactly like the docker script, so probe-rs
# paths do not change.
set -euo pipefail

ROLE="${1:-initiator}"
BOARD="me25ls02/nrf54l15/cpuapp"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
NCS="${NCS:-$HOME/ncs/v3.4.0}"
NRFUTIL="${NRFUTIL:-$HOME/bin/nrfutil}"

case "${ROLE}" in
	initiator) EXTRA_ARGS=(-DEXTRA_CONF_FILE=initiator.conf) ;;
	reflector) EXTRA_ARGS=(-DEXTRA_CONF_FILE=reflector.conf) ;;
	dual)      EXTRA_ARGS=(-DEXTRA_CONF_FILE=dual.conf) ;;
	lora-only) EXTRA_ARGS=(-DCONFIG_APP_CS_ROLE_NONE=y) ;;
	*)
		echo "Unknown role '${ROLE}'. Use: initiator | reflector | dual | lora-only" >&2
		exit 1
		;;
esac

shift || true

# west's build extension only exists inside a west workspace, so run from the
# NCS topdir and point everything else back at the repo with absolute paths.
cd "${NCS}"

exec "${NRFUTIL}" sdk-manager toolchain launch --ncs-version v3.4.0 -- \
	west build \
	-b "${BOARD}" \
	-d "${REPO}/build-${ROLE}" \
	-p auto \
	"${REPO}/app" \
	-- "-DBOARD_ROOT=${REPO}" "${EXTRA_ARGS[@]}" "$@"
