#!/usr/bin/env bash
#
# Flash a role's hex over the RP2040-Zero debugprobe and reset twice.
#
#   ./flash.sh initiator | reflector | lora-only
#
# --speed 10000 (10 MHz SWD) roughly halves programming time vs the probe's
# default. The second reset works around the board's silent-console-after-
# flash quirk (see README).
set -euo pipefail

ROLE="${1:?usage: flash.sh initiator|reflector|lora-only}"
HEX="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/build-${ROLE}/app/zephyr/zephyr.hex"

[ -f "${HEX}" ] || { echo "no hex: ${HEX} — build it first (./build-native.sh ${ROLE})" >&2; exit 1; }

probe-rs download --chip nRF54L15 --speed 10000 --binary-format hex "${HEX}"
probe-rs reset --chip nRF54L15 --speed 10000
probe-rs reset --chip nRF54L15 --speed 10000
echo "flashed ${ROLE} ($(stat -f %z "${HEX}") bytes)"
