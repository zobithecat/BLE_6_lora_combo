# Copyright (c) 2026
# SPDX-License-Identifier: Apache-2.0

# The module exposes only SWDIO / SWDCLK / nRESET, so every runner here is a
# SWD probe. There is no on-board debugger and no USB (the nRF54L15 has no USB
# peripheral) — flashing always goes through an external J-Link or nRF54L15 DK.
board_runner_args(jlink "--device=nRF54L15_M33" "--speed=4000")

include(${ZEPHYR_BASE}/boards/common/nrfutil.board.cmake)
include(${ZEPHYR_BASE}/boards/common/jlink.board.cmake)
