# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

# The me25ls02 board definition lives in this repo, one level up — but setting
# BOARD_ROOT here would be too late: NCS builds through sysbuild by default, and
# sysbuild resolves the board before this file is ever read. So the build has to
# pass -DBOARD_ROOT=<repo root> on the command line instead. docker/build.sh
# does that; see README.md if you are invoking west yourself.

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(me25ls02_lora_pager)

target_sources(app PRIVATE
  src/main.c
  src/relay.c
  src/node_cfg.c
  src/lora_link.c
  src/shell_cmds.c
  src/app_time.c
  src/amsg.c
)

target_sources_ifdef(CONFIG_APP_CS_ROLE_INITIATOR app PRIVATE src/cs_initiator.c)
target_sources_ifdef(CONFIG_APP_CS_ROLE_REFLECTOR app PRIVATE src/cs_reflector.c)
target_sources_ifdef(CONFIG_APP_CS_ROLE_NONE      app PRIVATE src/cs_none.c)
target_sources_ifdef(CONFIG_APP_CS_ROLE_DUAL      app PRIVATE
  src/cs_initiator.c src/cs_reflector.c src/cs_dual.c)
target_sources_ifdef(CONFIG_APP_MESH_STUB         app PRIVATE src/mesh_stub.c)
target_sources_ifdef(CONFIG_APP_DASH              app PRIVATE src/ble_dash.c src/dash.c)
target_sources_ifdef(CONFIG_APP_CS_RAW            app PRIVATE src/cs_raw.c)
target_sources_ifdef(CONFIG_APP_MASK_UI           app PRIVATE src/mask_ui.c)
