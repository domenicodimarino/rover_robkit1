# Mini Rover STEVAL-ROBKIT1 - ESP32 main component
# SPDX-License-Identifier: GPL-3.0-or-later

idf_component_register(
    SRCS "main.c" "board_io.c" "bridge_mode.c" "bridge_timing.c" "bridge_tasks.c" "bridge_scenarios.c"
    INCLUDE_DIRS "." "../../common/inc"
)
