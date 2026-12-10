# Mini Rover STEVAL-ROBKIT1 - ESP32 main component
# SPDX-License-Identifier: GPL-3.0-or-later

idf_component_register(
    SRCS
        "main.c"
        "board_io.c"
        "bridge_mode.c"
        "bridge_timing.c"
        "bridge_tasks.c"
        "bridge_scenarios.c"
        "bridge_gamepad.c"
        "bridge_ble_gamepad.c"
        "../../common/src/rover_msg.c"
        "../../common/cantools/rover.c"
    INCLUDE_DIRS
        "."
        "../../common/inc"
        "../../common/cantools"
)
