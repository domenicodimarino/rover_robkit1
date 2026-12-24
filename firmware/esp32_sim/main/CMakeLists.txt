# Mini Rover STEVAL-ROBKIT1 - ESP32 CAN Simulator main component
# SPDX-License-Identifier: GPL-3.0-or-later

idf_component_register(
    SRCS
        "main.c"
        "sim_protocol.c"
        "../../common/src/rover_msg.c"
        "../../common/cantools/rover.c"
    INCLUDE_DIRS
        "."
        "../../common/inc"
        "../../common/cantools"
)
