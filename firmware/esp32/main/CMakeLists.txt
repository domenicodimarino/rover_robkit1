# Mini Rover STEVAL-ROBKIT1 - ESP32 main component
# SPDX-License-Identifier: GPL-3.0-or-later

set(BRIDGE_SRCS
    "main.c"
    "board_io.c"
    "bridge_mode.c"
    "bridge_timing.c"
    "bridge_arbiter.c"
    "bridge_tasks.c"
    "bridge_scenarios.c"
    "bridge_can_link.c"
    "bridge_can.c"
    "bridge_uart_link.c"
    "bridge_uart.c"
    "bridge_gamepad.c"
    "bridge_ble_gamepad.c"
    "../../common/src/rover_msg.c"
    "../../common/cantools/rover.c"
)

if(CONFIG_BRIDGE_FAULT_INJECTION)
    list(APPEND BRIDGE_SRCS
        "bridge_fault_inj.c"
        "bridge_fault_runtime.c"
    )
endif()

idf_component_register(
    SRCS ${BRIDGE_SRCS}
    INCLUDE_DIRS
        "."
        "../../common/inc"
        "../../common/cantools"
)
