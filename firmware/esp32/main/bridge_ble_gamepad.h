/**
 * @file bridge_ble_gamepad.h
 * @brief Task Bluepad32/BTstack su Core 0 per 8BitDo Ultimate 2C Wireless (BLE HID).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef BRIDGE_BLE_GAMEPAD_H
#define BRIDGE_BLE_GAMEPAD_H

#include <stdbool.h>

#include "bridge_gamepad.h"

/** @brief Core dedicato allo stack Bluetooth BLE / Bluepad32 (PRO_CPU). */
#define BRIDGE_CORE_BLE               (0)
/** @brief Priorita FreeRTOS del task Bluepad32 su Core 0 (non interferisce con Core 1 RT). */
#define BRIDGE_PRIO_BLE_GAMEPAD       (5U)
/** @brief Dimensione stack statico per task_ble_gamepad su Core 0 [byte]. */
#define BRIDGE_STACK_BLE_BYTES        (8192U)

/**
 * @brief Avvia staticamente su Core 0 il task Bluepad32/BTstack per il gamepad BLE.
 *
 * Il timer periodico a 20 ms trasmette continuamente il frame 0x3A (ESP32_JOYSTICK)
 * su bus CAN anche a gamepad scollegato (con joy_health=DISCONNECTED e assi a 0)
 * senza eseguire arresti locali del rover (supervisione delegata a H7/G4).
 *
 * @return true se il task e stato creato correttamente, false altrimenti.
 */
bool bridge_ble_gamepad_start(void);

/**
 * @brief Legge in modo thread-safe l'ultimo comando normalizzato del gamepad BLE.
 * @param out_cmd Puntatore alla struttura di destinazione.
 * @return true se la lettura e riuscita, false se out_cmd e NULL.
 */
bool bridge_ble_gamepad_get_cmd(bridge_gamepad_cmd_t *out_cmd);

#endif /* BRIDGE_BLE_GAMEPAD_H */
