/**
 * @file board_io.h
 * @brief Astrazione I/O hardware della scheda ESP32 (LED RGB di stato e sonda WCET).
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef BOARD_IO_H
#define BOARD_IO_H

#include <stdbool.h>

/**
 * @brief Configura i GPIO di uscita della scheda (LED RGB e sonda hardware WCET).
 */
void board_io_init(void);

/**
 * @brief Imposta il colore del LED RGB di stato tenendo conto della polarita hardware.
 * @note  Con `CONFIG_BRIDGE_LED_WS2812` attivo la chiamata e non bloccante e best-effort:
 *        se il mutex e occupato o la finestra di reset WS2812B non e ancora trascorsa,
 *        l'aggiornamento viene scartato senza aggiornare la cache per consentire il retry.
 * @param red   true per accendere il canale rosso.
 * @param green true per accendere il canale verde.
 * @param blue  true per accendere il canale blu.
 */
void board_io_led_set_rgb(bool red, bool green, bool blue);

/**
 * @brief Imposta il livello logico della sonda hardware WCET (GPIO 8 su ESP32-S3).
 * @param high true per livello alto, false per livello basso.
 */
void board_io_wcet_probe_set(bool high);

#endif /* BOARD_IO_H */
