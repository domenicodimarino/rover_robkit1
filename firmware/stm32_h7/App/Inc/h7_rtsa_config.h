/**
 * @file    h7_rtsa_config.h
 * @author  Edmondo Battipaglia (P1 - STM32H7)
 * @brief   Scelta fra firmware normale e versione a stub per le misure RTSA.
 *
 * 0 (default): firmware normale, task_can usa l'MCP2515.
 * 1: gli otto task girano con carichi finti e misurano i propri tempi; niente CAN.
 *
 * Si cambia qui, oppure con -DH7_RTSA_STUB=1 nei simboli del progetto.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef H7_RTSA_CONFIG_H
#define H7_RTSA_CONFIG_H

#ifndef H7_RTSA_STUB
#define H7_RTSA_STUB 0
#endif

/** @brief Moduli veri nello stub: 0 nessuno, 1 supervisore, 2 anche le zone del ToF. */
#ifndef H7_RTSA_REAL
#define H7_RTSA_REAL 0
#endif

/** @brief 1: nella fase FAULT_STOP lo stop arriva di continuo insieme a una ricezione CAN. */
#ifndef H7_RTSA_STOP_SYNC
#define H7_RTSA_STOP_SYNC 0
#endif

#endif /* H7_RTSA_CONFIG_H */
