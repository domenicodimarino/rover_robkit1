/**
 * @file    test_h7_can_driver.c
 * @author  Edmondo (P1 - STM32H7)
 * @brief   Test su PC di h7_can con il driver mcp2515.c vero e un MCP2515 simulato.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "h7_can.h"
#include "main.h"
#include "rover.h"
#include "spi.h"

static int g_pass = 0;
static int g_fail = 0;

static void check(bool cond, const char *label)
{
    if (cond) {
        g_pass++;
    } else {
        g_fail++;
        (void)fprintf(stderr, "[FAIL] %s\n", label);
    }
}

/* ---------- MCP2515 simulato (registri usati dal driver) ---------- */

SPI_HandleTypeDef hspi5;
GPIO_TypeDef g_port;
static uint32_t g_ms;
static uint8_t  g_reg[128];
static bool     g_powered;
static bool     g_spi_error;
static bool     g_cs_low;
static uint32_t g_protocol_errors;
static bool     g_bus_busy;              /* true = nessuno risponde: i messaggi restano in coda */
static rover_can_frame_t g_sent[256];
static int      g_sent_n;
static uint8_t  g_estop_prio;

static void chip_reset(void)
{
    (void)memset(g_reg, 0, sizeof(g_reg));
    g_reg[0x0E] = 0x80U;
    g_reg[0x0F] = 0x80U;
}

static void chip_power(bool on)
{
    g_powered = on;
    if (on) {
        chip_reset();
    }
}

static void bus_flush(void)
{
    if ((!g_bus_busy) && g_powered && ((g_reg[0x0E] & 0xE0U) == 0U)) {
        for (uint8_t n = 0U; n < 3U; n++) {
            uint8_t *t = &g_reg[0x30U + (n * 16U)];

            if ((t[0] & 0x08U) != 0U) {
                rover_can_frame_t *f = &g_sent[g_sent_n % 256];

                if (t[1] == 0x02U) {
                    g_estop_prio = t[0] & 3U; /* ID 0x10 */
                }
                f->id = (uint16_t)((t[1] << 3U) | (t[2] >> 5U));
                f->dlc = t[5] & 0x0FU;
                (void)memcpy(f->data, &t[6], 8U);
                g_sent_n++;
                t[0] &= (uint8_t)~0x08U;
            }
        }
    }
}

/* Un messaggio arriva dal bus: RXB0, poi RXB1, altrimenti e' perso. */
static void bus_to_chip(const rover_can_frame_t *f)
{
    uint8_t base = 0U;

    if (g_powered && ((g_reg[0x0E] & 0xE0U) == 0U)) {
        if ((g_reg[0x2C] & 1U) == 0U) {
            base = 0x61U;
            g_reg[0x2C] |= 1U;
        } else if ((g_reg[0x2C] & 2U) == 0U) {
            base = 0x71U;
            g_reg[0x2C] |= 2U;
        } else {
            g_reg[0x2D] |= 0x80U;
        }
        if (base != 0U) {
            g_reg[base] = (uint8_t)(f->id >> 3U);
            g_reg[base + 1U] = (uint8_t)(f->id << 5U);
            g_reg[base + 4U] = f->dlc;
            (void)memcpy(&g_reg[base + 5U], f->data, 8U);
        }
    }
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
    if ((port != &g_port) || (pin != CAN_CS_Pin)) {
        g_protocol_errors++;
    }
    g_cs_low = (state == GPIO_PIN_RESET);
}

uint32_t HAL_GetTick(void) { return g_ms; }
void HAL_Delay(uint32_t ms) { g_ms += ms; }

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *h, const uint8_t *tx, uint8_t *rx,
                                          uint16_t len, uint32_t timeout)
{
    uint8_t in[32];

    if ((h != &hspi5) || (!g_cs_low) || (timeout == 0U) || (len > 32U)) {
        g_protocol_errors++;
        return HAL_ERROR;
    }
    if (g_spi_error) {
        return HAL_ERROR;
    }
    (void)memcpy(in, tx, len);
    (void)memset(rx, 0, len); /* MISO scollegato e tirato a massa dal partitore */
    if (!g_powered) {
        return HAL_OK;
    }

    if (in[0] == 0xC0U) {
        chip_reset();
    } else if (in[0] == 0x03U) {
        rx[2] = g_reg[in[1]];
    } else if (in[0] == 0x02U) {
        g_reg[in[1]] = in[2];
    } else if (in[0] == 0x05U) {
        g_reg[in[1]] = (uint8_t)((g_reg[in[1]] & ~in[2]) | (in[3] & in[2]));
        if (in[1] == 0x0FU) {
            g_reg[0x0E] = g_reg[0x0F] & 0xE0U;
        }
    } else if (in[0] == 0xA0U) {
        rx[1] = (uint8_t)((g_reg[0x2C] & 3U) | ((g_reg[0x30] & 8U) >> 1U) |
                          ((g_reg[0x40] & 8U) << 1U) | ((g_reg[0x50] & 8U) << 3U));
    } else if ((in[0] & 0xF8U) == 0x40U) {
        (void)memcpy(&g_reg[0x31U + ((in[0] & 6U) * 8U)], &in[1], (size_t)len - 1U);
    } else if ((in[0] & 0xF8U) == 0x80U) {
        for (uint8_t n = 0U; n < 3U; n++) {
            if ((in[0] & (1U << n)) != 0U) {
                g_reg[0x30U + (n * 16U)] |= 0x08U;
            }
        }
        bus_flush();
    } else if ((in[0] == 0x90U) || (in[0] == 0x94U)) {
        (void)memcpy(&rx[1], &g_reg[(in[0] == 0x90U) ? 0x61U : 0x71U], (size_t)len - 1U);
        g_reg[0x2C] &= (in[0] == 0x90U) ? 0xFEU : 0xFDU;
    } else {
        g_protocol_errors++;
    }
    return HAL_OK;
}

/* ---------- Finta G4 ---------- */

static uint8_t g_seq;

static rover_can_frame_t g4_frame(int16_t temp_dc)
{
    struct rover_g4_sonar_temp_t m = {0};
    rover_can_frame_t f = {0};

    m.sonar_health = 7U;
    m.temp_deci_c = temp_dc;
    f.id = ROVER_G4_SONAR_TEMP_FRAME_ID;
    f.dlc = 8U;
    (void)rover_g4_sonar_temp_pack(f.data, &m, 8U);
    (void)rover_msg_tx_finalize(f.data, &g_seq);
    return f;
}

/* Fa girare il ciclo principale per ms millisecondi; ritorna i passi in cui la G4 era viva. */
static uint32_t run(uint32_t ms, bool g4_on, h7_can_mode_t mode)
{
    uint32_t alive = 0U;

    for (uint32_t i = 0U; i < ms; i++) {
        if (g4_on && ((g_ms % 20U) == 7U)) {
            rover_can_frame_t f = g4_frame(314);
            bus_to_chip(&f);
        }
        bus_flush();
        h7_can_poll(g_ms);
        if ((g_ms % 20U) == 0U) {
            h7_can_inputs_t in;
            h7_can_outputs_t out = {0};

            h7_can_get_inputs(g_ms, &in);
            alive += in.g4_msg_valid ? 1U : 0U;
            out.mode = mode;
            h7_can_set_outputs(g_ms, &out);
        }
        g_ms++;
    }
    return alive;
}

static void start(bool powered)
{
    (void)memset(g_sent, 0, sizeof(g_sent));
    g_sent_n = 0;
    g_seq = 0U;
    g_ms = 0U;
    g_spi_error = false;
    g_bus_busy = false;
    chip_power(powered);
}

static h7_can_status_t status(void)
{
    h7_can_status_t st;

    h7_can_get_status(&st);
    return st;
}

int main(void)
{
    h7_can_inputs_t in;

    /* Funzionamento normale */
    start(true);
    check(h7_can_init(), "il modulo risponde");
    check((g_reg[0x2A] == 0x00U) && (g_reg[0x29] == 0x98U) && (g_reg[0x28] == 0x01U),
          "500 kbit/s con quarzo 8 MHz");
    (void)run(40U, true, H7_CAN_MODE_INIT);
    g_sent_n = 0;
    check(run(1000U, true, H7_CAN_MODE_INIT) == 50U, "G4 viva in tutti i 50 passi");
    check(g_sent_n == 250, "5 messaggi ogni 20 ms");
    for (int i = 0; i < 50; i++) {
        static const uint16_t next[4] = { 0x30U, 0x31U, 0x32U, 0x33U };
        uint16_t id = g_sent[i].id;

        check(g_sent[i + 1].id == ((id == 0x33U) ? 0x20U : next[(id == 0x20U) ? 0U : (id - 0x2FU)]),
              "ordine di invio");
    }
    h7_can_get_inputs(g_ms, &in);
    check((in.temp_c > 31.3F) && (in.temp_c < 31.5F) && in.g4_sonar_ok, "temperatura dalla G4");
    check(status().chip_ok && (status().chip_resets == 0U), "nessun riavvio");

    /* Filo CAN staccato e riattaccato */
    check(run(1000U, false, H7_CAN_MODE_INIT) <= 1U, "filo staccato: G4 non piu' viva");
    check(run(400U, true, H7_CAN_MODE_INIT) >= 15U, "filo riattaccato: G4 di nuovo viva");

    /* Due messaggi insieme, poi tre */
    {
        rover_can_frame_t a = g4_frame(100);
        rover_can_frame_t b = g4_frame(200);
        uint32_t before = status().link.rx_ok;

        bus_to_chip(&a);
        bus_to_chip(&b);
        h7_can_poll(g_ms);
        check(status().link.rx_ok == (before + 2U), "due messaggi nello stesso istante");
        bus_to_chip(&a);
        bus_to_chip(&a);
        bus_to_chip(&a);
        (void)run(200U, true, H7_CAN_MODE_INIT);
        check(status().chip.rx_overflow_count == 1U, "messaggio perso contato");
    }

    /* Stop di emergenza: parte al primo giro e con priorita' massima */
    {
        h7_can_outputs_t out = {0};

        g_sent_n = 0;
        out.mode = H7_CAN_MODE_FAULT_STOP;
        h7_can_set_outputs(g_ms, &out);
        h7_can_poll(g_ms);
        check((g_sent_n > 0) && (g_sent[0].id == 0x10U), "stop per primo");
        check(g_estop_prio == 3U, "stop con priorita' massima");
    }

    /* Nessuno risponde sul bus: coda piena, poi recupero */
    {
        uint32_t sent_before = status().link.tx_ok;

        g_sent_n = 0;
        g_bus_busy = true;
        (void)run(300U, false, H7_CAN_MODE_INIT);
        check(status().link.tx_missed > 0U, "coda piena contata");
        check(g_sent_n == 0, "niente sul bus");
        g_bus_busy = false;
        (void)run(200U, true, H7_CAN_MODE_INIT);
        check(g_sent_n >= 45, "trasmissione ripresa");
        check((status().link.tx_ok - sent_before) == (uint32_t)g_sent_n,
              "contati solo i messaggi davvero partiti");
    }

    /* Modulo spento in marcia e riacceso: si riconfigura da solo */
    chip_power(false);
    (void)run(2500U, true, H7_CAN_MODE_INIT);
    check(!status().chip_ok, "modulo spento rilevato");
    chip_power(true);
    (void)run(1500U, true, H7_CAN_MODE_INIT);
    check(status().chip_ok && (run(200U, true, H7_CAN_MODE_INIT) == 10U), "riacceso: di nuovo in marcia");

    /* Modulo assente all'accensione, collegato dopo */
    start(false);
    check(!h7_can_init(), "modulo assente");
    (void)run(1500U, true, H7_CAN_MODE_INIT);
    check(!status().chip_ok, "modulo ancora assente");
    chip_power(true);
    (void)run(1500U, true, H7_CAN_MODE_INIT);
    check(status().chip_ok, "collegato dopo l'accensione");

    /* Errori SPI */
    g_spi_error = true;
    (void)run(100U, true, H7_CAN_MODE_INIT);
    check(status().chip.spi_err_count > 0U, "errori SPI contati");
    g_spi_error = false;
    (void)run(1500U, true, H7_CAN_MODE_INIT);
    check(run(200U, true, H7_CAN_MODE_INIT) == 10U, "recupero dopo errori SPI");

    check((!g_cs_low) && (g_protocol_errors == 0U), "CS e comandi SPI corretti");

    (void)printf("H7 CAN: %d PASS, %d FAIL\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
