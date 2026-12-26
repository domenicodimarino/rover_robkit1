/* Mini Rover STEVAL-ROBKIT1 - Prove su host dei conti sui tempi del G0
 * SPDX-License-Identifier: GPL-3.0-or-later */

#include <stdio.h>
#include "g0_tempi.h"

static unsigned passati;
static unsigned falliti;

static void uguale(const char *nome, uint32_t avuto, uint32_t atteso)
{
    if (avuto == atteso) {
        passati++;
    } else {
        falliti++;
        printf("FALLITO %s: %lu, atteso %lu\n", nome, (unsigned long)avuto, (unsigned long)atteso);
    }
}

/* Contatori come sul G0: c = cicli dal rilascio. Il conteggio dei tick resta indietro di
   uno se l'interrupt del tick è in attesa. */
static void prova_da_tick(void)
{
    for (uint32_t c = 0U; c < (3U * G0_TEMPI_CICLI_TICK); c++) {
        uint32_t fase = c % G0_TEMPI_CICLI_TICK;
        uint32_t val = (fase == 0U) ? 0U : (G0_TEMPI_CICLI_TICK - fase);
        uint32_t tick = c / G0_TEMPI_CICLI_TICK;
        uint32_t esatto = c / G0_TEMPI_CICLI_US;
        uint32_t avuto = g0_tempi_da_tick(tick, val, false);

        /* La ricarica costa un ciclo: al più 1 us in meno, mai un salto di un tick */
        uguale("da_tick", (uint32_t)((avuto == esatto) || ((avuto + 1U) == esatto)), 1U);
        if (tick > 0U) {
            uguale("da_tick in attesa", g0_tempi_da_tick(tick - 1U, val, true), avuto);
        }
    }
}

static void prova_cicli(void)
{
    uguale("cicli", g0_tempi_cicli(5000U, 4000U), 1000U);
    uguale("cicli nulli", g0_tempi_cicli(77U, 77U), 0U);
    uguale("cicli con ricarica", g0_tempi_cicli(100U, 63900U), 200U);
    uguale("cicli da zero", g0_tempi_cicli(0U, 63999U), 1U);
}

static void prova_registro(void)
{
    static volatile g0_tempi_t t;

    t.magic = G0_TEMPI_MAGIC;
    t.costo = 9U;
    t.azzera = 1U;
    g0_tempi_azzera(&t, 1000U);
    uguale("azzera", t.azzera, 0U);
    uguale("magic", t.magic, G0_TEMPI_MAGIC);
    uguale("costo", t.costo, 9U);
    uguale("rx_min vuoto", t.rx_min, UINT32_MAX);

    g0_tempi_job(&t.voce[1], 400U, 900U, 1100U);
    g0_tempi_job(&t.voce[1], 500U, 700U, 1200U);
    uguale("massimo nuovo", t.voce[1].ultimo, 1200U);
    g0_tempi_job(&t.voce[1], 500U, 900U, 1300U);
    uguale("massimo uguale", t.voce[1].ultimo, 1200U);
    uguale("n", t.voce[1].n, 3U);
    uguale("exec", t.voce[1].exec_max, 500U);
    uguale("resp", t.voce[1].resp_max, 900U);
    uguale("altra voce", t.voce[0].n + t.voce[2].n, 0U);

    g0_tempi_sezione(&t, 300U);
    g0_tempi_sezione(&t, 200U);
    uguale("sezione", t.sez_max, 300U);
    uguale("sezioni", t.sez_n, 2U);

    g0_tempi_isr(&t, 60U, 0U);
    g0_tempi_isr(&t, 50U, 800U);
    uguale("isr", t.isr_max, 60U);
    uguale("ritardo", t.isr_ritardo, 800U);
    uguale("isr_n", t.isr_n, 2U);

    g0_tempi_rx(&t, 20000U);
    g0_tempi_rx(&t, 5000U);
    g0_tempi_rx(&t, 4999U);
    g0_tempi_rx(&t, 999U);
    uguale("rx_n", t.rx_n, 4U);
    uguale("rx_min", t.rx_min, 999U);
    uguale("rx sotto 1 ms", t.rx_sotto_1ms, 1U);
    uguale("rx sotto 5 ms", t.rx_sotto_5ms, 2U);

    g0_tempi_tick(&t, 0U);
    uguale("tick a zero", t.tick_max, 0U);
    g0_tempi_tick(&t, G0_TEMPI_CICLI_TICK - 1U - G0_TEMPI_TICK_CICLI);
    uguale("tick alla soglia", t.tick_oltre, 0U);
    g0_tempi_tick(&t, G0_TEMPI_CICLI_TICK - 2U - G0_TEMPI_TICK_CICLI);
    uguale("tick oltre la soglia", t.tick_oltre, 1U);
    uguale("tick massimo", t.tick_max, G0_TEMPI_TICK_CICLI + 1U);
    uguale("tick minimo", t.tick_min, 0U);
    uguale("tick", t.tick_n, 3U);

    g0_tempi_pari(&t, G0_TEMPI_USART1, 700U);
    g0_tempi_pari(&t, G0_TEMPI_USART1, 600U);
    g0_tempi_pari(&t, G0_TEMPI_EXTI, 90U);
    uguale("pari", t.pari_max[G0_TEMPI_USART1], 700U);
    uguale("pari_n", t.pari_n[G0_TEMPI_USART1], 2U);
    uguale("pari di un altro", t.pari_max[G0_TEMPI_EXTI], 90U);

    g0_tempi_partenza(&t, 19U, false);
    g0_tempi_partenza(&t, 45U, true);
    uguale("partenza", t.part_max, 19U);
    uguale("partenza con tSafety", t.part_saf_max, 45U);
    uguale("part_n", t.part_n, 1U);

    t.corse = 3U;
    g0_tempi_azzera(&t, 2000U);
    uguale("inizio", t.inizio, 2000U);
    uguale("ultimo azzerato", t.voce[1].ultimo, 2000U);
    uguale("tick_min vuoto", t.tick_min, UINT32_MAX);
    uguale("azzera tick e partenze", t.corse + t.tick_n + t.tick_max + t.tick_oltre + t.pari_n[G0_TEMPI_USART1] + t.pari_max[G0_TEMPI_USART1] +
                                     t.part_n + t.part_max + t.part_saf_max, 0U);
    uguale("azzera voci", t.voce[1].n + t.voce[1].exec_max + t.voce[1].resp_max, 0U);
    uguale("azzera il resto", t.isr_n + t.isr_max + t.isr_ritardo + t.sez_n + t.sez_max + t.rx_n, 0U);
}

int main(void)
{
    prova_da_tick();
    prova_cicli();
    prova_registro();
    printf("g0_tempi: %u passati, %u falliti\n", passati, falliti);
    return (falliti == 0U) ? 0 : 1;
}
