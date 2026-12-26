/**
 * @file g0_tempi.h
 * @brief Tempi del G0 per l'analisi di schedulabilità: risposta dei task, interrupt di
 *        TIM17 e sezione critica del passo dei motori.
 *
 * Qui ci sono i conti e il registro dei massimi, letto via SWD; i contatori li legge chi
 * chiama. Logica pura, senza HAL né FreeRTOS. I massimi hanno un solo scrittore, il loro
 * task o il loro interrupt; senza_avviso ne ha più di uno e può perdere qualche conteggio.
 *
 * Mini Rover STEVAL-ROBKIT1
 * Copyright (C) 2026 Mini Rover Team
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef G0_TEMPI_H
#define G0_TEMPI_H

#include <stdbool.h>
#include <stdint.h>

/* Misure dei tempi: 0 = escluse dal firmware. Si compila con 1, qui o con
   -D G0_MISURA_TEMPI=1 */
#ifndef G0_MISURA_TEMPI
#define G0_MISURA_TEMPI       (0)
#endif

#define G0_TEMPI_MAGIC        (0x32543047U) /**< "G0T2" in memoria. */
#define G0_TEMPI_CICLI_US     (64U)         /**< Cicli di SysTick per us. */
#define G0_TEMPI_CICLI_TICK   (64000U)      /**< Cicli di SysTick per tick da 1 ms. */
#define G0_TEMPI_TICK_CICLI   (1920U)       /**< Ritardo del tick oltre cui si conta: 30 us. */
#define G0_TEMPI_VOCI         (7U)          /**< I 6 task, poi tTelemetry dal rilascio di tImuOdo. */

/** @brief Interrupt con la stessa priorità del tick, in ordine di precedenza. */
typedef enum {
    G0_TEMPI_EXTI = 0,
    G0_TEMPI_DMA_RX,
    G0_TEMPI_DMA_TX,
    G0_TEMPI_USART1,
    G0_TEMPI_PARI
} g0_tempi_pari_t;

/** @brief Massimi di un task. */
typedef struct {
    uint32_t n;        /**< Attivazioni misurate. */
    uint32_t exec_max; /**< Dall'inizio alla fine, interferenze comprese [us]. */
    uint32_t resp_max; /**< Dal rilascio alla fine [us]. */
    uint32_t ultimo;   /**< Istante dell'ultimo massimo nuovo [ms]. */
} g0_tempi_voce_t;

/** @brief Registro delle misure. */
typedef struct {
    uint32_t magic;
    uint32_t azzera;       /**< Dal debugger: 1 = ricomincia; torna a 0 quando è fatto. */
    uint32_t costo;        /**< Costo di una registrazione, minimo osservato [cicli]. */
    uint32_t isr_n;        /**< Interrupt di TIM17. */
    uint32_t isr_max;      /**< Durata, senza ingresso e uscita [cicli]. */
    uint32_t isr_ritardo;  /**< Ritardo massimo dall'evento di TIM17 [cicli]. */
    uint32_t sez_n;        /**< Sezioni critiche del passo dei motori. */
    uint32_t sez_max;      /**< Durata [cicli]. */
    uint32_t rx_n;         /**< Distanze misurate tra cornici dell'ESP32. */
    uint32_t rx_min;       /**< Tempo minimo tra le fini di due cornici [us]. */
    uint32_t rx_sotto_1ms; /**< Distanze sotto 1 ms. */
    uint32_t rx_sotto_5ms; /**< Distanze sotto 5 ms. */
    uint32_t senza_avviso; /**< Attivazioni a evento senza l'istante di rilascio. */
    uint32_t inizio;       /**< Inizio delle misure [ms]. */
    uint32_t adesso;       /**< Ultimo giro di tDiag [ms]. */
    uint32_t corse;        /**< Prove sui motori completate. */
    uint32_t tick_n;       /**< Tick di FreeRTOS. */
    uint32_t tick_min;     /**< Ritardo del tick dalla ricarica di SysTick, minimo [cicli]. */
    uint32_t tick_max;     /**< Come sopra, massimo [cicli]. */
    uint32_t tick_oltre;   /**< Tick in ritardo di più di G0_TEMPI_TICK_CICLI. */
    uint32_t annullate;    /**< Volte in cui le corse ripetute sono state annullate. */
    uint32_t pari_n[G0_TEMPI_PARI];   /**< Interrupt con la stessa priorità del tick. */
    uint32_t pari_max[G0_TEMPI_PARI]; /**< Durata, TIM17 e TIM6 compresi [cicli]. */
    uint32_t part_n;       /**< Partenze di tMotor senza tSafety in mezzo. */
    uint32_t part_max;     /**< Dal tick di rilascio all'inizio di tMotor [us]. */
    uint32_t part_saf_max; /**< Come sopra, se nel frattempo ha girato tSafety [us]. */
    g0_tempi_voce_t voce[G0_TEMPI_VOCI];
} g0_tempi_t;

#if (G0_MISURA_TEMPI != 0)
/** @brief Registro del firmware, definito in app_freertos.c. */
extern volatile g0_tempi_t g0_tempi;

/** @brief Ritardo del tick, chiamata da xTaskIncrementTick (traceTASK_INCREMENT_TICK). */
void g0_tempi_al_tick(void);
#endif

/** @brief Azzera le misure e scrive magic; il costo resta. ora: istante di inizio [ms]. */
void g0_tempi_azzera(volatile g0_tempi_t *t, uint32_t ora);

/**
 * @brief Tempo passato da un tick di rilascio.
 * @param tick      Tick contati dal rilascio.
 * @param val       SysTick->VAL (conta all'indietro).
 * @param in_attesa Interrupt del tick già scattato ma non ancora servito: val va letto dopo.
 * @return Tempo dal rilascio [us].
 */
uint32_t g0_tempi_da_tick(uint32_t tick, uint32_t val, bool in_attesa);

/**
 * @brief Cicli tra due letture di SysTick->VAL distanti meno di un tick.
 * @param inizio Prima lettura.
 * @param fine   Seconda lettura.
 */
uint32_t g0_tempi_cicli(uint32_t inizio, uint32_t fine);

/** @brief Registra un'attivazione di un task, tempi in us; ora in ms. */
void g0_tempi_job(volatile g0_tempi_voce_t *v, uint32_t exec, uint32_t resp, uint32_t ora);

/**
 * @brief Registra il ritardo di un tick. Un ritardo oltre 1 ms non si vede.
 * @param t   Registro.
 * @param val SysTick->VAL all'inizio del tick (conta all'indietro).
 */
void g0_tempi_tick(volatile g0_tempi_t *t, uint32_t val);

/** @brief Registra un interrupt con la stessa priorità del tick [cicli]. */
void g0_tempi_pari(volatile g0_tempi_t *t, g0_tempi_pari_t chi, uint32_t cicli);

/**
 * @brief Registra una partenza di tMotor.
 * @param t       Registro.
 * @param ritardo Dal tick di rilascio [us].
 * @param safety  tSafety ha girato dalla partenza precedente.
 */
void g0_tempi_partenza(volatile g0_tempi_t *t, uint32_t ritardo, bool safety);

/** @brief Registra una sezione critica del passo dei motori [cicli]. */
void g0_tempi_sezione(volatile g0_tempi_t *t, uint32_t cicli);

/**
 * @brief Registra un interrupt di TIM17.
 * @param t       Registro.
 * @param cicli   Durata.
 * @param ritardo Ritardo dall'evento [cicli], 0 se non si può ricavare.
 */
void g0_tempi_isr(volatile g0_tempi_t *t, uint32_t cicli, uint32_t ritardo);

/** @brief Registra la distanza tra le fini di due cornici ricevute [us]. */
void g0_tempi_rx(volatile g0_tempi_t *t, uint32_t distanza);

#endif /* G0_TEMPI_H */
