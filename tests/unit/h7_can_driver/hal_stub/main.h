/* HAL minima per i test su PC di h7_can. SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef MAIN_H
#define MAIN_H
#include <stdint.h>
typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;
typedef struct { int unused; } SPI_HandleTypeDef;
typedef struct { int unused; } GPIO_TypeDef;
extern GPIO_TypeDef g_port;
#define CAN_CS_GPIO_Port (&g_port)
#define CAN_CS_Pin       ((uint16_t)0x0400U)
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *h, const uint8_t *tx, uint8_t *rx,
                                          uint16_t len, uint32_t timeout);
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);
#endif
