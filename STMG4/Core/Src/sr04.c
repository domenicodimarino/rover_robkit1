#include "sr04.h"
#define DISTANCE_LIMIT 5000


void sr04_init(sr04_t *sr04_struct){
  // Enable trigger pin
  HAL_GPIO_WritePin(sr04_struct->trig_port, sr04_struct->trig_pin, GPIO_PIN_RESET);
  // Set input capture edge to rising
  __HAL_TIM_SET_CAPTUREPOLARITY(sr04_struct->echo_htim, sr04_struct->echo_channel, TIM_INPUTCHANNELPOLARITY_RISING);
  // Set capture flag to 0
  sr04_struct->capture_flag = 0;
  // Enable echo pin
  HAL_TIM_IC_Start_IT(sr04_struct->echo_htim, sr04_struct->echo_channel);
  HAL_TIM_Base_Start_IT(sr04_struct->echo_htim);
}

void sr04_trigger(sr04_t *sr04_struct){
  // Send pulse to trigger pin
  HAL_GPIO_WritePin(sr04_struct->trig_port, sr04_struct->trig_pin, GPIO_PIN_SET);
  HAL_Delay(1);
  HAL_GPIO_WritePin(sr04_struct->trig_port, sr04_struct->trig_pin, GPIO_PIN_RESET);
}

void sr04_read_distance(sr04_t *sr04_struct)
{
  switch (sr04_struct->capture_flag)
  {
    case 0:
      sr04_struct->start_counter = __HAL_TIM_GET_COUNTER(sr04_struct->echo_htim);
      sr04_struct->capture_flag = 1;
      sr04_struct->tim_update_count = 0;
      __HAL_TIM_SET_CAPTUREPOLARITY(sr04_struct->echo_htim, sr04_struct->echo_channel, TIM_INPUTCHANNELPOLARITY_FALLING);
      break;

    case 1:
    {
      // +1 perché il timer conta da 0 fino a Period incluso
      uint32_t period_ticks = sr04_struct->echo_htim->Init.Period + 1U;
      sr04_struct->end_counter = __HAL_TIM_GET_COUNTER(sr04_struct->echo_htim) + (sr04_struct->tim_update_count * period_ticks);
      sr04_struct->capture_flag = 0;

      uint32_t diff_ticks = sr04_struct->end_counter - sr04_struct->start_counter;
      uint32_t prescaler = sr04_struct->echo_htim->Init.Prescaler + 1U;
      uint32_t timer_clock_mhz = SystemCoreClock / 1000000U; // 16 MHz nel tuo caso

      // Calcolo esatto in mm per 10 °C (337.4 m/s)
      uint64_t numerator = (uint64_t)diff_ticks * prescaler * 3374ULL;
      uint64_t denominator = (uint64_t)timer_clock_mhz * 20000ULL;
      uint32_t raw_distance = (uint32_t)(numerator / denominator);

      const uint32_t OFFSET_MM = 30U;
      sr04_struct->distance = raw_distance - OFFSET_MM;

      // Distance limit
      if (sr04_struct->distance > DISTANCE_LIMIT)
      {
        sr04_struct->distance = sr04_struct->last_distance;
      }
      sr04_struct->last_distance = sr04_struct->distance;

      __HAL_TIM_SET_CAPTUREPOLARITY(sr04_struct->echo_htim, sr04_struct->echo_channel, TIM_INPUTCHANNELPOLARITY_RISING);
      break;
    }
  }
}
