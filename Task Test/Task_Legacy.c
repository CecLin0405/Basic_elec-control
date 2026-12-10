#include "main.h"          /* HAL_GetTick / can_flag / temp_ctrl_req */
#include "usart.h"         /* huart5 */
#include "bmi088.h"        /* bmi088_data / bmi088_temp_ctrl */
#include "gm6020.h"        /* GM6020_Motor */
#include "Task_Legacy.h"   /* extern motors[] */
#include "cmsis_os.h"      /* osDelay */
#include <stdio.h>         /* snprintf */

/* 遥测缓冲：原来在 main.c，随任务一起搬过来；static 避免符号污染 */
static char     uart_tx_data[128];
static uint32_t uart_time = 0;

void StartTask_Legacy(void *argument)
{
  uint32_t now;
  (void)argument;

  for (;;)
  {
    now = HAL_GetTick();

    /* ---- 1. 温控：TIM6 每 100 ms 置一次 temp_ctrl_req ---- */
    if (temp_ctrl_req)
    {
      temp_ctrl_req = 0;
      bmi088_temp_ctrl(&bmi088_data);
    }

    /* ---- 2. 遥测：CAN 每来一帧置一次 can_flag，限速 10 Hz ---- */
    if (can_flag)
    {
      can_flag = 0;

      if ((now - uart_time >= 100U) && (huart5.gState == HAL_UART_STATE_READY))
      {
        int tx_len = snprintf(uart_tx_data, sizeof(uart_tx_data),
                              "M1: A:%.1f S:%d T:%d | M2: A:%.1f S:%d T:%d",
                              motors[0].feedback.total_angle_degree,
                              motors[0].feedback.speed_rpm,
                              motors[0].feedback.temp,
                              motors[1].feedback.total_angle_degree,
                              motors[1].feedback.speed_rpm,
                              motors[1].feedback.temp);

        if (tx_len > 0)
        {
          HAL_UART_Transmit_DMA(&huart5, (uint8_t *)uart_tx_data, (uint16_t)tx_len);
        }
        uart_time = now;
      }
    }

    osDelay(1);
  }
}
