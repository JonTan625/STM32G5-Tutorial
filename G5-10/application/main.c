/**
  ******************************************************************************
  * @file    main.c
  * @brief   STM32G5 #10: TIM8_TRGO (1 kHz) -> ADC1 3-ch scan (PA0/VREFINT/TS)
  *          -> GPDMA1_CH1 circular linked-list ping-pong + DTS + Teleplot VCP.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "mx_basic_stdio_app.h"

/* Private variables ---------------------------------------------------------*/
app_status_t ExecStatus = EXEC_STATUS_UNKNOWN;

/* Private function prototypes -----------------------------------------------*/
static void error_handler(void);

int main(void)
{
  if (mx_system_init() != SYSTEM_OK)
  {
    ExecStatus = EXEC_STATUS_ERROR;
  }
  else
  {
    /* Bind libc stdout to USART2 (PA2, 115200 8N1) for Teleplot/VOFA+ telemetry. */
    (void)mx_basic_stdio_init();

    ExecStatus = app_init();

    while (ExecStatus != EXEC_STATUS_ERROR)
    {
      ExecStatus = app_process();
    }
  }

  if (ExecStatus != EXEC_STATUS_OK)
  {
    error_handler();
  }

  return 0;
}

static void error_handler(void)
{
  while (1)
  {
    led_on(MX_STATUS_LED);
    HAL_Delay(50U);
    led_off(MX_STATUS_LED);
    HAL_Delay(2000U);
  }
}

void HardFault_Handler(void)
{
  ExecStatus = EXEC_STATUS_ERROR;
  led_off(MX_STATUS_LED);
  while (1)
  {
  }
}
