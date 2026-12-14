/**
  ******************************************************************************
  * file           : main.c
  * brief          : G5-06 UART IDLE + Circular DMA command receiver entry.
  ******************************************************************************
  */
#include "main.h"

app_status_t ExecStatus = EXEC_STATUS_UNKNOWN;

static void error_handler(void)
{
  while (1)
  {
    led_on(MX_STATUS_LED);
    HAL_Delay(50);
    led_off(MX_STATUS_LED);
    HAL_Delay(2000);
  }
}

int main(void)
{
  if (mx_system_init() != SYSTEM_OK)
  {
    ExecStatus = EXEC_STATUS_ERROR;
  }
  else
  {
    ExecStatus = app_init();

    /* Continuous non-blocking command & recovery loop (LED controlled by commands) */
    while (ExecStatus != EXEC_STATUS_ERROR)
    {
      ExecStatus = app_process();
    }
  }

  error_handler();
  return (0);
}

void HardFault_Handler(void)
{
  ExecStatus = EXEC_STATUS_ERROR;
  led_off(MX_STATUS_LED);
  while (1)
  {
  }
}
