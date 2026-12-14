/**
  ******************************************************************************
  * @file    main.c
  * @brief   STM32G5 #11: DAC6 -> OPAMP3 (PB1 Follower/PGA) -> ADC1_IN12
  *          zero-wiring analog interconnect with unconditional USART2 Teleplot.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "mx_basic_stdio_app.h"

/* Private variables ---------------------------------------------------------*/
app_status_t ExecStatus = EXEC_STATUS_UNKNOWN;

/* Private function prototypes -----------------------------------------------*/
static void fatal_trap(void);
static void error_handler(void);

int main(void)
{
  if (mx_system_init() != SYSTEM_OK)
  {
    ExecStatus = EXEC_STATUS_ERROR;
    fatal_trap();
  }

  /* Bind stdout to USART2 VCP (115200 8N1) unconditionally for Teleplot output */
  mx_basic_stdio_init();

  ExecStatus = app_init();
  while (ExecStatus != EXEC_STATUS_ERROR)
  {
    ExecStatus = app_process();
  }

  error_handler();
  return 0;
}

static void fatal_trap(void)
{
  while (1)
  {
    __NOP();
  }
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
  while (1)
  {
  }
}
