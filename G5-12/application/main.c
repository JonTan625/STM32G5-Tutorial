/**
  ******************************************************************************
  * file           : main.c
  * brief          : STM32G5 #12 main entry: COMP1 20 ns comparator zero-wiring
  *                  hysteresis, window mode & TIM8 hardware break lab.
  ******************************************************************************
  */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "mx_basic_stdio_app.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
app_status_t ExecStatus = EXEC_STATUS_UNKNOWN; /* application status */

/* Private functions prototype -----------------------------------------------*/
static void error_handler(void);
static void fatal_trap(void);

int main(void)
{
  if (mx_system_init() != SYSTEM_OK)
  {
    ExecStatus = EXEC_STATUS_ERROR;
    fatal_trap();
  }

  /* Unconditionally bind printf to STLINK-V3EC VCP (USART2, 115200 8N1). */
  if (mx_basic_stdio_init() != SYSTEM_OK)
  {
    ExecStatus = EXEC_STATUS_ERROR;
    error_handler();
  }

  ExecStatus = app_init();

  while (ExecStatus != EXEC_STATUS_ERROR)
  {
    ExecStatus = app_process();
  }

  error_handler();
  return (0);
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

static void fatal_trap(void)
{
  /* Safe trap without HAL_Delay when system clock / SysTick init failed. */
  while (1)
  {
    __NOP();
  }
}

void HardFault_Handler(void)
{
  while (1)
  {
    __NOP();
  }
}
