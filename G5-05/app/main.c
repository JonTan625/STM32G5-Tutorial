#include "app_uart_log.h"
#include "mx_gpio_default.h"
#include "mx_system.h"

static void fatal_trap(void)
{
  while (1)
  {
    __NOP();
  }
}

static void error_loop(void)
{
  while (1)
  {
    HAL_GPIO_TogglePin(PG3_PORT, PG3_PIN);
    HAL_Delay(100U);
  }
}

int main(void)
{
  if (mx_system_init() != SYSTEM_OK)
  {
    fatal_trap();
  }

  if (app_log_init() != APP_OK)
  {
    error_loop();
  }

  while (1)
  {
    app_log_step();
  }
}

void HardFault_Handler(void)
{
  while (1)
  {
  }
}
