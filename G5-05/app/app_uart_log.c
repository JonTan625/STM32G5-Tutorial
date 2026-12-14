#include "app_uart_log.h"

#include <inttypes.h>
#include <stdio.h>

#include "mx_gpio_default.h"
#include "mx_usart2.h"
#include "retarget_printf.h"

#define APP_LED_PERIOD_MS 500U
#define APP_LOG_PERIOD_MS 1500U

volatile uint32_t g_usart2_brr_snapshot = 0U;
volatile uint32_t g_usart2_cr1_snapshot = 0U;
volatile uint32_t g_usart2_isr_snapshot = 0U;
volatile uint32_t g_log_line_count      = 0U;
volatile uint32_t g_led_toggle_count    = 0U;

static uint32_t s_last_led_ms = 0U;
static uint32_t s_last_log_ms = 0U;

static uint8_t is_elapsed(uint32_t now_ms, uint32_t last_ms, uint32_t period_ms)
{
  return ((uint32_t)(now_ms - last_ms) >= period_ms) ? 1U : 0U;
}

app_ret_t app_log_init(void)
{
  hal_uart_handle_t *p_uart = mx_usart2_uart_init();
  if (p_uart == NULL)
  {
    return APP_ERROR;
  }

  retarget_printf_bind(p_uart);

  /* Snapshot USART2 hardware registers right after HAL_UART_SetConfig() */
  g_usart2_brr_snapshot = USART2->BRR;
  g_usart2_cr1_snapshot = USART2->CR1;
  g_usart2_isr_snapshot = USART2->ISR;

  uint32_t anchor = HAL_GetTick();
  s_last_led_ms   = anchor;
  s_last_log_ms   = anchor;

  printf("\r\n[G5 #05] Standalone CubeMX2 Project Ready (NUCLEO-G564RE)\r\n");
  printf("[G5 #05] SYSCLK=%" PRIu32 " Hz, PCLK1=%" PRIu32 " Hz, USART2_BRR=0x%04" PRIX32 " (%" PRIu32 ")\r\n",
         HAL_RCC_GetSYSCLKFreq(), HAL_RCC_GetPCLK1Freq(), g_usart2_brr_snapshot, g_usart2_brr_snapshot);
  g_log_line_count = 2U;

  return APP_OK;
}

void app_log_step(void)
{
  uint32_t now = HAL_GetTick();

  if (is_elapsed(now, s_last_led_ms, APP_LED_PERIOD_MS) != 0U)
  {
    s_last_led_ms += APP_LED_PERIOD_MS;
    HAL_GPIO_TogglePin(PG3_PORT, PG3_PIN);
    g_led_toggle_count++;
  }

  if (is_elapsed(now, s_last_log_ms, APP_LOG_PERIOD_MS) != 0U)
  {
    GPIO_TypeDef *p_gpiog = HAL_GPIO_GetLLInstance(PG3_PORT);
    uint32_t led_state    = ((p_gpiog->ODR & PG3_PIN) != 0U) ? 1U : 0U;

    s_last_log_ms += APP_LOG_PERIOD_MS;
    g_log_line_count++;
    g_usart2_isr_snapshot = USART2->ISR;
    printf("[%" PRIu32 " ms] #%" PRIu32 " LD1(PG3)=%" PRIu32 " toggles=%" PRIu32 " tx_bytes=%" PRIu32 "\r\n",
           now, g_log_line_count, led_state, g_led_toggle_count, g_printf_tx_bytes);
  }

  __WFI();
}
