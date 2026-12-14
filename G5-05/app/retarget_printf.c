#include "retarget_printf.h"
#include <stdio.h>

#define PRINTF_TX_TIMEOUT_MS 1000U

static hal_uart_handle_t *s_log_uart = NULL;

volatile uint32_t g_printf_write_calls = 0U;
volatile uint32_t g_printf_tx_bytes    = 0U;

void retarget_printf_bind(hal_uart_handle_t *p_uart)
{
  s_log_uart = p_uart;
  /* Disable stdout buffering so prompts without '\n' also flush immediately */
  setvbuf(stdout, NULL, _IONBF, 0U);
}

#if defined(__GNUC__) && !defined(__clang__)
/**
 * @brief Strong symbol overriding the weak _write() in utilities/syscalls/syscalls.c.
 */
int _write(int file, char *ptr, int len)
{
  (void)file;

  if ((s_log_uart == NULL) || (ptr == NULL) || (len <= 0))
  {
    return 0;
  }

  if (HAL_UART_Transmit(s_log_uart, (const uint8_t *)ptr, (uint32_t)len, PRINTF_TX_TIMEOUT_MS) == HAL_OK)
  {
    g_printf_write_calls++;
    g_printf_tx_bytes += (uint32_t)len;
    return len;
  }

  return -1;
}
#endif
