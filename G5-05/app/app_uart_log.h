#ifndef APP_UART_LOG_H
#define APP_UART_LOG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  APP_OK    = 0,
  APP_ERROR = -1
} app_ret_t;

/* Observable USART2 register and runtime snapshots for debugger Watch */
extern volatile uint32_t g_usart2_brr_snapshot;
extern volatile uint32_t g_usart2_cr1_snapshot;
extern volatile uint32_t g_usart2_isr_snapshot;
extern volatile uint32_t g_log_line_count;
extern volatile uint32_t g_led_toggle_count;

app_ret_t app_log_init(void);
void      app_log_step(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_UART_LOG_H */
