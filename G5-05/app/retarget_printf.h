#ifndef RETARGET_PRINTF_H
#define RETARGET_PRINTF_H

#include <stdint.h>
#include "stm32_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Observable counters for debugger Watch cross-check */
extern volatile uint32_t g_printf_write_calls;
extern volatile uint32_t g_printf_tx_bytes;

/**
 * @brief Bind a configured HAL2 UART handle to GCC/newlib stdout _write().
 * @param p_uart Pointer returned by mx_usart2_uart_init().
 */
void retarget_printf_bind(hal_uart_handle_t *p_uart);

#ifdef __cplusplus
}
#endif

#endif /* RETARGET_PRINTF_H */
