#ifndef UART_CMD_H
#define UART_CMD_H

#include "fsm_ctrl.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  UART_CMD_NONE       = 0,
  UART_CMD_HELP       = 1,
  UART_CMD_STATUS     = 2,
  UART_CMD_NEXT       = 3,
  UART_CMD_SET_MODE   = 4,
  UART_CMD_LOCK       = 5,
  UART_CMD_UNLOCK     = 6,
  UART_CMD_REPORT_ON  = 7,
  UART_CMD_REPORT_OFF = 8,
  UART_CMD_UNKNOWN    = 9,
  UART_CMD_OVERFLOW   = 10
} uart_cmd_kind_t;

typedef struct
{
  uart_cmd_kind_t kind;
  fsm_state_t     mode_arg;
  char            raw_line[64];
} uart_cmd_msg_t;

extern volatile uint32_t g_uart_rx_bytes;
extern volatile uint32_t g_uart_ht_events;
extern volatile uint32_t g_uart_tc_events;
extern volatile uint32_t g_uart_idle_events;
extern volatile uint32_t g_uart_rb_drop;
extern volatile uint32_t g_uart_err_count;
extern volatile uint32_t g_uart_rec_count;

uint32_t uart_cmd_rb_selftest(void);
int      uart_cmd_init(void);
void     uart_cmd_send_str(const char *str);
uint8_t  uart_cmd_poll(uart_cmd_msg_t *out_msg);
uint8_t  uart_cmd_is_idle(void);

#ifdef __cplusplus
}
#endif

#endif /* UART_CMD_H */
