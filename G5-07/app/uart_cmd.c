#include "uart_cmd.h"
#include "mx_usart2.h"
#include "stm32g5xx_ll_dma.h"
#include "stm32g5xx_ll_usart.h"

#include <ctype.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#define UART_TX_TIMEOUT_MS 1000U
#define DMA_ALIGNMENT      8U
#define DMA_RX_BUF_SIZE    64U
#define RB_SIZE            256U /* Power of 2 */
#define RB_MASK            (RB_SIZE - 1U)
#define CMD_LINE_MAX       64U

typedef struct
{
  uint8_t           buf[RB_SIZE];
  volatile uint32_t head;
  volatile uint32_t tail;
  volatile uint32_t drop_count;
} spsc_ring_t;

static hal_uart_handle_t *s_uart = NULL;

__attribute__((section("non_cacheable_area"), aligned(DMA_ALIGNMENT)))
static uint8_t s_dma_rx_buf[DMA_RX_BUF_SIZE] = {0U};

static spsc_ring_t       s_rx_ring;
static volatile uint32_t s_dma_old_pos     = 0U;
static volatile uint8_t  s_rx_need_restart = 0U;

static char     s_line[CMD_LINE_MAX];
static uint32_t s_line_len       = 0U;
static uint8_t  s_line_truncated = 0U;

volatile uint32_t g_uart_rx_bytes    = 0U;
volatile uint32_t g_uart_ht_events   = 0U;
volatile uint32_t g_uart_tc_events   = 0U;
volatile uint32_t g_uart_idle_events = 0U;
volatile uint32_t g_uart_rb_drop     = 0U;
volatile uint32_t g_uart_err_count   = 0U;
volatile uint32_t g_uart_rec_count   = 0U;

static void rb_reset(spsc_ring_t *rb)
{
  rb->head       = 0U;
  rb->tail       = 0U;
  rb->drop_count = 0U;
}

static uint32_t rb_used(const spsc_ring_t *rb)
{
  return (uint32_t)(rb->head - rb->tail);
}

static uint8_t rb_push(spsc_ring_t *rb, uint8_t b)
{
  if (rb_used(rb) >= RB_SIZE)
  {
    rb->drop_count++;
    g_uart_rb_drop = rb->drop_count;
    return 0U;
  }
  rb->buf[rb->head & RB_MASK] = b;
  __DMB();
  rb->head++;
  return 1U;
}

static uint8_t rb_pop(spsc_ring_t *rb, uint8_t *out)
{
  if (rb->head == rb->tail)
  {
    return 0U;
  }
  *out = rb->buf[rb->tail & RB_MASK];
  __DMB();
  rb->tail++;
  return 1U;
}

uint32_t uart_cmd_rb_selftest(void)
{
  uint32_t i;
  uint8_t  v = 0U;

  rb_reset(&s_rx_ring);
  for (i = 0U; i < (RB_SIZE + 4U); i++)
  {
    (void)rb_push(&s_rx_ring, (uint8_t)(i & 0xFFU));
  }
  if ((rb_used(&s_rx_ring) != RB_SIZE) || (s_rx_ring.drop_count != 4U))
  {
    return 0U;
  }
  for (i = 0U; i < RB_SIZE; i++)
  {
    if ((rb_pop(&s_rx_ring, &v) == 0U) || (v != (uint8_t)(i & 0xFFU)))
    {
      return 0U;
    }
  }
  if (rb_used(&s_rx_ring) != 0U)
  {
    return 0U;
  }
  rb_reset(&s_rx_ring);
  g_uart_rb_drop = 0U;
  return 1U;
}

static void dma_drain_to_ring(uint32_t new_pos)
{
  uint32_t old_pos = s_dma_old_pos;
  uint32_t i;

  if (new_pos > DMA_RX_BUF_SIZE) { new_pos = DMA_RX_BUF_SIZE; }
  if (new_pos == old_pos) { return; }

  if (new_pos > old_pos)
  {
    for (i = old_pos; i < new_pos; i++)
    {
      (void)rb_push(&s_rx_ring, s_dma_rx_buf[i]);
      g_uart_rx_bytes++;
    }
  }
  else
  {
    for (i = old_pos; i < DMA_RX_BUF_SIZE; i++)
    {
      (void)rb_push(&s_rx_ring, s_dma_rx_buf[i]);
      g_uart_rx_bytes++;
    }
    for (i = 0U; i < new_pos; i++)
    {
      (void)rb_push(&s_rx_ring, s_dma_rx_buf[i]);
      g_uart_rx_bytes++;
    }
  }
  s_dma_old_pos = (new_pos >= DMA_RX_BUF_SIZE) ? 0U : new_pos;
}

static uint32_t dma_get_hw_pos(const hal_uart_handle_t *huart)
{
  uint32_t rem = LL_DMA_GetBlkDataLength((DMA_Channel_TypeDef *)(uint32_t)huart->hdma_rx->instance);
  return ((rem == 0U) || (rem >= DMA_RX_BUF_SIZE)) ? 0U : (DMA_RX_BUF_SIZE - rem);
}

static void on_rx_half_cplt(hal_uart_handle_t *huart)
{
  (void)huart;
  g_uart_ht_events++;
  if (s_dma_old_pos < (DMA_RX_BUF_SIZE / 2U))
  {
    dma_drain_to_ring(DMA_RX_BUF_SIZE / 2U);
  }
}

static void on_rx_cplt(hal_uart_handle_t *huart, uint32_t size_byte, hal_uart_rx_event_types_t rx_event)
{
  if (rx_event == HAL_UART_RX_EVENT_TC)
  {
    g_uart_tc_events++;
    dma_drain_to_ring(dma_get_hw_pos(huart));
  }
  else
  {
    g_uart_idle_events++;
    dma_drain_to_ring((size_byte >= DMA_RX_BUF_SIZE) ? 0U : size_byte);
  }
}

static void on_rx_error(hal_uart_handle_t *huart)
{
  (void)huart;
  g_uart_err_count++;
  s_rx_need_restart = 1U;
}

static hal_status_t start_circular_rx(void)
{
  LL_USART_RequestRxDataFlush(USART2);
  LL_USART_ClearFlag(USART2, LL_USART_ICR_ORECF | LL_USART_ICR_FECF |
                             LL_USART_ICR_NECF  | LL_USART_ICR_PECF | LL_USART_ICR_IDLECF);
  s_dma_old_pos = 0U;
  return HAL_UART_ReceiveToIdle_DMA(s_uart, s_dma_rx_buf, DMA_RX_BUF_SIZE);
}

int uart_cmd_init(void)
{
  s_uart = mx_usart2_uart_init();
  if (s_uart == NULL)
  {
    return -1;
  }

  if ((HAL_UART_RegisterRxHalfCpltCallback(s_uart, on_rx_half_cplt) != HAL_OK) ||
      (HAL_UART_RegisterRxCpltCallback(s_uart, on_rx_cplt) != HAL_OK) ||
      (HAL_UART_RegisterErrorCallback(s_uart, on_rx_error) != HAL_OK))
  {
    return -1;
  }

  if (start_circular_rx() != HAL_OK)
  {
    return -1;
  }
  return 0;
}

void uart_cmd_send_str(const char *str)
{
  size_t len = strlen(str);
  if ((s_uart != NULL) && (len > 0U))
  {
    (void)HAL_UART_Transmit(s_uart, (const uint8_t *)str, (uint32_t)len, UART_TX_TIMEOUT_MS);
  }
}

static int str_ieq(const char *a, const char *b)
{
  while ((*a != '\0') && (*b != '\0'))
  {
    if (toupper((unsigned char)*a) != toupper((unsigned char)*b))
    {
      return 0;
    }
    a++;
    b++;
  }
  return ((*a == '\0') && (*b == '\0')) ? 1 : 0;
}

static void parse_line(const char *line, uart_cmd_msg_t *out)
{
  memset(out, 0, sizeof(*out));
  (void)snprintf(out->raw_line, sizeof(out->raw_line), "%s", line);

  if (str_ieq(line, "HELP") != 0)              { out->kind = UART_CMD_HELP; }
  else if (str_ieq(line, "STATUS") != 0)       { out->kind = UART_CMD_STATUS; }
  else if (str_ieq(line, "NEXT") != 0)         { out->kind = UART_CMD_NEXT; }
  else if (str_ieq(line, "MODE OFF") != 0)     { out->kind = UART_CMD_SET_MODE; out->mode_arg = FSM_OFF; }
  else if (str_ieq(line, "MODE SLOW") != 0)    { out->kind = UART_CMD_SET_MODE; out->mode_arg = FSM_SLOW; }
  else if (str_ieq(line, "MODE FAST") != 0)    { out->kind = UART_CMD_SET_MODE; out->mode_arg = FSM_FAST; }
  else if (str_ieq(line, "MODE HEARTBEAT") != 0) { out->kind = UART_CMD_SET_MODE; out->mode_arg = FSM_HEARTBEAT; }
  else if (str_ieq(line, "LOCK") != 0)         { out->kind = UART_CMD_LOCK; }
  else if (str_ieq(line, "UNLOCK") != 0)       { out->kind = UART_CMD_UNLOCK; }
  else if (str_ieq(line, "REPORT ON") != 0)    { out->kind = UART_CMD_REPORT_ON; }
  else if (str_ieq(line, "REPORT OFF") != 0)   { out->kind = UART_CMD_REPORT_OFF; }
  else                                         { out->kind = UART_CMD_UNKNOWN; }
}

uint8_t uart_cmd_poll(uart_cmd_msg_t *out_msg)
{
  uint8_t ch = 0U;

  if (s_rx_need_restart != 0U)
  {
    char tx[96];

    while (rb_pop(&s_rx_ring, &ch) != 0U)
    {
    }
    s_line_len       = 0U;
    s_line_truncated = 0U;

    if (start_circular_rx() == HAL_OK)
    {
      s_rx_need_restart = 0U;
      g_uart_rec_count++;
      (void)snprintf(tx, sizeof(tx), "[WARN] UART RX recovered (err=%" PRIu32 ", rec=%" PRIu32 ")\r\n",
                     g_uart_err_count, g_uart_rec_count);
      uart_cmd_send_str(tx);
    }
  }

  while (rb_pop(&s_rx_ring, &ch) != 0U)
  {
    if ((ch == '\r') || (ch == '\n'))
    {
      if (s_line_truncated != 0U)
      {
        s_line_len       = 0U;
        s_line_truncated = 0U;
        memset(out_msg, 0, sizeof(*out_msg));
        out_msg->kind = UART_CMD_OVERFLOW;
        return 1U;
      }
      if (s_line_len > 0U)
      {
        s_line[s_line_len] = '\0';
        s_line_len         = 0U;
        parse_line(s_line, out_msg);
        return 1U;
      }
    }
    else if (s_line_len < (CMD_LINE_MAX - 1U))
    {
      s_line[s_line_len++] = (char)ch;
    }
    else
    {
      s_line_truncated = 1U;
    }
  }

  return 0U;
}

uint8_t uart_cmd_is_idle(void)
{
  return ((s_rx_need_restart == 0U) && (rb_used(&s_rx_ring) == 0U)) ? 1U : 0U;
}
