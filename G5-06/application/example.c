/**
  ******************************************************************************
  * file           : example.c
  * brief          : G5-06 standard UART RX paradigm:
  *                  USART2 IDLE + GPDMA1_CH0 circular DMA (HT/TC/IDLE)
  *                  -> lock-free SPSC RingBuffer (256 B)
  *                  -> ORE/FE/NE/PE error auto-recovery
  *                  -> non-blocking line command parser.
  ******************************************************************************
  */

#include "example.h"
#include "stm32g5xx_ll_dma.h"
#include "stm32g5xx_ll_usart.h"

#include <ctype.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#define UART_TX_TIMEOUT_MS 1000U
#define DMA_ALIGNMENT      8U
#define DMA_RX_BUF_SIZE    64U
#define RB_SIZE            256U /* Must be a power of 2 */
#define RB_MASK            (RB_SIZE - 1U)
#define CMD_LINE_MAX       64U
#define TX_LINE_MAX        192U

typedef struct
{
  uint8_t           buf[RB_SIZE];
  volatile uint32_t head;       /* Written only by ISR producer */
  volatile uint32_t tail;       /* Written only by main-loop consumer */
  volatile uint32_t drop_count; /* Bytes dropped when RingBuffer is full */
  volatile uint32_t high_water; /* Peak occupancy observed */
} spsc_ring_t;

static hal_uart_handle_t *s_uart = NULL;

/* DMA circular RX buffer: 8-byte aligned in non-cacheable region */
__attribute__((section("non_cacheable_area"), aligned(DMA_ALIGNMENT)))
static uint8_t s_dma_rx_buf[DMA_RX_BUF_SIZE] = {0U};

static spsc_ring_t       s_rx_ring;
static volatile uint32_t s_dma_old_pos     = 0U;
static volatile uint8_t  s_rx_need_restart = 0U;

static char     s_cmd_line[CMD_LINE_MAX];
static uint32_t s_cmd_len       = 0U;
static uint8_t  s_cmd_truncated = 0U;
static uint8_t  s_led_state     = 0U;

/* Observable counters for debugger Watch and STATUS command */
volatile uint32_t g_rb_selftest_ok      = 0U;
volatile uint32_t g_rx_total_bytes      = 0U;
volatile uint32_t g_rx_ht_events        = 0U;
volatile uint32_t g_rx_tc_events        = 0U;
volatile uint32_t g_rx_idle_events      = 0U;
volatile uint32_t g_rb_drop_count       = 0U;
volatile uint32_t g_rb_high_water       = 0U;
volatile uint32_t g_uart_error_count    = 0U;
volatile uint32_t g_uart_recovery_count = 0U;
volatile uint32_t g_cmd_ok_count        = 0U;
volatile uint32_t g_cmd_unknown_count   = 0U;
volatile uint32_t g_cmd_overflow_count  = 0U;
volatile uint32_t g_last_uart_err_code  = 0U;

static void rb_reset(spsc_ring_t *rb)
{
  rb->head       = 0U;
  rb->tail       = 0U;
  rb->drop_count = 0U;
  rb->high_water = 0U;
}

static uint32_t rb_used(const spsc_ring_t *rb)
{
  return (uint32_t)(rb->head - rb->tail);
}

static uint8_t rb_push(spsc_ring_t *rb, uint8_t byte)
{
  uint32_t used = rb_used(rb);
  if (used >= RB_SIZE)
  {
    rb->drop_count++;
    g_rb_drop_count = rb->drop_count;
    return 0U;
  }

  rb->buf[rb->head & RB_MASK] = byte;
  __DMB();
  rb->head++;

  used++;
  if (used > rb->high_water)
  {
    rb->high_water  = used;
    g_rb_high_water = used;
  }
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

/**
 * @brief Deterministic power-of-2 wrap & overflow self-test executed at startup.
 */
static uint32_t rb_run_selftest(void)
{
  uint32_t i;
  uint8_t  val = 0U;

  rb_reset(&s_rx_ring);
  /* Push 260 bytes into 256-byte ring: expect 256 accepted, 4 dropped */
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
    if ((rb_pop(&s_rx_ring, &val) == 0U) || (val != (uint8_t)(i & 0xFFU)))
    {
      return 0U;
    }
  }
  if (rb_used(&s_rx_ring) != 0U)
  {
    return 0U;
  }

  /* Reset counters cleanly before live UART RX starts */
  rb_reset(&s_rx_ring);
  g_rb_drop_count = 0U;
  g_rb_high_water = 0U;
  return 1U;
}

/**
 * @brief Drain newly arrived DMA bytes in [old_pos, new_pos) into the RingBuffer.
 */
static void dma_drain_to_ring(uint32_t new_pos)
{
  uint32_t old_pos = s_dma_old_pos;
  uint32_t i;

  if (new_pos > DMA_RX_BUF_SIZE)
  {
    new_pos = DMA_RX_BUF_SIZE;
  }

  if (new_pos == old_pos)
  {
    return;
  }

  if (new_pos > old_pos)
  {
    for (i = old_pos; i < new_pos; i++)
    {
      (void)rb_push(&s_rx_ring, s_dma_rx_buf[i]);
      g_rx_total_bytes++;
    }
  }
  else
  {
    for (i = old_pos; i < DMA_RX_BUF_SIZE; i++)
    {
      (void)rb_push(&s_rx_ring, s_dma_rx_buf[i]);
      g_rx_total_bytes++;
    }
    for (i = 0U; i < new_pos; i++)
    {
      (void)rb_push(&s_rx_ring, s_dma_rx_buf[i]);
      g_rx_total_bytes++;
    }
  }

  s_dma_old_pos = (new_pos >= DMA_RX_BUF_SIZE) ? 0U : new_pos;
}

static uint32_t dma_get_hw_pos(const hal_uart_handle_t *huart)
{
  uint32_t rem = LL_DMA_GetBlkDataLength((DMA_Channel_TypeDef *)(uint32_t)huart->hdma_rx->instance);
  return ((rem == 0U) || (rem >= DMA_RX_BUF_SIZE)) ? 0U : (DMA_RX_BUF_SIZE - rem);
}

static void on_uart_rx_half_cplt(hal_uart_handle_t *huart)
{
  (void)huart;
  g_rx_ht_events++;

  /* Drain only the first half once; prevents duplication/reorder when HT+TC or IDLE+HT collide */
  if (s_dma_old_pos < (DMA_RX_BUF_SIZE / 2U))
  {
    dma_drain_to_ring(DMA_RX_BUF_SIZE / 2U);
  }
}

static void on_uart_rx_cplt(hal_uart_handle_t *huart, uint32_t size_byte, hal_uart_rx_event_types_t rx_event)
{
  if (rx_event == HAL_UART_RX_EVENT_TC)
  {
    g_rx_tc_events++;
    dma_drain_to_ring(dma_get_hw_pos(huart));
  }
  else
  {
    g_rx_idle_events++;
    dma_drain_to_ring((size_byte >= DMA_RX_BUF_SIZE) ? 0U : size_byte);
  }
}

static void on_uart_error(hal_uart_handle_t *huart)
{
  g_uart_error_count++;
  g_last_uart_err_code = HAL_UART_GetLastErrorCodes(huart);
  s_rx_need_restart    = 1U;
}

static void uart_send_str(const char *str)
{
  size_t len = strlen(str);
  if (len > 0U)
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

static int str_istartswith(const char *s, const char *prefix)
{
  while (*prefix != '\0')
  {
    if (toupper((unsigned char)*s) != toupper((unsigned char)*prefix))
    {
      return 0;
    }
    s++;
    prefix++;
  }
  return 1;
}

static void cmd_execute(const char *line)
{
  char tx[TX_LINE_MAX];

  if (str_ieq(line, "HELP") != 0)
  {
    g_cmd_ok_count++;
    uart_send_str("CMD: HELP | STATUS | LED ON | LED OFF | LED TOGGLE | ECHO <text>\r\n");
  }
  else if (str_ieq(line, "STATUS") != 0)
  {
    g_cmd_ok_count++;
    (void)snprintf(
      tx, sizeof(tx),
      "STAT up=%" PRIu32 "ms led=%u rx=%" PRIu32 " ht=%" PRIu32 " tc=%" PRIu32 " idle=%" PRIu32
      " rb_hi=%" PRIu32 " drop=%" PRIu32 " err=%" PRIu32 " rec=%" PRIu32 " ok=%" PRIu32 "\r\n",
      HAL_GetTick(), (unsigned)s_led_state, g_rx_total_bytes, g_rx_ht_events, g_rx_tc_events,
      g_rx_idle_events, g_rb_high_water, g_rb_drop_count, g_uart_error_count,
      g_uart_recovery_count, g_cmd_ok_count);
    uart_send_str(tx);
  }
  else if (str_ieq(line, "LED ON") != 0)
  {
    g_cmd_ok_count++;
    led_on(MX_STATUS_LED);
    s_led_state = 1U;
    uart_send_str("OK LED=ON\r\n");
  }
  else if (str_ieq(line, "LED OFF") != 0)
  {
    g_cmd_ok_count++;
    led_off(MX_STATUS_LED);
    s_led_state = 0U;
    uart_send_str("OK LED=OFF\r\n");
  }
  else if (str_ieq(line, "LED TOGGLE") != 0)
  {
    g_cmd_ok_count++;
    HAL_GPIO_TogglePin(MX_STATUS_LED_GPIO_PORT, MX_STATUS_LED_PIN);
    s_led_state = (s_led_state == 0U) ? 1U : 0U;
    uart_send_str((s_led_state != 0U) ? "OK LED=ON\r\n" : "OK LED=OFF\r\n");
  }
  else if (str_istartswith(line, "ECHO ") != 0)
  {
    g_cmd_ok_count++;
    (void)snprintf(tx, sizeof(tx), "ECHO: %s\r\n", line + 5);
    uart_send_str(tx);
  }
  else
  {
    g_cmd_unknown_count++;
    (void)snprintf(tx, sizeof(tx), "ERR UNKNOWN: %s (type HELP)\r\n", line);
    uart_send_str(tx);
  }
}

static hal_status_t uart_start_circular_rx(void)
{
  /* Flush any stale byte latched in RDR and clear ORE/FE/NE/PE/IDLE before (re)arming DMA */
  LL_USART_RequestRxDataFlush(USART2);
  LL_USART_ClearFlag(USART2, LL_USART_ICR_ORECF | LL_USART_ICR_FECF |
                             LL_USART_ICR_NECF  | LL_USART_ICR_PECF | LL_USART_ICR_IDLECF);
  s_dma_old_pos = 0U;
  return HAL_UART_ReceiveToIdle_DMA(s_uart, s_dma_rx_buf, DMA_RX_BUF_SIZE);
}

app_status_t app_init(void)
{
  char tx[TX_LINE_MAX];

  g_rb_selftest_ok = rb_run_selftest();
  if (g_rb_selftest_ok == 0U)
  {
    return EXEC_STATUS_ERROR;
  }

  s_uart = mx_example_uart_init();
  if (s_uart == NULL)
  {
    return EXEC_STATUS_ERROR;
  }

  /* Register ALL THREE HAL2 callbacks: HT + (TC/IDLE) + Error */
  if ((HAL_UART_RegisterRxHalfCpltCallback(s_uart, on_uart_rx_half_cplt) != HAL_OK) ||
      (HAL_UART_RegisterRxCpltCallback(s_uart, on_uart_rx_cplt) != HAL_OK) ||
      (HAL_UART_RegisterErrorCallback(s_uart, on_uart_error) != HAL_OK))
  {
    return EXEC_STATUS_ERROR;
  }

  led_off(MX_STATUS_LED);
  s_led_state = 0U;

  /* Start circular IDLE+DMA reception ONCE in app_init() */
  if (uart_start_circular_rx() != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  (void)snprintf(tx, sizeof(tx),
                 "\r\n[G5 #06] UART IDLE+CircularDMA Ready (rb_test=%" PRIu32 ", type HELP)\r\n",
                 g_rb_selftest_ok);
  uart_send_str(tx);
  return EXEC_STATUS_INIT_OK;
}

app_status_t app_process(void)
{
  uint8_t ch = 0U;

  /* 1. Auto-recover if ORE / FE / NE / PE / DMA aborted reception */
  if (s_rx_need_restart != 0U)
  {
    char tx[TX_LINE_MAX];

    /* Discard any partial/corrupted bytes accumulated before the error */
    while (rb_pop(&s_rx_ring, &ch) != 0U)
    {
    }
    s_cmd_len       = 0U;
    s_cmd_truncated = 0U;

    if (uart_start_circular_rx() != HAL_OK)
    {
      return EXEC_STATUS_ERROR;
    }

    s_rx_need_restart = 0U;
    g_uart_recovery_count++;
    (void)snprintf(tx, sizeof(tx),
                   "[WARN] UART RX recovered (err=%" PRIu32 ", rec=%" PRIu32 ", code=0x%08" PRIX32 ")\r\n",
                   g_uart_error_count, g_uart_recovery_count, g_last_uart_err_code);
    uart_send_str(tx);
  }

  /* 2. Drain RingBuffer and parse line commands terminated by '\r' or '\n' */
  while (rb_pop(&s_rx_ring, &ch) != 0U)
  {
    if ((ch == '\r') || (ch == '\n'))
    {
      if (s_cmd_truncated != 0U)
      {
        g_cmd_overflow_count++;
        uart_send_str("ERR LINE TOO LONG (max 63 chars)\r\n");
      }
      else if (s_cmd_len > 0U)
      {
        s_cmd_line[s_cmd_len] = '\0';
        cmd_execute(s_cmd_line);
      }
      s_cmd_len       = 0U;
      s_cmd_truncated = 0U;
    }
    else if (s_cmd_len < (CMD_LINE_MAX - 1U))
    {
      s_cmd_line[s_cmd_len++] = (char)ch;
    }
    else
    {
      s_cmd_truncated = 1U;
    }
  }

  /* 3. Sleep until next UART / DMA / SysTick interrupt when idle */
  if ((s_rx_need_restart == 0U) && (rb_used(&s_rx_ring) == 0U))
  {
    __WFI();
  }

  return EXEC_STATUS_OK;
}

app_status_t app_deinit(void)
{
  mx_example_uart_deinit();
  return EXEC_STATUS_OK;
}
