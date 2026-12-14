#include "btn_debounce.h"
#include "fsm_ctrl.h"
#include "mx_led.h"
#include "mx_system.h"
#include "uart_cmd.h"

#include <inttypes.h>
#include <stdio.h>

#define TELEMETRY_PERIOD_MS 2000U
#define TX_BUF_SIZE         192U

volatile uint32_t g_selftest_mask      = 0U; /* bit0=BTN, bit1=RB, bit2=FSM -> 0x07 PASS */
volatile uint32_t g_telemetry_enabled  = 1U;
volatile uint32_t g_telemetry_tx_count = 0U;

static uint32_t s_last_report_ms = 0U;

static void error_loop(void)
{
  while (1)
  {
    led_on(MX_STATUS_LED);
    HAL_Delay(80U);
    led_off(MX_STATUS_LED);
    HAL_Delay(1920U);
  }
}

static void report_transition(const fsm_result_t *res, const char *src, uint32_t now_ms)
{
  char tx[TX_BUF_SIZE];

  if (res->rejected != 0U)
  {
    (void)snprintf(tx, sizeof(tx), "[%" PRIu32 " ms] REJECTED src=%s (state=LOCKED, send UNLOCK or hold B1 1s)\r\n",
                   now_ms, src);
    uart_cmd_send_str(tx);
  }
  else if (res->changed != 0U)
  {
    (void)snprintf(tx, sizeof(tx), "[%" PRIu32 " ms] EVT %s -> %s (src=%s, trans=%" PRIu32 ")\r\n",
                   now_ms, fsm_state_name(res->prev_state), fsm_state_name(res->next_state),
                   src, g_fsm_transitions);
    uart_cmd_send_str(tx);
  }
}

static void send_status(uint32_t now_ms)
{
  char tx[TX_BUF_SIZE];
  (void)snprintf(
    tx, sizeof(tx),
    "STAT t=%" PRIu32 "ms mode=%s led=%u btn(s=%" PRIu32 ",l=%" PRIu32 ",bnc=%" PRIu32 ")"
    " trans=%" PRIu32 " rej=%" PRIu32 " uart(rx=%" PRIu32 ",err=%" PRIu32 ",rec=%" PRIu32 ") rep=%" PRIu32 "\r\n",
    now_ms, fsm_state_name(fsm_get_state()), (unsigned)fsm_get_led_on(),
    g_btn_short_count, g_btn_long_count, g_btn_bounce_rejects,
    g_fsm_transitions, g_fsm_locked_rejects,
    g_uart_rx_bytes, g_uart_err_count, g_uart_rec_count, g_telemetry_enabled);
  uart_cmd_send_str(tx);
}

static void handle_uart_cmd(const uart_cmd_msg_t *msg, uint32_t now_ms)
{
  char         tx[TX_BUF_SIZE];
  fsm_result_t res;

  switch (msg->kind)
  {
    case UART_CMD_HELP:
      uart_cmd_send_str("CMD: HELP | STATUS | NEXT | MODE OFF|SLOW|FAST|HEARTBEAT | LOCK | UNLOCK | REPORT ON|OFF\r\n");
      break;
    case UART_CMD_STATUS:
      send_status(now_ms);
      break;
    case UART_CMD_NEXT:
      res = fsm_dispatch(FSM_EVT_CMD_NEXT, FSM_OFF, now_ms);
      report_transition(&res, "UART_NEXT", now_ms);
      break;
    case UART_CMD_SET_MODE:
      res = fsm_dispatch(FSM_EVT_CMD_SET_MODE, msg->mode_arg, now_ms);
      report_transition(&res, "UART_MODE", now_ms);
      if ((res.changed == 0U) && (res.rejected == 0U))
      {
        (void)snprintf(tx, sizeof(tx), "OK already in %s\r\n", fsm_state_name(fsm_get_state()));
        uart_cmd_send_str(tx);
      }
      break;
    case UART_CMD_LOCK:
      res = fsm_dispatch(FSM_EVT_CMD_LOCK, FSM_LOCKED, now_ms);
      report_transition(&res, "UART_LOCK", now_ms);
      if ((res.changed == 0U) && (res.rejected == 0U))
      {
        uart_cmd_send_str("OK already in LOCKED\r\n");
      }
      break;
    case UART_CMD_UNLOCK:
      res = fsm_dispatch(FSM_EVT_CMD_UNLOCK, FSM_OFF, now_ms);
      report_transition(&res, "UART_UNLOCK", now_ms);
      if ((res.changed == 0U) && (res.rejected == 0U))
      {
        (void)snprintf(tx, sizeof(tx), "OK already unlocked (state=%s)\r\n", fsm_state_name(fsm_get_state()));
        uart_cmd_send_str(tx);
      }
      break;
    case UART_CMD_REPORT_ON:
      g_telemetry_enabled = 1U;
      s_last_report_ms    = now_ms;
      uart_cmd_send_str("OK REPORT=ON (2000 ms)\r\n");
      break;
    case UART_CMD_REPORT_OFF:
      g_telemetry_enabled = 0U;
      uart_cmd_send_str("OK REPORT=OFF\r\n");
      break;
    case UART_CMD_OVERFLOW:
      uart_cmd_send_str("ERR LINE TOO LONG (max 63 chars)\r\n");
      break;
    case UART_CMD_UNKNOWN:
    default:
      (void)snprintf(tx, sizeof(tx), "ERR UNKNOWN: %s (type HELP)\r\n", msg->raw_line);
      uart_cmd_send_str(tx);
      break;
  }
}

int main(void)
{
  char     banner[TX_BUF_SIZE];
  uint32_t now_ms;

  if (mx_system_init() != SYSTEM_OK)
  {
    while (1)
    {
      __NOP();
    }
  }

  /* Run all 3 deterministic startup self-tests before enabling live I/O */
  if (btn_run_selftest() != 0U)     { g_selftest_mask |= (1UL << 0); }
  if (uart_cmd_rb_selftest() != 0U) { g_selftest_mask |= (1UL << 1); }
  if (fsm_run_selftest() != 0U)     { g_selftest_mask |= (1UL << 2); }
  if (g_selftest_mask != 0x07U)
  {
    error_loop();
  }

  now_ms = HAL_GetTick();
  if ((btn_init(now_ms) != 0) || (uart_cmd_init() != 0))
  {
    error_loop();
  }

  fsm_init(now_ms);
  s_last_report_ms = now_ms;

  (void)snprintf(banner, sizeof(banner),
                 "\r\n[G5 #07] Project 1 Dual-Control FSM Ready (selftest=0x%02" PRIX32 ", mode=%s, type HELP)\r\n",
                 g_selftest_mask, fsm_state_name(fsm_get_state()));
  uart_cmd_send_str(banner);

  while (1)
  {
    btn_event_t    bevt;
    uart_cmd_msg_t msg;

    now_ms = HAL_GetTick();

    /* 1. Poll 10 ms software-debounced button events */
    bevt = btn_step(now_ms);
    if (bevt == BTN_EVT_SHORT_PRESS)
    {
      fsm_result_t res = fsm_dispatch(FSM_EVT_BTN_SHORT, FSM_OFF, now_ms);
      report_transition(&res, "BTN_SHORT", now_ms);
    }
    else if (bevt == BTN_EVT_LONG_PRESS)
    {
      fsm_result_t res = fsm_dispatch(FSM_EVT_BTN_LONG, FSM_OFF, now_ms);
      report_transition(&res, "BTN_LONG", now_ms);
    }

    /* 2. Poll non-blocking UART IDLE+DMA commands */
    while (uart_cmd_poll(&msg) != 0U)
    {
      handle_uart_cmd(&msg, now_ms);
    }

    /* 3. Step non-blocking LED pattern */
    fsm_led_step(now_ms);

    /* 4. Optional non-blocking 2 s telemetry heartbeat */
    if ((g_telemetry_enabled != 0U) &&
        ((uint32_t)(now_ms - s_last_report_ms) >= TELEMETRY_PERIOD_MS))
    {
      s_last_report_ms += TELEMETRY_PERIOD_MS;
      g_telemetry_tx_count++;
      send_status(now_ms);
    }

    /* 5. Sleep until next SysTick / UART / DMA interrupt */
    if (uart_cmd_is_idle() != 0U)
    {
      __WFI();
    }
  }
}

void HardFault_Handler(void)
{
  led_off(MX_STATUS_LED);
  while (1)
  {
  }
}
