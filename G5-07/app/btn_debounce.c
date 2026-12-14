#include "btn_debounce.h"
#include "stm32_hal.h"

#include <string.h>

#define BTN_SAMPLE_PERIOD_MS 10U
#define BTN_DEBOUNCE_MS      30U
#define BTN_LONG_PRESS_MS    1000U

static btn_ctx_t s_btn;

volatile uint32_t g_btn_bounce_rejects = 0U;
volatile uint32_t g_btn_short_count    = 0U;
volatile uint32_t g_btn_long_count     = 0U;

static void btn_ctx_reset(btn_ctx_t *ctx, uint32_t now_ms)
{
  memset(ctx, 0, sizeof(*ctx));
  ctx->debounce_start_ms = now_ms;
  ctx->last_sample_ms    = now_ms;
}

int btn_init(uint32_t now_ms)
{
  hal_gpio_config_t cfg;

  /* B1 on NUCLEO-G564RE is PC13 (active HIGH, no HW RC capacitor, never set as output) */
  HAL_RCC_GPIOC_EnableClock();
  cfg.mode        = HAL_GPIO_MODE_INPUT;
  cfg.pull        = HAL_GPIO_PULL_DOWN;
  cfg.speed       = HAL_GPIO_SPEED_FREQ_LOW;
  cfg.output_type = HAL_GPIO_OUTPUT_PUSHPULL;
  cfg.alternate   = HAL_GPIO_AF_0;
  cfg.init_state  = HAL_GPIO_PIN_RESET;

  if (HAL_GPIO_Init(HAL_GPIOC, HAL_GPIO_PIN_13, &cfg) != HAL_OK)
  {
    return -1;
  }

  btn_ctx_reset(&s_btn, now_ms);
  return 0;
}

btn_event_t btn_feed_sample(btn_ctx_t *ctx, uint8_t raw_high, uint32_t now_ms)
{
  btn_event_t evt = BTN_EVT_NONE;
  uint8_t     lvl = (raw_high != 0U) ? 1U : 0U;

  if (lvl != ctx->last_raw)
  {
    /* Transition back to current stable level before debounce window expires = chatter */
    if ((lvl == ctx->stable_high) && (ctx->last_raw != ctx->stable_high))
    {
      ctx->bounce_rejects++;
    }
    ctx->last_raw          = lvl;
    ctx->debounce_start_ms = now_ms;
    ctx->raw_edges++;
  }
  else if ((lvl != ctx->stable_high) &&
           ((uint32_t)(now_ms - ctx->debounce_start_ms) >= BTN_DEBOUNCE_MS))
  {
    ctx->stable_high = lvl;
    if (lvl != 0U)
    {
      ctx->press_start_ms = now_ms;
      ctx->long_fired     = 0U;
    }
    else if (ctx->long_fired == 0U)
    {
      ctx->short_count++;
      evt = BTN_EVT_SHORT_PRESS;
    }
  }

  if ((ctx->stable_high != 0U) && (ctx->long_fired == 0U) &&
      ((uint32_t)(now_ms - ctx->press_start_ms) >= BTN_LONG_PRESS_MS))
  {
    ctx->long_fired = 1U;
    ctx->long_count++;
    evt = BTN_EVT_LONG_PRESS;
  }

  return evt;
}

btn_event_t btn_step(uint32_t now_ms)
{
  if ((uint32_t)(now_ms - s_btn.last_sample_ms) < BTN_SAMPLE_PERIOD_MS)
  {
    return BTN_EVT_NONE;
  }

  s_btn.last_sample_ms = now_ms;
  uint8_t     raw_high = (HAL_GPIO_ReadPin(HAL_GPIOC, HAL_GPIO_PIN_13) == HAL_GPIO_PIN_SET) ? 1U : 0U;
  btn_event_t evt      = btn_feed_sample(&s_btn, raw_high, now_ms);

  g_btn_bounce_rejects = s_btn.bounce_rejects;
  g_btn_short_count    = s_btn.short_count;
  g_btn_long_count     = s_btn.long_count;
  return evt;
}

uint32_t btn_run_selftest(void)
{
  btn_ctx_t   sim;
  uint32_t    t   = 0U;
  btn_event_t evt = BTN_EVT_NONE;
  uint32_t    short_hits = 0U;
  uint32_t    long_hits  = 0U;

  btn_ctx_reset(&sim, 0U);

  /* Case 1: 10 ms glitch (high at t=10, back to 0 at t=20) must be rejected as bounce */
  if (btn_feed_sample(&sim, 1U, 10U) != BTN_EVT_NONE) { return 0U; }
  if (btn_feed_sample(&sim, 0U, 20U) != BTN_EVT_NONE) { return 0U; }
  if (sim.bounce_rejects != 1U) { return 0U; }

  /* Case 2: 60 ms stable press (t=100..150 high, t=160..200 low) -> 1 short press on release */
  for (t = 100U; t <= 150U; t += 10U)
  {
    evt = btn_feed_sample(&sim, 1U, t);
    if (evt != BTN_EVT_NONE) { return 0U; }
  }
  for (t = 160U; t <= 200U; t += 10U)
  {
    evt = btn_feed_sample(&sim, 0U, t);
    if (evt == BTN_EVT_SHORT_PRESS) { short_hits++; }
    else if (evt != BTN_EVT_NONE) { return 0U; }
  }
  if ((short_hits != 1U) || (sim.short_count != 1U)) { return 0U; }

  /* Case 3: 1100 ms hold (t=300..1450 high, then release) -> 1 long press while held, 0 extra short */
  for (t = 300U; t <= 1450U; t += 10U)
  {
    evt = btn_feed_sample(&sim, 1U, t);
    if (evt == BTN_EVT_LONG_PRESS) { long_hits++; }
    else if (evt != BTN_EVT_NONE) { return 0U; }
  }
  for (t = 1460U; t <= 1520U; t += 10U)
  {
    evt = btn_feed_sample(&sim, 0U, t);
    if (evt != BTN_EVT_NONE) { return 0U; }
  }

  return ((long_hits == 1U) && (sim.long_count == 1U) && (sim.short_count == 1U)) ? 1U : 0U;
}
