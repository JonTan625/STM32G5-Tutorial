#ifndef BTN_DEBOUNCE_H
#define BTN_DEBOUNCE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  BTN_EVT_NONE        = 0,
  BTN_EVT_SHORT_PRESS = 1,
  BTN_EVT_LONG_PRESS  = 2
} btn_event_t;

typedef struct
{
  uint8_t  last_raw;
  uint8_t  stable_high;
  uint8_t  long_fired;
  uint32_t debounce_start_ms;
  uint32_t press_start_ms;
  uint32_t last_sample_ms;
  uint32_t raw_edges;
  uint32_t bounce_rejects;
  uint32_t short_count;
  uint32_t long_count;
} btn_ctx_t;

extern volatile uint32_t g_btn_bounce_rejects;
extern volatile uint32_t g_btn_short_count;
extern volatile uint32_t g_btn_long_count;

int         btn_init(uint32_t now_ms);
btn_event_t btn_feed_sample(btn_ctx_t *ctx, uint8_t raw_high, uint32_t now_ms);
btn_event_t btn_step(uint32_t now_ms);
uint32_t    btn_run_selftest(void);

#ifdef __cplusplus
}
#endif

#endif /* BTN_DEBOUNCE_H */
