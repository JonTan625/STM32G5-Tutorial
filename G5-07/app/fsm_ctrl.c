#include "fsm_ctrl.h"
#include "mx_led.h"

#include <string.h>

#define SLOW_HALF_PERIOD_MS 500U
#define FAST_HALF_PERIOD_MS 100U

/* Heartbeat double-pulse timings: 80 ms ON, 120 ms OFF, 80 ms ON, 720 ms OFF */
static const uint32_t s_hb_durations[4] = {80U, 120U, 80U, 720U};
static const uint8_t  s_hb_levels[4]    = {1U, 0U, 1U, 0U};

static fsm_ctx_t s_fsm;

volatile uint32_t g_fsm_state          = 0U;
volatile uint32_t g_fsm_transitions    = 0U;
volatile uint32_t g_fsm_locked_rejects = 0U;
volatile uint32_t g_fsm_led_on         = 0U;

const char *fsm_state_name(fsm_state_t st)
{
  switch (st)
  {
    case FSM_OFF:       return "OFF";
    case FSM_SLOW:      return "SLOW";
    case FSM_FAST:      return "FAST";
    case FSM_HEARTBEAT: return "HEARTBEAT";
    case FSM_LOCKED:    return "LOCKED";
    default:            return "UNKNOWN";
  }
}

static void apply_led_hw(uint8_t on)
{
  if (on != 0U)
  {
    led_on(MX_STATUS_LED);
  }
  else
  {
    led_off(MX_STATUS_LED);
  }
  g_fsm_led_on = on;
}

static void enter_state_ctx(fsm_ctx_t *ctx, fsm_state_t st, uint32_t now_ms, uint8_t touch_hw)
{
  ctx->state       = st;
  ctx->last_led_ms = now_ms;
  ctx->hb_phase    = 0U;

  switch (st)
  {
    case FSM_OFF:
      ctx->led_on = 0U;
      break;
    case FSM_SLOW:
    case FSM_FAST:
    case FSM_HEARTBEAT:
    case FSM_LOCKED:
      ctx->led_on = 1U;
      break;
    default:
      ctx->led_on = 0U;
      break;
  }

  if (touch_hw != 0U)
  {
    apply_led_hw(ctx->led_on);
  }
}

static fsm_state_t next_cycle_state(fsm_state_t cur)
{
  switch (cur)
  {
    case FSM_OFF:       return FSM_SLOW;
    case FSM_SLOW:      return FSM_FAST;
    case FSM_FAST:      return FSM_HEARTBEAT;
    case FSM_HEARTBEAT: return FSM_OFF;
    default:            return cur;
  }
}

void fsm_init(uint32_t now_ms)
{
  memset(&s_fsm, 0, sizeof(s_fsm));
  enter_state_ctx(&s_fsm, FSM_OFF, now_ms, 1U);
  g_fsm_state          = (uint32_t)s_fsm.state;
  g_fsm_transitions    = 0U;
  g_fsm_locked_rejects = 0U;
}

fsm_result_t fsm_dispatch_ctx(fsm_ctx_t *ctx, fsm_event_t evt, fsm_state_t target, uint32_t now_ms)
{
  fsm_result_t res;
  res.prev_state = ctx->state;
  res.next_state = ctx->state;
  res.changed    = 0U;
  res.rejected   = 0U;

  if (ctx->state == FSM_LOCKED)
  {
    if ((evt == FSM_EVT_BTN_LONG) || (evt == FSM_EVT_CMD_UNLOCK))
    {
      res.next_state = FSM_OFF;
    }
    else if (evt == FSM_EVT_CMD_LOCK)
    {
      /* Already locked: idempotent no-op, not a rejected command */
      return res;
    }
    else if (evt != FSM_EVT_NONE)
    {
      ctx->locked_reject_count++;
      res.rejected = 1U;
      return res;
    }
  }
  else
  {
    switch (evt)
    {
      case FSM_EVT_BTN_SHORT:
      case FSM_EVT_CMD_NEXT:
        res.next_state = next_cycle_state(ctx->state);
        break;
      case FSM_EVT_BTN_LONG:
        res.next_state = (ctx->state == FSM_OFF) ? FSM_LOCKED : FSM_OFF;
        break;
      case FSM_EVT_CMD_SET_MODE:
        if (target != FSM_LOCKED)
        {
          res.next_state = target;
        }
        break;
      case FSM_EVT_CMD_LOCK:
        res.next_state = FSM_LOCKED;
        break;
      case FSM_EVT_CMD_UNLOCK:
      case FSM_EVT_NONE:
      default:
        break;
    }
  }

  if (res.next_state != ctx->state)
  {
    ctx->transition_count++;
    res.changed = 1U;
    enter_state_ctx(ctx, res.next_state, now_ms, (ctx == &s_fsm) ? 1U : 0U);
  }

  return res;
}

fsm_result_t fsm_dispatch(fsm_event_t evt, fsm_state_t target, uint32_t now_ms)
{
  fsm_result_t res     = fsm_dispatch_ctx(&s_fsm, evt, target, now_ms);
  g_fsm_state          = (uint32_t)s_fsm.state;
  g_fsm_transitions    = s_fsm.transition_count;
  g_fsm_locked_rejects = s_fsm.locked_reject_count;
  return res;
}

void fsm_led_step(uint32_t now_ms)
{
  uint32_t elapsed = (uint32_t)(now_ms - s_fsm.last_led_ms);

  switch (s_fsm.state)
  {
    case FSM_SLOW:
      if (elapsed >= SLOW_HALF_PERIOD_MS)
      {
        s_fsm.last_led_ms += SLOW_HALF_PERIOD_MS;
        s_fsm.led_on       = (s_fsm.led_on == 0U) ? 1U : 0U;
        apply_led_hw(s_fsm.led_on);
      }
      break;

    case FSM_FAST:
      if (elapsed >= FAST_HALF_PERIOD_MS)
      {
        s_fsm.last_led_ms += FAST_HALF_PERIOD_MS;
        s_fsm.led_on       = (s_fsm.led_on == 0U) ? 1U : 0U;
        apply_led_hw(s_fsm.led_on);
      }
      break;

    case FSM_HEARTBEAT:
      if (elapsed >= s_hb_durations[s_fsm.hb_phase])
      {
        s_fsm.last_led_ms += s_hb_durations[s_fsm.hb_phase];
        s_fsm.hb_phase     = (uint8_t)((s_fsm.hb_phase + 1U) & 0x03U);
        s_fsm.led_on       = s_hb_levels[s_fsm.hb_phase];
        apply_led_hw(s_fsm.led_on);
      }
      break;

    case FSM_OFF:
    case FSM_LOCKED:
    default:
      break;
  }
}

fsm_state_t fsm_get_state(void)
{
  return s_fsm.state;
}

uint8_t fsm_get_led_on(void)
{
  return s_fsm.led_on;
}

uint32_t fsm_run_selftest(void)
{
  fsm_ctx_t    sim;
  fsm_result_t r;

  memset(&sim, 0, sizeof(sim));
  enter_state_ctx(&sim, FSM_OFF, 0U, 0U);

  /* Cycle: OFF -> SLOW -> FAST -> HEARTBEAT -> OFF */
  r = fsm_dispatch_ctx(&sim, FSM_EVT_BTN_SHORT, FSM_OFF, 10U);
  if ((r.changed == 0U) || (sim.state != FSM_SLOW)) { return 0U; }
  r = fsm_dispatch_ctx(&sim, FSM_EVT_BTN_SHORT, FSM_OFF, 20U);
  if ((r.changed == 0U) || (sim.state != FSM_FAST)) { return 0U; }
  r = fsm_dispatch_ctx(&sim, FSM_EVT_BTN_SHORT, FSM_OFF, 30U);
  if ((r.changed == 0U) || (sim.state != FSM_HEARTBEAT)) { return 0U; }
  r = fsm_dispatch_ctx(&sim, FSM_EVT_BTN_SHORT, FSM_OFF, 40U);
  if ((r.changed == 0U) || (sim.state != FSM_OFF)) { return 0U; }

  /* Emergency stop: FAST + BTN_LONG -> OFF */
  (void)fsm_dispatch_ctx(&sim, FSM_EVT_CMD_SET_MODE, FSM_FAST, 50U);
  if (sim.state != FSM_FAST) { return 0U; }
  r = fsm_dispatch_ctx(&sim, FSM_EVT_BTN_LONG, FSM_OFF, 60U);
  if ((r.changed == 0U) || (sim.state != FSM_OFF)) { return 0U; }

  /* Lock from OFF + reject BTN_SHORT + reject CMD_SET_MODE + unlock via BTN_LONG */
  r = fsm_dispatch_ctx(&sim, FSM_EVT_BTN_LONG, FSM_OFF, 70U);
  if ((r.changed == 0U) || (sim.state != FSM_LOCKED)) { return 0U; }
  r = fsm_dispatch_ctx(&sim, FSM_EVT_BTN_SHORT, FSM_OFF, 80U);
  if ((r.rejected == 0U) || (sim.state != FSM_LOCKED)) { return 0U; }
  r = fsm_dispatch_ctx(&sim, FSM_EVT_CMD_SET_MODE, FSM_SLOW, 90U);
  if ((r.rejected == 0U) || (sim.state != FSM_LOCKED)) { return 0U; }
  r = fsm_dispatch_ctx(&sim, FSM_EVT_BTN_LONG, FSM_OFF, 100U);
  if ((r.changed == 0U) || (sim.state != FSM_OFF)) { return 0U; }

  return (sim.locked_reject_count == 2U) ? 1U : 0U;
}
