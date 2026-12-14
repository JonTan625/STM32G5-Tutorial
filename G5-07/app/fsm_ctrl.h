#ifndef FSM_CTRL_H
#define FSM_CTRL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  FSM_OFF       = 0,
  FSM_SLOW      = 1,
  FSM_FAST      = 2,
  FSM_HEARTBEAT = 3,
  FSM_LOCKED    = 4
} fsm_state_t;

typedef enum
{
  FSM_EVT_NONE         = 0,
  FSM_EVT_BTN_SHORT    = 1,
  FSM_EVT_BTN_LONG     = 2,
  FSM_EVT_CMD_NEXT     = 3,
  FSM_EVT_CMD_SET_MODE = 4,
  FSM_EVT_CMD_LOCK     = 5,
  FSM_EVT_CMD_UNLOCK   = 6
} fsm_event_t;

typedef struct
{
  fsm_state_t state;
  uint8_t     led_on;
  uint8_t     hb_phase;
  uint32_t    last_led_ms;
  uint32_t    transition_count;
  uint32_t    locked_reject_count;
} fsm_ctx_t;

typedef struct
{
  fsm_state_t prev_state;
  fsm_state_t next_state;
  uint8_t     changed;
  uint8_t     rejected;
} fsm_result_t;

extern volatile uint32_t g_fsm_state;
extern volatile uint32_t g_fsm_transitions;
extern volatile uint32_t g_fsm_locked_rejects;
extern volatile uint32_t g_fsm_led_on;

const char  *fsm_state_name(fsm_state_t st);
void         fsm_init(uint32_t now_ms);
fsm_result_t fsm_dispatch_ctx(fsm_ctx_t *ctx, fsm_event_t evt, fsm_state_t target, uint32_t now_ms);
fsm_result_t fsm_dispatch(fsm_event_t evt, fsm_state_t target, uint32_t now_ms);
void         fsm_led_step(uint32_t now_ms);
fsm_state_t  fsm_get_state(void);
uint8_t      fsm_get_led_on(void);
uint32_t     fsm_run_selftest(void);

#ifdef __cplusplus
}
#endif

#endif /* FSM_CTRL_H */
