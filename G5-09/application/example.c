/**
  ******************************************************************************
  * @file    example.c
  * @brief   STM32G5 #09: Self-loopback PWM input capture (TIM2 PA10/D5 ->
  *          TIM8 PC6/D7), CH2 poll-only optimization, signal-loss watchdog,
  *          register invariant check, and LPTIM/TIM boundary self-test.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "example.h"
#include "stm32g5xx_ll_gpio.h"

/* Private typedef -----------------------------------------------------------*/
typedef struct
{
  uint32_t freq_hz;
  uint32_t duty_x10;   /* Duty cycle in 0.1% units (e.g. 250 = 25.0%) */
  uint32_t arr;        /* TIM2 ARR at 1 MHz counter clock             */
  uint32_t ccr1;       /* TIM2 CCR1 pulse ticks                       */
} pwm_test_profile_t;

typedef enum
{
  IC_SIG_WAIT_EDGE = 0U,
  IC_SIG_LOCKED    = 1U,
  IC_SIG_DC_LOW    = 2U,
  IC_SIG_DC_HIGH   = 3U
} ic_signal_state_t;

/* Private define ------------------------------------------------------------*/
#define TIM_CNT_CLK_TARGET_HZ      (1000000UL)
#define TIM_PSC_FOR_1MHZ           (279UL)      /* 280 MHz / (279 + 1) = 1 MHz */
#define PROFILE_SWITCH_MS          (2000UL)
#define TELEMETRY_PERIOD_MS        (500UL)
#define SIGNAL_LOSS_TIMEOUT_MS     (200UL)
#define DISCARD_AFTER_SWITCH       (2U)
#define EXPECTED_HW_CHECK_MASK     (0x0FUL)

/* Boundary self-test constants (RM0514 Rev 1 §46.4.4-46.4.5, p2441 & p2471) */
#define TIM16_MAX_TICKS            (65536UL)
#define LPTIM_LSI_HZ               (32000UL)
#define LPTIM_DUAL_EDGE_DIV        (4UL)
#define LPTIM_GLITCH_N8_DIV        (8UL)

/* Private constants ---------------------------------------------------------*/
static const pwm_test_profile_t s_profiles[] =
{
  {  1000UL, 250UL,   999UL,  250UL },  /* P0:  1.0 kHz, 25.0% */
  {  2500UL, 500UL,   399UL,  200UL },  /* P1:  2.5 kHz, 50.0% */
  { 10000UL, 750UL,    99UL,   75UL },  /* P2: 10.0 kHz, 75.0% (1% precision ceiling @ 1 MHz) */
  { 50000UL, 200UL,    19UL,    4UL },  /* P3: 50.0 kHz, 20.0% (+/-1 tick = +/-5% quantization) */
  {   100UL, 100UL,  9999UL, 1000UL }   /* P4:  100 Hz,  10.0% (safely above 15.26 Hz floor) */
};

#define PROFILE_COUNT  (sizeof(s_profiles) / sizeof(s_profiles[0]))

/* Private variables ---------------------------------------------------------*/
hal_tim_handle_t *pTim = NULL;
static hal_tim_handle_t s_htim2;

/* Live Watch & telemetry observables */
uint32_t TimerCounterClock = 0UL;
volatile uint32_t g_ic_period_ticks    = 0UL;
volatile uint32_t g_ic_high_ticks      = 0UL;
volatile uint32_t g_ic_freq_hz         = 0UL;
volatile uint32_t g_ic_duty_x10        = 0UL;
volatile uint32_t g_ic_sample_cnt      = 0UL;
volatile uint32_t g_ic_overcapture_cnt = 0UL;
volatile uint32_t g_ic_last_tick_ms    = 0UL;
volatile uint32_t g_ic_signal_state    = (uint32_t)IC_SIG_WAIT_EDGE;

volatile uint32_t g_tim8_smcr_snapshot  = 0UL;
volatile uint32_t g_tim8_ccmr1_snapshot = 0UL;
volatile uint32_t g_tim8_ccer_snapshot  = 0UL;
volatile uint32_t g_tim8_dier_snapshot  = 0UL;
volatile uint32_t g_ic_hw_check_mask    = 0UL;
volatile uint32_t g_boundary_selftest_ok = 0UL;
volatile uint32_t g_profile_idx         = 0UL;

static volatile uint8_t s_discard_captures = DISCARD_AFTER_SWITCH;
static uint32_t s_last_switch_ms = 0UL;
static uint32_t s_last_log_ms    = 0UL;
static uint8_t  s_led_state      = 0U;

/* Private function prototypes -----------------------------------------------*/
static void InputCaptureCallback(hal_tim_handle_t *hTIM, hal_tim_channel_t channel);
static hal_status_t tim2_pwm_gen_init(void);
static void tim2_apply_profile(uint32_t idx);
static uint32_t verify_hw_invariants(void);
static uint32_t run_boundary_selftest(void);
static const char *signal_state_str(uint32_t state);

app_status_t app_init(void)
{
  app_status_t return_status = EXEC_STATUS_ERROR;

  /* 1. Initialize TIM8 in PWM Input mode on PC6 (AF4, Arduino D7 / CN9-8). */
  pTim = mx_example_tim_init();
  if (pTim == NULL)
  {
    return EXEC_STATUS_ERROR;
  }

  if (HAL_TIM_RegisterInputCaptureCallback(pTim, InputCaptureCallback) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  /* Enable internal pull-down on PC6 (TIM8_CH1) so open jumper reads deterministic DC_LOW. */
  LL_GPIO_SetPinPull(GPIOC, LL_GPIO_PIN_6, LL_GPIO_PULL_DOWN);

  /*
   * CH2 (CCR2, indirect falling edge) is latched purely by hardware before CH1
   * rising edge arrives; start CH2 in poll-only mode (CC2IE = 0) to halve ISR
   * overhead vs the official example, and only interrupt on CH1 rising edge.
   */
  if (HAL_TIM_IC_StartChannel(pTim, MX_TIM_CHANNEL_Z) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  if (HAL_TIM_IC_StartChannel_IT(pTim, MX_TIM_CHANNEL_Y) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  TimerCounterClock = HAL_RCC_TIM_GetKernelClkFreq(MX_TIMX) / (MX_TIM_PRESCALER + 1UL);

  /* 2. Initialize built-in TIM2 PWM generator on PA10 (AF2, Arduino D5 / CN9-6). */
  if (tim2_pwm_gen_init() != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  /* 3. Snapshot registers and run boot invariants + boundary math self-test. */
  g_tim8_smcr_snapshot   = TIM8->SMCR;
  g_tim8_ccmr1_snapshot  = TIM8->CCMR1;
  g_tim8_ccer_snapshot   = TIM8->CCER;
  g_tim8_dier_snapshot   = TIM8->DIER;
  g_ic_hw_check_mask     = verify_hw_invariants();
  g_boundary_selftest_ok = run_boundary_selftest();

  s_last_switch_ms = HAL_GetTick();
  s_last_log_ms    = s_last_switch_ms;
  g_ic_last_tick_ms = s_last_switch_ms;

  printf("\r\n[G5-09] PWM Input Loopback Ready (wire D5/PA10 <-> D7/PC6)\r\n");
  printf("[G5-09] TIM8 f_cnt=%" PRIu32 " Hz | hw_mask=0x%02" PRIX32 " (exp 0x0F) | boundary_ok=%" PRIu32 "\r\n",
         TimerCounterClock, g_ic_hw_check_mask, g_boundary_selftest_ok);
  printf("[G5-09] SMCR=0x%08" PRIX32 " CCMR1=0x%08" PRIX32 " CCER=0x%08" PRIX32 " DIER=0x%08" PRIX32 "\r\n",
         g_tim8_smcr_snapshot, g_tim8_ccmr1_snapshot, g_tim8_ccer_snapshot, g_tim8_dier_snapshot);

  return_status = EXEC_STATUS_INIT_OK;
  return return_status;
}

app_status_t app_process(void)
{
  const uint32_t now_ms = HAL_GetTick();

  /* 1. Rotate built-in TIM2 PWM test profile every 2000 ms. */
  if ((uint32_t)(now_ms - s_last_switch_ms) >= PROFILE_SWITCH_MS)
  {
    s_last_switch_ms = now_ms;
    g_profile_idx = (g_profile_idx + 1UL) % PROFILE_COUNT;
    tim2_apply_profile(g_profile_idx);
  }

  /* 2. Signal-loss / constant-DC watchdog (atomic against TIM8_CC + SysTick). */
  {
    const uint32_t wd_primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t last_cap_ms = g_ic_last_tick_ms;
    const uint32_t wd_now_ms   = HAL_GetTick();
    if ((int32_t)(wd_now_ms - last_cap_ms) >= (int32_t)SIGNAL_LOSS_TIMEOUT_MS)
    {
      const hal_gpio_pin_state_t level = HAL_GPIO_ReadPin(HAL_GPIOC, HAL_GPIO_PIN_6);
      g_ic_freq_hz      = 0UL;
      g_ic_period_ticks = 0UL;
      g_ic_high_ticks   = 0UL;
      if (level == HAL_GPIO_PIN_SET)
      {
        g_ic_duty_x10     = 1000UL;
        g_ic_signal_state = (uint32_t)IC_SIG_DC_HIGH;
      }
      else
      {
        g_ic_duty_x10     = 0UL;
        g_ic_signal_state = (uint32_t)IC_SIG_DC_LOW;
      }
    }
    __set_PRIMASK(wd_primask);
  }

  /* 3. Throttled 500 ms telemetry output over USART2 VCP. */
  if ((uint32_t)(now_ms - s_last_log_ms) >= TELEMETRY_PERIOD_MS)
  {
    s_last_log_ms = now_ms;

    /* Atomic snapshot of volatile ISR-updated measurements. */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t period = g_ic_period_ticks;
    const uint32_t high   = g_ic_high_ticks;
    const uint32_t freq   = g_ic_freq_hz;
    const uint32_t duty   = g_ic_duty_x10;
    const uint32_t state  = g_ic_signal_state;
    const uint32_t ovr    = g_ic_overcapture_cnt;
    __set_PRIMASK(primask);

    const pwm_test_profile_t *p = &s_profiles[g_profile_idx];
    const int32_t freq_err = (int32_t)freq - (int32_t)p->freq_hz;

    printf("[G5-09] P%" PRIu32 " exp=%" PRIu32 "Hz/%" PRIu32 ".%" PRIu32 "%% | "
           "meas=%" PRIu32 "Hz/%" PRIu32 ".%" PRIu32 "%% (CCR1=%" PRIu32 ",CCR2=%" PRIu32 ") | "
           "df=%" PRId32 "Hz ovr=%" PRIu32 " st=%s\r\n",
           g_profile_idx,
           p->freq_hz, p->duty_x10 / 10UL, p->duty_x10 % 10UL,
           freq, duty / 10UL, duty % 10UL,
           period, high,
           freq_err, ovr, signal_state_str(state));

    if (state == (uint32_t)IC_SIG_LOCKED)
    {
      s_led_state ^= 1U;
      if (s_led_state != 0U)
      {
        led_on(MX_STATUS_LED);
      }
      else
      {
        led_off(MX_STATUS_LED);
      }
    }
    else
    {
      s_led_state = 0U;
      led_off(MX_STATUS_LED);
    }
  }

  __WFI();
  return EXEC_STATUS_OK;
}

app_status_t app_deinit(void)
{
  (void)HAL_TIM_OC_StopChannel(&s_htim2, HAL_TIM_CHANNEL_1);
  (void)HAL_TIM_Stop(&s_htim2);
  (void)HAL_TIM_DeInit(&s_htim2);
  HAL_RCC_TIM2_DisableClock();
  HAL_GPIO_DeInit(HAL_GPIOA, HAL_GPIO_PIN_10);

  if (HAL_TIM_IC_StopChannel_IT(pTim, MX_TIM_CHANNEL_Y) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }
  if (HAL_TIM_IC_StopChannel(pTim, MX_TIM_CHANNEL_Z) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  mx_example_tim_deinit();
  return EXEC_STATUS_OK;
}

static hal_status_t tim2_pwm_gen_init(void)
{
  /* PA10 -> TIM2_CH1 (AF2, Arduino D5 / CN9 pin 6, 2 pins away from D7/PC6). */
  HAL_RCC_GPIOA_EnableClock();

  hal_gpio_config_t gpio_cfg = {0};
  gpio_cfg.mode        = HAL_GPIO_MODE_ALTERNATE;
  gpio_cfg.output_type = HAL_GPIO_OUTPUT_PUSHPULL;
  gpio_cfg.pull        = HAL_GPIO_PULL_NO;
  gpio_cfg.speed       = HAL_GPIO_SPEED_FREQ_HIGH;
  gpio_cfg.alternate   = HAL_GPIO_AF_2;
  if (HAL_GPIO_Init(HAL_GPIOA, HAL_GPIO_PIN_10, &gpio_cfg) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (HAL_TIM_Init(&s_htim2, HAL_TIM2) != HAL_OK)
  {
    return HAL_ERROR;
  }

  HAL_RCC_TIM2_EnableClock();

  hal_tim_config_t tim_cfg = {0};
  tim_cfg.clock_sel.clock_source = HAL_TIM_CLK_INTERNAL;
  tim_cfg.prescaler              = TIM_PSC_FOR_1MHZ;
  tim_cfg.counter_mode           = HAL_TIM_COUNTER_UP;
  tim_cfg.period                 = s_profiles[0].arr;
  tim_cfg.repetition_counter     = 0U;
  if (HAL_TIM_SetConfig(&s_htim2, &tim_cfg) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (HAL_TIM_EnableAutoReloadPreload(&s_htim2) != HAL_OK)
  {
    return HAL_ERROR;
  }

  hal_tim_oc_channel_config_t oc_ch = {0};
  oc_ch.polarity = HAL_TIM_OC_HIGH;
  if (HAL_TIM_OC_SetConfigChannel(&s_htim2, HAL_TIM_CHANNEL_1, &oc_ch) != HAL_OK)
  {
    return HAL_ERROR;
  }

  hal_tim_oc_compare_unit_config_t oc_unit = {0};
  oc_unit.mode  = HAL_TIM_OC_PWM1;
  oc_unit.pulse = s_profiles[0].ccr1;
  if (HAL_TIM_OC_SetConfigCompareUnit(&s_htim2, HAL_TIM_OC_COMPARE_UNIT_1, &oc_unit) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (HAL_TIM_OC_EnableComparePreload(&s_htim2, HAL_TIM_OC_COMPARE_UNIT_1) != HAL_OK)
  {
    return HAL_ERROR;
  }

  LL_TIM_GenerateEvent_UPDATE(TIM2);
  LL_TIM_ClearFlag_UPDATE(TIM2);

  if (HAL_TIM_OC_StartChannel(&s_htim2, HAL_TIM_CHANNEL_1) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (HAL_TIM_Start(&s_htim2) != HAL_OK)
  {
    return HAL_ERROR;
  }

  return HAL_OK;
}

static void tim2_apply_profile(uint32_t idx)
{
  const pwm_test_profile_t *p = &s_profiles[idx];

  /* Shadow-preloaded ARR + CCR1 update takes effect cleanly at next UEV. */
  (void)HAL_TIM_SetPeriod(&s_htim2, p->arr);
  (void)HAL_TIM_OC_SetCompareUnitPulse(&s_htim2, HAL_TIM_OC_COMPARE_UNIT_1, p->ccr1);

  /* Discard the first two capture edges spanning the frequency transition. */
  s_discard_captures = DISCARD_AFTER_SWITCH;
}

static uint32_t verify_hw_invariants(void)
{
  uint32_t mask = 0UL;

  /* Bit 0: Both TIM8 & TIM2 prescaled to 1 MHz; TIM8 full 16-bit range. */
  if ((TIM8->PSC == TIM_PSC_FOR_1MHZ) &&
      (TIM8->ARR == 0xFFFFUL) &&
      (TIM2->PSC == TIM_PSC_FOR_1MHZ) &&
      (TimerCounterClock == TIM_CNT_CLK_TARGET_HZ))
  {
    mask |= (1UL << 0U);
  }

  /* Bit 1: TIM8 SMCR Combined Reset+Trigger (SMS=01000) triggered by TI1FP1 (TS=00101). */
  const uint32_t sms = TIM8->SMCR & TIM_SMCR_SMS_Msk;
  const uint32_t ts  = TIM8->SMCR & TIM_SMCR_TS_Msk;
  if ((sms == TIM_SMCR_SMS_3) && (ts == (TIM_SMCR_TS_2 | TIM_SMCR_TS_0)))
  {
    mask |= (1UL << 1U);
  }

  /* Bit 2: TIM8 CCMR1 CH1=Direct(01) and CH2=Indirect(10) on TI1. */
  const uint32_t cc1s = (TIM8->CCMR1 & TIM_CCMR1_CC1S_Msk) >> TIM_CCMR1_CC1S_Pos;
  const uint32_t cc2s = (TIM8->CCMR1 & TIM_CCMR1_CC2S_Msk) >> TIM_CCMR1_CC2S_Pos;
  if ((cc1s == 1UL) && (cc2s == 2UL))
  {
    mask |= (1UL << 2U);
  }

  /* Bit 3: CC1E=1, CC2E=1, CC1P=0(rising), CC2P=1(falling), CC1IE=1, CC2IE=0. */
  const uint32_t ccer = TIM8->CCER;
  const uint32_t dier = TIM8->DIER;
  if (((ccer & (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC2P | TIM_CCER_CC1P)) ==
       (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC2P)) &&
      ((dier & (TIM_DIER_CC1IE | TIM_DIER_CC2IE)) == TIM_DIER_CC1IE))
  {
    mask |= (1UL << 3U);
  }

  return mask;
}

static uint32_t run_boundary_selftest(void)
{
  /* 1. 16-bit TIM8 @ 1 MHz minimum non-overflow freq: floor(1e6 / 65536) = 15 Hz. */
  const uint32_t tim16_min_hz = TIM_CNT_CLK_TARGET_HZ / TIM16_MAX_TICKS;
  /* 2. 1% precision ceiling (CCR1 >= 100 @ 1 MHz): 10 000 Hz. */
  const uint32_t prec_1pct_max_hz = TIM_CNT_CLK_TARGET_HZ / 100UL;
  /* 3. LPTIM1 32 kHz LSI dual-edge limit (RM0514 p2441: f_ker >= 4 * f_ext): 8 000 Hz. */
  const uint32_t lptim_dual_max_hz = LPTIM_LSI_HZ / LPTIM_DUAL_EDGE_DIV;
  /* 4. LPTIM1 32 kHz LSI + CKFLT=N8 50% duty ceiling: 32000 / (2 * 8) = 2 000 Hz. */
  const uint32_t lptim_n8_max_hz = LPTIM_LSI_HZ / (2UL * LPTIM_GLITCH_N8_DIV);

  if ((tim16_min_hz == 15UL) &&
      (prec_1pct_max_hz == 10000UL) &&
      (lptim_dual_max_hz == 8000UL) &&
      (lptim_n8_max_hz == 2000UL))
  {
    return 1UL;
  }
  return 0UL;
}

static const char *signal_state_str(uint32_t state)
{
  switch (state)
  {
    case IC_SIG_LOCKED:  return "LOCKED";
    case IC_SIG_DC_LOW:  return "DC_LOW(wire_open?)";
    case IC_SIG_DC_HIGH: return "DC_HIGH(100%)";
    default:             return "WAIT_EDGE";
  }
}

static void InputCaptureCallback(hal_tim_handle_t *hTIM, hal_tim_channel_t channel)
{
  if (channel != MX_TIM_CHANNEL_Y)
  {
    return;
  }

  if (LL_TIM_IsActiveFlag_CC1OVR(TIM8) != 0UL)
  {
    LL_TIM_ClearFlag_CC1OVR(TIM8);
    g_ic_overcapture_cnt++;
  }

  const uint32_t ccr1 = HAL_TIM_IC_ReadChannelCapturedValue(hTIM, MX_TIM_CHANNEL_Y);
  const uint32_t ccr2 = HAL_TIM_IC_ReadChannelCapturedValue(hTIM, MX_TIM_CHANNEL_Z);

  if (s_discard_captures > 0U)
  {
    s_discard_captures--;
    g_ic_last_tick_ms = HAL_GetTick();
    return;
  }

  if ((ccr1 > 0UL) && (ccr2 <= ccr1))
  {
    g_ic_period_ticks = ccr1;
    g_ic_high_ticks   = ccr2;
    g_ic_freq_hz      = (TimerCounterClock + (ccr1 / 2UL)) / ccr1;
    g_ic_duty_x10     = ((ccr2 * 1000UL) + (ccr1 / 2UL)) / ccr1;
    g_ic_sample_cnt++;
    g_ic_last_tick_ms = HAL_GetTick();
    g_ic_signal_state = (uint32_t)IC_SIG_LOCKED;
  }
}
