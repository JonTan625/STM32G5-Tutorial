/**
  ******************************************************************************
  * file           : example.c
  * brief          : G5-08 Timer core demo:
  *                  1) TIM6 1 kHz hardware timebase (280 MHz / 280 / 1000)
  *                  2) TIM8 20 kHz complementary PWM on PC6 (D7) & PA10 (D5)
  *                  3) Shadow preload (ARPE + OC1PE) + 543 ns deadtime (DTG=140)
  *                  4) Non-blocking 500 ms duty sweep & zero-instrument checks.
  ******************************************************************************
  */

#include "example.h"
#include "stm32g5xx_ll_tim.h"

#define TIM_CLK_HZ           280000000UL /* APB1/APB2 prescaler = /2 -> timer clk = 2 * 140 MHz */
#define TIM6_PSC_1MHZ        279U        /* 280 MHz / (279 + 1) = 1 MHz */
#define TIM6_ARR_1KHZ        999U        /* 1 MHz / (999 + 1) = 1 kHz (1.000 ms) */
#define TIM8_PSC_20KHZ       0U          /* 280 MHz / (0 + 1) = 280 MHz */
#define TIM8_ARR_20KHZ       13999U      /* 280 MHz / (13999 + 1) = 20.000 kHz (50 us) */
#define TIM8_DTG_543NS       140U        /* 0x8C: (64 + 12) * 2 / 280 MHz = 542.9 ns */
#define DUTY_SWEEP_PERIOD_MS 500U

/* 5 preset duties on ARR=13999 (period=14000 ticks): 10%, 25%, 50%, 75%, 90% */
static const uint32_t s_duty_ccr_table[5] = {1400U, 3500U, 7000U, 10500U, 12600U};
static const uint32_t s_duty_pct_table[5] = {10U, 25U, 50U, 75U, 90U};

static hal_tim_handle_t *s_tim8 = NULL;
static hal_tim_handle_t  s_tim6;
static uint32_t          s_last_sweep_ms = 0U;
static uint32_t          s_duty_idx      = 2U; /* Start at 50% */

/* Observable snapshots for debugger Watch (zero-equipment verification) */
volatile uint32_t g_tim6_ticks_ms      = 0U;
volatile int32_t  g_systick_tim6_diff  = 0;
volatile uint32_t g_tim6_psc_snapshot  = 0U;
volatile uint32_t g_tim6_arr_snapshot  = 0U;
volatile uint32_t g_tim8_psc_snapshot  = 0U;
volatile uint32_t g_tim8_arr_snapshot  = 0U;
volatile uint32_t g_tim8_ccr1_snapshot = 0U;
volatile uint32_t g_tim8_duty_pct      = 50U;
volatile uint32_t g_tim8_cr1_snapshot  = 0U;
volatile uint32_t g_tim8_ccmr1_snapshot = 0U;
volatile uint32_t g_tim8_ccer_snapshot = 0U;
volatile uint32_t g_tim8_bdtr_snapshot = 0U;
volatile uint32_t g_tim8_deadtime_ns   = 0U;
volatile uint32_t g_tim_hw_check_mask  = 0U; /* bit0=ARPE, bit1=OC1PE, bit2=MOE, bit3=CH1+CH1N -> 0x0F */
volatile uint32_t g_dtg_selftest_ok    = 0U;
volatile uint32_t g_sweep_steps        = 0U;

/**
 * @brief Compute deadtime in nanoseconds from RM0514 §41.6.20 4-range DTG[7:0] encoding.
 */
static uint32_t tim_calc_dtg_ns(uint8_t dtg, uint32_t f_dts_hz)
{
  uint64_t ticks;

  if ((dtg & 0x80U) == 0U)
  {
    /* Range 1 (0xx): DT = DTG[7:0] * t_DTS */
    ticks = (uint64_t)dtg;
  }
  else if ((dtg & 0x40U) == 0U)
  {
    /* Range 2 (10x): DT = (64 + DTG[5:0]) * 2 * t_DTS */
    ticks = (uint64_t)(64U + (dtg & 0x3FU)) * 2ULL;
  }
  else if ((dtg & 0x20U) == 0U)
  {
    /* Range 3 (110): DT = (32 + DTG[4:0]) * 8 * t_DTS */
    ticks = (uint64_t)(32U + (dtg & 0x1FU)) * 8ULL;
  }
  else
  {
    /* Range 4 (111): DT = (32 + DTG[4:0]) * 16 * t_DTS */
    ticks = (uint64_t)(32U + (dtg & 0x1FU)) * 16ULL;
  }

  /* Rounded nanoseconds: (ticks * 1e9 + f_dts/2) / f_dts */
  return (uint32_t)((ticks * 1000000000ULL + (uint64_t)(f_dts_hz / 2U)) / (uint64_t)f_dts_hz);
}

static uint32_t dtg_run_selftest(void)
{
  /* Check all 4 RM0514 DTG piecewise ranges at 280 MHz and 140 MHz */
  uint32_t r1 = tim_calc_dtg_ns(100U, 280000000UL); /* 100 / 280 MHz = 357 ns */
  uint32_t r2 = tim_calc_dtg_ns(140U, 280000000UL); /* 152 / 280 MHz = 543 ns */
  uint32_t r3 = tim_calc_dtg_ns(200U, 280000000UL); /* 320 / 280 MHz = 1143 ns */
  uint32_t r4 = tim_calc_dtg_ns(224U, 140000000UL); /* Official example: 512 / 140 MHz = 3657 ns */

  return ((r1 == 357U) && (r2 == 543U) && (r3 == 1143U) && (r4 == 3657U)) ? 1U : 0U;
}

static hal_status_t tim6_timebase_init(void)
{
  hal_tim_config_t cfg = {0};

  if (HAL_TIM_Init(&s_tim6, HAL_TIM6) != HAL_OK)
  {
    return HAL_ERROR;
  }

  HAL_RCC_TIM6_EnableClock();

  cfg.clock_sel.clock_source = HAL_TIM_CLK_INTERNAL;
  cfg.prescaler              = TIM6_PSC_1MHZ;
  cfg.counter_mode           = HAL_TIM_COUNTER_UP;
  cfg.period                 = TIM6_ARR_1KHZ;
  cfg.repetition_counter     = 0U;

  if (HAL_TIM_SetConfig(&s_tim6, &cfg) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (HAL_TIM_EnableAutoReloadPreload(&s_tim6) != HAL_OK)
  {
    return HAL_ERROR;
  }

  HAL_CORTEX_NVIC_SetPriority(TIM6_IRQn, HAL_CORTEX_NVIC_PREEMP_PRIORITY_5, HAL_CORTEX_NVIC_SUB_PRIORITY_0);
  HAL_CORTEX_NVIC_EnableIRQ(TIM6_IRQn);

  return HAL_TIM_Start_IT(&s_tim6);
}

app_status_t app_init(void)
{
  g_dtg_selftest_ok = dtg_run_selftest();
  if (g_dtg_selftest_ok == 0U)
  {
    return EXEC_STATUS_ERROR;
  }

  /* 1. Start TIM6 1 kHz hardware timebase */
  if (tim6_timebase_init() != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  /* 2. Init TIM8 + PC6 (TIM8_CH1 / D7) + PA10 (TIM8_CH1N / D5) via generated layer */
  s_tim8 = mx_example_tim_init();
  if (s_tim8 == NULL)
  {
    return EXEC_STATUS_ERROR;
  }

  /* 3. Reconfigure TIM8 to 20.000 kHz with BOTH ARPE and OC1PE enabled and 543 ns deadtime */
  if ((HAL_TIM_SetPrescaler(s_tim8, TIM8_PSC_20KHZ) != HAL_OK) ||
      (HAL_TIM_SetPeriod(s_tim8, TIM8_ARR_20KHZ) != HAL_OK) ||
      (HAL_TIM_SetDTSPrescaler(s_tim8, HAL_TIM_DTS_DIV1) != HAL_OK) ||
      (HAL_TIM_EnableAutoReloadPreload(s_tim8) != HAL_OK) ||
      (HAL_TIM_OC_EnableComparePreload(s_tim8, HAL_TIM_OC_COMPARE_UNIT_1) != HAL_OK) ||
      (HAL_TIM_SetDeadtime(s_tim8, TIM8_DTG_543NS, TIM8_DTG_543NS) != HAL_OK) ||
      (HAL_TIM_OC_SetCompareUnitPulse(s_tim8, HAL_TIM_OC_COMPARE_UNIT_1, s_duty_ccr_table[s_duty_idx]) != HAL_OK))
  {
    return EXEC_STATUS_ERROR;
  }

  /* Force UG update event so preloaded PSC/ARR/CCR1 load into shadow registers cleanly before start */
  LL_TIM_GenerateEvent_UPDATE(TIM8);

  if ((HAL_TIM_OC_StartChannel(s_tim8, MX_PWM_CHANNEL_CHy) != HAL_OK) ||
      (HAL_TIM_OC_StartChannel(s_tim8, MX_PWM_CHANNEL_CHyN) != HAL_OK) ||
      (HAL_TIM_Start(s_tim8) != HAL_OK))
  {
    return EXEC_STATUS_ERROR;
  }

  /* 4. Snapshot hardware registers & verify 4 critical invariants */
  g_tim6_psc_snapshot   = TIM6->PSC;
  g_tim6_arr_snapshot   = TIM6->ARR;
  g_tim8_psc_snapshot   = TIM8->PSC;
  g_tim8_arr_snapshot   = TIM8->ARR;
  g_tim8_ccr1_snapshot  = TIM8->CCR1;
  g_tim8_duty_pct       = s_duty_pct_table[s_duty_idx];
  g_tim8_cr1_snapshot   = TIM8->CR1;
  g_tim8_ccmr1_snapshot = TIM8->CCMR1;
  g_tim8_ccer_snapshot  = TIM8->CCER;
  g_tim8_bdtr_snapshot  = TIM8->BDTR;
  g_tim8_deadtime_ns    = tim_calc_dtg_ns((uint8_t)(TIM8->BDTR & TIM_BDTR_DTG_Msk), TIM_CLK_HZ);

  g_tim_hw_check_mask = 0U;
  if ((g_tim8_cr1_snapshot & TIM_CR1_ARPE_Msk) != 0U)                                { g_tim_hw_check_mask |= (1UL << 0); }
  if ((g_tim8_ccmr1_snapshot & TIM_CCMR1_OC1PE_Msk) != 0U)                           { g_tim_hw_check_mask |= (1UL << 1); }
  if ((g_tim8_bdtr_snapshot & TIM_BDTR_MOE_Msk) != 0U)                               { g_tim_hw_check_mask |= (1UL << 2); }
  if ((g_tim8_ccer_snapshot & (TIM_CCER_CC1E_Msk | TIM_CCER_CC1NE_Msk)) ==
      (TIM_CCER_CC1E_Msk | TIM_CCER_CC1NE_Msk))                                      { g_tim_hw_check_mask |= (1UL << 3); }

  s_last_sweep_ms = g_tim6_ticks_ms;
  return (g_tim_hw_check_mask == 0x0FU) ? EXEC_STATUS_INIT_OK : EXEC_STATUS_ERROR;
}

app_status_t app_process(void)
{
  uint32_t now_ms = g_tim6_ticks_ms;

  if ((uint32_t)(now_ms - s_last_sweep_ms) >= DUTY_SWEEP_PERIOD_MS)
  {
    s_last_sweep_ms += DUTY_SWEEP_PERIOD_MS;
    s_duty_idx       = (s_duty_idx + 1U) % 5U;

    /* Shadow preload (OC1PE=1) guarantees glitch-free CCR1 update at next UEV */
    if (HAL_TIM_OC_SetCompareUnitPulse(s_tim8, HAL_TIM_OC_COMPARE_UNIT_1, s_duty_ccr_table[s_duty_idx]) != HAL_OK)
    {
      return EXEC_STATUS_ERROR;
    }

    HAL_GPIO_TogglePin(MX_STATUS_LED_GPIO_PORT, MX_STATUS_LED_PIN);
    g_tim8_ccr1_snapshot = TIM8->CCR1;
    g_tim8_duty_pct      = s_duty_pct_table[s_duty_idx];
    g_systick_tim6_diff  = (int32_t)(HAL_GetTick() - g_tim6_ticks_ms);
    g_sweep_steps++;
  }

  __WFI();
  return EXEC_STATUS_OK;
}

app_status_t app_deinit(void)
{
  HAL_CORTEX_NVIC_DisableIRQ(TIM6_IRQn);
  (void)HAL_TIM_Stop_IT(&s_tim6);
  (void)HAL_TIM_DeInit(&s_tim6);
  HAL_RCC_TIM6_DisableClock();
  mx_example_tim_deinit();
  return EXEC_STATUS_OK;
}

/**
 * @brief Strong symbol overriding weak TIM6_IRQHandler in startup_stm32g564xx.c.
 */
void TIM6_IRQHandler(void)
{
  if (LL_TIM_IsActiveFlag_UPDATE(TIM6) != 0U)
  {
    LL_TIM_ClearFlag_UPDATE(TIM6);
    g_tim6_ticks_ms++;
  }
}
