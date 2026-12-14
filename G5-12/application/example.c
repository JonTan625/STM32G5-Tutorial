/**
  ******************************************************************************
  * file           : example.c
  * brief          : STM32G5 #12 - 20 ns COMP zero-wiring lab on NUCLEO-G564RE:
  *                  1) On-chip signal source DAC6 -> OPAMP3(Follower) -> PB1
  *                     (COMP1_INP2 / CN10-24/26), DAC1_CH1 (12-bit unbuffered
  *                     internal MODE1=011, disconnected from PA4/SB14) ->
  *                     COMP1_INM, PA6 (CN10-34, AF13) -> COMP1_OUT.
  *                  2) Boot-time TIM8_BKIN hardware overcurrent trip self-test
  *                     (COMP1_OUT -> TIM8->AF1.BKCMP1E clears MOE=0 in ~20 ns)
  *                     + DWT->CYCCNT ISR latency snapshot.
  *                  3) 4-stage cyclic sweep (4.0 s/stage) with Teleplot output:
  *                     - M0: HYST = 0 mV baseline (offset check)
  *                     - M1: HYST = 2 (20 mV typ, one-sided downward V_TH-)
  *                     - M2: HYST = 7 (HAL2 enum _70MV vs DS14920 95 mV typ!)
  *                     - M3: COMP1 + COMP2 window comparator (VREFINT ~1216 mV
  *                           to DAC1 2200 mV, bypassing HAL_COMP_WINDOW_SetConfig
  *                           CSR mask defect via clean LL_COMP calls).
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "example.h"
#include "stm32g5xx_ll_opamp.h"
#include <stdio.h>

/* Private typedef -----------------------------------------------------------*/
typedef enum
{
  STAGE_M0_HYST0 = 0U,
  STAGE_M1_HYST2_20MV = 1U,
  STAGE_M2_HYST7_95MV = 2U,
  STAGE_M3_WINDOW_1216_2200 = 3U,
  STAGE_COUNT = 4U
} comp_lab_stage_t;

typedef struct
{
  const char *name;
  uint16_t inm_dac1_mv;
  uint16_t sweep_min_mv;
  uint16_t sweep_max_mv;
  uint16_t sweep_step_mv;
  hal_comp_input_hysteresis_t hal_hyst;
  uint8_t ds_hyst_typ_mv;
  uint8_t enable_window_comp2;
} comp_stage_cfg_t;

/* Private define ------------------------------------------------------------*/
#define VDDA_MV                   3300U
#define DAC_MAX_12B               4095U
#define SWEEP_STEP_PERIOD_MS      25U     /* 160 steps/cycle * 25 ms = 4.0 s */
#define SWEEP_HALF_STEPS          80U
#define BRK_TEST_INM_MV           1650U
#define BRK_TEST_LOW_MV           800U
#define BRK_TEST_FAULT_MV         2400U
#define VREFINT_TYP_MV            1216U   /* DS14920 Table 1: 1.216 V typ */

/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
static hal_comp_handle_t *pCOMP1 = NULL;
static hal_dac_handle_t *pDAC1 = NULL;

static const comp_stage_cfg_t k_stages[STAGE_COUNT] =
{
  {
    "M0_HYST0_BASE", 1650U, 1400U, 1800U, 5U,
    HAL_COMP_INPUT_HYSTERESIS_NONE, 0U, 0U
  },
  {
    "M1_HYST2_20mV", 1650U, 1400U, 1800U, 5U,
    HAL_COMP_INPUT_HYSTERESIS_20MV, 20U, 0U
  },
  {
    "M2_HYST7_HAL70_DS95mV", 1650U, 1400U, 1800U, 5U,
    HAL_COMP_INPUT_HYSTERESIS_70MV, 95U, 0U
  },
  {
    "M3_WIN_1216_2200mV", 2200U, 900U, 2500U, 20U,
    HAL_COMP_INPUT_HYSTERESIS_10MV, 10U, 1U
  }
};

/* Debugger Live-Watch & telemetry observation variables */
volatile uint32_t g_hw_check_mask = 0U;      /* Expected 0x0F */
volatile uint8_t  g_brk_selftest_ok = 0U;    /* Expected 1 */
volatile uint32_t g_brk_irq_cycles = 0U;     /* DWT cycles to COMP1 ISR */
volatile uint8_t  g_stage_idx = 0U;
volatile uint16_t g_inp_mv = 0U;
volatile uint16_t g_inm_mv = 0U;
volatile uint8_t  g_comp1_out = 0U;
volatile uint8_t  g_comp2_out = 0U;
volatile uint8_t  g_win_within = 0U;
volatile uint16_t g_rise_trip_mv = 0U;
volatile uint16_t g_fall_trip_mv = 0U;
volatile int16_t  g_meas_hyst_mv = 0;
volatile uint32_t g_comp_irq_cnt = 0U;

/* Internal capture state */
static volatile uint8_t  s_brk_capture_armed = 0U;
static volatile uint32_t s_brk_step_start_cyc = 0U;
static volatile uint8_t  s_sweep_dir_up = 1U;
static volatile uint8_t  s_capture_enable = 0U;
static uint16_t          s_win_low_rise_mv = 0U;
static uint16_t          s_win_low_fall_mv = 0U;
static uint16_t          s_sweep_pos = 0U;
static uint32_t          s_last_step_tick = 0U;

/* Private functions prototype -----------------------------------------------*/
static void comp1_trigger_cb(hal_comp_handle_t *hcomp);
static uint16_t mv_to_dac12(uint16_t mv);
static void busy_delay_us(uint32_t us);
static hal_status_t dac1_set_mv(uint16_t mv);
static void dac6_opamp3_pb1_init(void);
static void dac6_set_mv(uint16_t mv);
static void pa6_comp1_out_init(void);
static void comp2_window_enable(uint8_t enable);
static uint32_t check_hw_invariants(void);
static void run_tim8_break_selftest(void);
static hal_status_t comp_apply_stage(uint8_t idx);

/* Private functions ---------------------------------------------------------*/
static uint16_t mv_to_dac12(uint16_t mv)
{
  if (mv >= VDDA_MV)
  {
    return DAC_MAX_12B;
  }
  return (uint16_t)((((uint32_t)mv * DAC_MAX_12B) + (VDDA_MV / 2U)) / VDDA_MV);
}

static void busy_delay_us(uint32_t us)
{
  uint32_t loops = (SystemCoreClock / 4000000UL) * us;
  if (loops == 0U)
  {
    loops = 10U;
  }
  while (loops != 0U)
  {
    __NOP();
    loops--;
  }
}

static hal_status_t dac1_set_mv(uint16_t mv)
{
  uint16_t code = mv_to_dac12(mv);
  if (HAL_DAC_SetChannelData(pDAC1, MX_DAC_CHANNEL, code) != HAL_OK)
  {
    return HAL_ERROR;
  }
  if (HAL_DAC_TrigSWConversionChannel(pDAC1, MX_DAC_CHANNEL) != HAL_OK)
  {
    return HAL_ERROR;
  }
  g_inm_mv = mv;
  return HAL_OK;
}

static void dac6_opamp3_pb1_init(void)
{
  /* 1) DAC6: 12-bit internal unbuffered 15 MSPS DAC (TIM clock avoids ES0656 Die44A_ES_10) */
  HAL_RCC_DAC6_EnableClock();
  (void)HAL_RCC_DAC6_SetKernelClkSource(HAL_RCC_DAC6_CLK_SRC_TIM);

  LL_DAC_Disable(DAC6, LL_DAC_CHANNEL_1);
  LL_DAC_SetHighFrequencyMode(DAC6, LL_DAC_HIGH_FREQ_MODE_ABOVE_160MHZ);
  LL_DAC_SetMode(DAC6, LL_DAC_CHANNEL_1, LL_DAC_MODE_NORMAL_OPERATION);
  LL_DAC_SetOutputBuffer(DAC6, LL_DAC_CHANNEL_1, LL_DAC_OUTPUT_BUFFER_DISABLE);
  LL_DAC_SetOutputConnection(DAC6, LL_DAC_CHANNEL_1, LL_DAC_OUTPUT_CONNECT_INTERNAL);
  LL_DAC_SetTriggerSource(DAC6, LL_DAC_CHANNEL_1, LL_DAC_TRIGGER_SOFTWARE);
  LL_DAC_EnableTrigger(DAC6, LL_DAC_CHANNEL_1);
  LL_DAC_Enable(DAC6, LL_DAC_CHANNEL_1);
  busy_delay_us(20U);

  /* 2) OPAMP3: High-Speed Follower driving PB1 (OPAMP3_VOUT = COMP1_INP2 = CN10-24/26) */
  HAL_RCC_OPAMP3_EnableClock();
  LL_OPAMP_Disable(OPAMP3);
  LL_OPAMP_SetSpeedMode(OPAMP3, LL_OPAMP_SPEED_MODE_HIGH);
  LL_OPAMP_SetConfigurationMode(OPAMP3, LL_OPAMP_MODE_FOLLOWER);
  LL_OPAMP_SetOutputConnection(OPAMP3, LL_OPAMP_OUTPUT_CONNECT_EXTERNAL);
  LL_OPAMP_SetInputNonInverting(OPAMP3, LL_OPAMP_INPUT_NONINVERT_DAC6_CH1);
  LL_OPAMP_Enable(OPAMP3);
  busy_delay_us(20U);
}

static void dac6_set_mv(uint16_t mv)
{
  uint16_t code = mv_to_dac12(mv);
  g_inp_mv = mv;
  __DMB();
  LL_DAC_ConvertData12RightAligned(DAC6, LL_DAC_CHANNEL_1, code);
  LL_DAC_TrigSWConversion(DAC6, LL_DAC_CHANNEL_1);
}

static void pa6_comp1_out_init(void)
{
  hal_gpio_config_t gpio_cfg = {0};

  HAL_RCC_GPIOA_EnableClock();
  gpio_cfg.mode        = HAL_GPIO_MODE_ALTERNATE;
  gpio_cfg.alternate   = HAL_GPIO_AF13_COMP1_OUT;
  gpio_cfg.output_type = HAL_GPIO_OUTPUT_PUSHPULL;
  gpio_cfg.pull        = HAL_GPIO_PULL_NO;
  gpio_cfg.speed       = HAL_GPIO_SPEED_FREQ_VERY_HIGH;
  (void)HAL_GPIO_Init(HAL_GPIOA, HAL_GPIO_PIN_6, &gpio_cfg);
}

static void comp2_window_enable(uint8_t enable)
{
  if (enable != 0U)
  {
    /*
     * Configure COMP2 directly via LL_COMP to bypass HAL_COMP_WINDOW_SetConfig()
     * CSR mask defect (stm32g5xx_hal_comp.c:993-1004 ORs LUT enum into CSR[2:0]).
     * COMP2 shares COMP1_INP (PB1) via INPSEL=11 and compares against VREFINT (~1216 mV).
     */
    HAL_RCC_COMP2_EnableClock();
    LL_COMP_Disable(COMP2);
    LL_COMP_SetCommonWindowMode(COMP12_COMMON, LL_COMP_WINDOW_INPUT_PLUS_ODD);
    LL_COMP_SetCommonWindowOutput(COMP12_COMMON, LL_COMP_WINDOW_OUTPUT_INDEPT);
    LL_COMP_SetInputMinus(COMP2, LL_COMP_INPUT_MINUS_VREFINT);
    LL_COMP_SetInputHysteresis(COMP2, LL_COMP_HYSTERESIS_10MV);
    LL_COMP_SetFilteringAnalog(COMP2, LL_COMP_FILT_ANA_ENABLE);
    LL_COMP_Enable(COMP2);
    /* Wait > tSTART_SCALER (max 125 us, LL macro 220 us) */
    HAL_Delay(1U);
  }
  else
  {
    if (HAL_RCC_COMP2_IsEnabledClock() != 0U)
    {
      /*
       * Avoid LL_COMP_SetCommonWindowMode(COMP12_COMMON, LL_COMP_WINDOW_DISABLE):
       * LL_COMP_WINDOW_DISABLE (0x0) targets CSR_ODD (COMP1->CSR) and leaves COMP2->CSR.INPSEL=11!
       * Clear COMP2 INPSEL and SCALEN/BRGEN directly instead.
       */
      LL_COMP_Disable(COMP2);
      LL_COMP_SetInputPlus(COMP2, LL_COMP_INPUT_PLUS_IO1);
      LL_COMP_SetInputMinus(COMP2, LL_COMP_INPUT_MINUS_IO1);
    }
    g_comp2_out = 0U;
    g_win_within = 0U;
  }
}

static uint32_t check_hw_invariants(void)
{
  uint32_t mask = 0U;
  uint32_t c1 = COMP1->CSR;
  uint32_t op3 = OPAMP3->CSR;

  /* Bit 0: COMP1 enabled, INP=IO2(PB1, 01), INM=DAC1_INT(0100), DGLT=1 */
  if (((c1 & COMP_CSR_EN) != 0U)
      && ((c1 & COMP_CSR_INPSEL_Msk) == COMP_CSR_INPSEL_0)
      && ((c1 & COMP_CSR_INMSEL_Msk) == COMP_CSR_INMSEL_2)
      && ((c1 & COMP_CSR_DGLT) != 0U))
  {
    mask |= 0x01U;
  }

  /* Bit 1: OPAMP3 enabled, High-Speed, Follower(VM=11), VP=DAC6(11), external PB1(OPAINTOEN=0) */
  if (((op3 & OPAMP_CSR_OPAEN) != 0U)
      && ((op3 & OPAMP_CSR_OPAHSM) != 0U)
      && ((op3 & OPAMP_CSR_VM_SEL_Msk) == (OPAMP_CSR_VM_SEL_1 | OPAMP_CSR_VM_SEL_0))
      && ((op3 & OPAMP_CSR_VP_SEL_Msk) == (OPAMP_CSR_VP_SEL_1 | OPAMP_CSR_VP_SEL_0))
      && ((op3 & OPAMP_CSR_OPAINTOEN) == 0U))
  {
    mask |= 0x02U;
  }

  /* Bit 2: DAC1 (MODE1=011 unbuffered internal-only, PA4 disconnected) & DAC6 enabled */
  if (((DAC1->CR & DAC_CR_EN1) != 0U)
      && ((DAC6->CR & DAC_CR_EN1) != 0U)
      && ((DAC1->MCR & DAC_MCR_MODE1_Msk) == (DAC_MCR_MODE1_1 | DAC_MCR_MODE1_0)))
  {
    mask |= 0x04U;
  }

  /* Bit 3: PA6 = AF13 (COMP1_OUT) and PB1 = Analog (11) */
  if (((((GPIOA->AFR[0] >> (6U * 4U)) & 0xFU) == 13U))
      && (((GPIOB->MODER >> (1U * 2U)) & 0x3U) == 0x3U))
  {
    mask |= 0x08U;
  }

  return mask;
}

static void run_tim8_break_selftest(void)
{
  uint8_t moe_before;
  uint8_t bif_before;
  uint8_t moe_after;
  uint8_t bif_after;
  uint32_t t0;

  /* Enable DWT cycle counter (280 MHz -> 3.57 ns/cycle) */
  DCB->DEMCR |= DCB_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  /* Set safe pre-fault state: PB1 = 800 mV < DAC1 = 1650 mV -> COMP1_OUT = 0 */
  s_capture_enable = 0U;
  (void)dac1_set_mv(BRK_TEST_INM_MV);
  dac6_set_mv(BRK_TEST_LOW_MV);
  HAL_Delay(2U);

  /* Enable TIM8 break from internal COMP1_OUT ONLY (clear reset-default BKINE=1!).
   * Follow RM0514 §41.3.18 & §41.6.20 sync rules: set BKP while BKE=0, wait >1 APB cycle
   * after BKE write, direct-write MOE (no RMW race), and wait for async->sync readback.
   */
  HAL_RCC_TIM8_EnableClock();
  TIM8->CR1  = 0U;
  TIM8->AF1  = TIM_AF1_BKCMP1E;                                  /* BKCMP1E=1, BKCMP1P=0, BKINE=0 */
  TIM8->BDTR = TIM_BDTR_BKP;                                     /* Polarity active HIGH while BKE=0 */
  (void)TIM8->BDTR;
  TIM8->BDTR = TIM_BDTR_BKP | TIM_BDTR_BKE;                      /* Enable break */
  busy_delay_us(1U);                                             /* > 1 APB cycle effective delay */
  TIM8->SR   = ~TIM_SR_BIF;                                      /* Clear any startup flag */
  TIM8->BDTR = TIM_BDTR_BKP | TIM_BDTR_BKE | TIM_BDTR_MOE;       /* Direct write: arm MOE */
  busy_delay_us(1U);                                             /* Sync delay before reading MOE */

  moe_before = ((TIM8->BDTR & TIM_BDTR_MOE) != 0U) ? 1U : 0U;
  bif_before = ((TIM8->SR & TIM_SR_BIF) != 0U) ? 1U : 0U;

  /* Pre-load DAC6 DHR12R1 so DWT measures pure hardware-to-ISR latency (excluding division) */
  uint16_t fault_code = mv_to_dac12(BRK_TEST_FAULT_MV);
  g_inp_mv = BRK_TEST_FAULT_MV;
  LL_DAC_ConvertData12RightAligned(DAC6, LL_DAC_CHANNEL_1, fault_code);
  g_brk_irq_cycles = 0U;
  s_brk_capture_armed = 1U;
  __DMB();
  s_brk_step_start_cyc = DWT->CYCCNT;
  LL_DAC_TrigSWConversion(DAC6, LL_DAC_CHANNEL_1);

  /* Wait up to 2 ms for COMP1 ISR to latch DWT latency */
  t0 = HAL_GetTick();
  while ((s_brk_capture_armed != 0U) && ((HAL_GetTick() - t0) < 2U))
  {
    __NOP();
  }
  s_brk_capture_armed = 0U;

  /* Hardware COMP1_OUT -> TIM8_BKIN must have cleared MOE=0 and set BIF=1 */
  moe_after = ((TIM8->BDTR & TIM_BDTR_MOE) != 0U) ? 1U : 0U;
  bif_after = ((TIM8->SR & TIM_SR_BIF) != 0U) ? 1U : 0U;

  g_brk_selftest_ok = ((moe_before == 1U) && (bif_before == 0U)
                       && (moe_after == 0U) && (bif_after == 1U)
                       && (g_brk_irq_cycles > 0U)) ? 1U : 0U;

  /* Clean up TIM8 so it leaves zero side effects */
  TIM8->BDTR = 0U;
  HAL_RCC_TIM8_Reset();
  HAL_RCC_TIM8_DisableClock();
  dac6_set_mv(BRK_TEST_LOW_MV);
  HAL_Delay(1U);
}

static hal_status_t comp_apply_stage(uint8_t idx)
{
  const comp_stage_cfg_t *cfg = &k_stages[idx];
  hal_comp_config_t comp_cfg = {0};
  hal_comp_filtering_t filt_cfg = {0};

  s_capture_enable = 0U;

  /* Stop COMP1 before reconfiguring COMP2 window / COMP1 CSR */
  if (HAL_COMP_GetState(pCOMP1) == HAL_COMP_STATE_ACTIVE)
  {
    if (HAL_COMP_Stop_IT(pCOMP1) != HAL_OK)
    {
      return HAL_ERROR;
    }
  }
  comp2_window_enable(0U);

  comp_cfg.input_plus       = HAL_COMP_INPUT_PLUS_IO2;      /* PB1 = OPAMP3_VOUT */
  comp_cfg.input_minus      = HAL_COMP_INPUT_MINUS_DAC1_CH1;
  comp_cfg.input_hysteresis = cfg->hal_hyst;
  comp_cfg.output_polarity  = HAL_COMP_OUTPUT_POLARITY_NONINVERTED;
  comp_cfg.output_trigger   = HAL_COMP_OUTPUT_TRIG_RISING_FALLING;
  if (HAL_COMP_SetConfig(pCOMP1, &comp_cfg) != HAL_OK)
  {
    return HAL_ERROR;
  }

  filt_cfg.filtering_analog  = HAL_COMP_FILT_ANA_ENABLE;    /* DGLT = 1 (21 ns typ) */
  filt_cfg.filtering_digital = HAL_COMP_FILT_DIG_DISABLE;
  if (HAL_COMP_SetFiltering(pCOMP1, &filt_cfg) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (dac1_set_mv(cfg->inm_dac1_mv) != HAL_OK)
  {
    return HAL_ERROR;
  }

  dac6_set_mv(cfg->sweep_min_mv);
  HAL_Delay(2U);

  if (cfg->enable_window_comp2 != 0U)
  {
    comp2_window_enable(1U);
  }

  if (HAL_COMP_Start_IT(pCOMP1) != HAL_OK)
  {
    return HAL_ERROR;
  }

  g_stage_idx      = idx;
  g_rise_trip_mv   = 0U;
  g_fall_trip_mv   = 0U;
  g_meas_hyst_mv   = 0;
  s_win_low_rise_mv = 0U;
  s_win_low_fall_mv = 0U;
  s_sweep_pos      = 0U;
  s_sweep_dir_up   = 1U;
  s_last_step_tick = HAL_GetTick();
  s_capture_enable = 1U;

  return HAL_OK;
}

static void comp1_trigger_cb(hal_comp_handle_t *hcomp)
{
  uint8_t level = (LL_COMP_ReadOutputLevel(HAL_COMP_GetLLInstance(hcomp)) != 0UL) ? 1U : 0U;

  g_comp_irq_cnt++;
  g_comp1_out = level;

  if (s_brk_capture_armed != 0U)
  {
    g_brk_irq_cycles = DWT->CYCCNT - s_brk_step_start_cyc;
    s_brk_capture_armed = 0U;
    return;
  }

  if (s_capture_enable == 0U)
  {
    return;
  }

  if ((s_sweep_dir_up != 0U) && (level == 1U) && (g_rise_trip_mv == 0U))
  {
    g_rise_trip_mv = g_inp_mv;
  }
  else if ((s_sweep_dir_up == 0U) && (level == 0U) && (g_fall_trip_mv == 0U))
  {
    g_fall_trip_mv = g_inp_mv;
    if (g_rise_trip_mv > 0U)
    {
      g_meas_hyst_mv = (int16_t)g_rise_trip_mv - (int16_t)g_fall_trip_mv;
    }
  }
}

/* Public functions ----------------------------------------------------------*/
app_status_t app_init(void)
{
  hal_dac_channel_config_t dac1_ch_cfg = {0};

  /* 1) Initialize DAC1 and upgrade from 8-bit buffered (MODE1=001, which still drives PA4/SB14!)
   *    to 12-bit unbuffered internal-only (MODE1=011: PA4 physically disconnected, high-Z COMP1_INM).
   */
  pDAC1 = mx_example_dac_init();
  if (pDAC1 == NULL)
  {
    return EXEC_STATUS_ERROR;
  }

  dac1_ch_cfg.alignment         = HAL_DAC_DATA_ALIGN_12_BITS_RIGHT;
  dac1_ch_cfg.trigger           = HAL_DAC_TRIGGER_SOFTWARE;
  dac1_ch_cfg.output_buffer     = HAL_DAC_OUTPUT_BUFFER_DISABLED;
  dac1_ch_cfg.output_connection = HAL_DAC_OUTPUT_CONNECTION_INTERNAL;
  dac1_ch_cfg.data_sign_format  = HAL_DAC_SIGN_FORMAT_UNSIGNED;
  if (HAL_DAC_SetConfigChannel(pDAC1, MX_DAC_CHANNEL, &dac1_ch_cfg) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  if (HAL_DAC_StartChannel(pDAC1, MX_DAC_CHANNEL) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  /* 2) Bring up on-chip ramp source DAC6 -> OPAMP3(Follower) -> PB1 + PA6(COMP1_OUT) */
  dac6_opamp3_pb1_init();
  pa6_comp1_out_init();

  /* 3) Initialize COMP1 (PB1 vs DAC1_CH1) with DGLT=1 and EXTI33 interrupt */
  pCOMP1 = mx_example_comp_init();
  if (pCOMP1 == NULL)
  {
    return EXEC_STATUS_ERROR;
  }

  if (HAL_COMP_RegisterOutputTriggerCallback(pCOMP1, comp1_trigger_cb) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  if (comp_apply_stage(STAGE_M0_HYST0) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  /* 4) Verify hardware register invariants & run TIM8 hardware overcurrent break self-test */
  g_hw_check_mask = check_hw_invariants();
  run_tim8_break_selftest();

  /* Re-apply Stage 0 cleanly for continuous Teleplot sweep */
  if (comp_apply_stage(STAGE_M0_HYST0) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  printf("\r\n=== STM32G5 #12 COMP 20ns Zero-Wiring Lab ===\r\n");
  printf("Path: DAC6 -> OPAMP3(Follower) -> PB1(COMP1_INP2/CN10-24) vs DAC1_CH1(12b MODE1=011) | PA6(CN10-34)=COMP1_OUT\r\n");
  printf("SelfTest: hw_mask=0x%02lX(exp 0x0F) | TIM8_BKIN_ok=%u | ISR_latency=%lu cyc (~%lu ns @280MHz)\r\n",
         (unsigned long)g_hw_check_mask,
         (unsigned int)g_brk_selftest_ok,
         (unsigned long)g_brk_irq_cycles,
         (unsigned long)((g_brk_irq_cycles * 1000UL) / 280UL));

  return EXEC_STATUS_INIT_OK;
}

app_status_t app_process(void)
{
  const comp_stage_cfg_t *cfg = &k_stages[g_stage_idx];
  uint32_t now = HAL_GetTick();
  uint16_t target_mv;
  uint8_t c1;
  uint8_t c2 = 0U;
  uint8_t win_in = 0U;

  if ((now - s_last_step_tick) < SWEEP_STEP_PERIOD_MS)
  {
    return EXEC_STATUS_OK;
  }
  s_last_step_tick = now;

  if (s_sweep_pos <= SWEEP_HALF_STEPS)
  {
    s_sweep_dir_up = 1U;
    target_mv = (uint16_t)(cfg->sweep_min_mv + (s_sweep_pos * cfg->sweep_step_mv));
  }
  else
  {
    s_sweep_dir_up = 0U;
    target_mv = (uint16_t)(cfg->sweep_max_mv - ((s_sweep_pos - SWEEP_HALF_STEPS) * cfg->sweep_step_mv));
  }

  dac6_set_mv(target_mv);
  busy_delay_us(5U);

  c1 = (LL_COMP_ReadOutputLevel(COMP1) != 0UL) ? 1U : 0U;
  g_comp1_out = c1;

  if (cfg->enable_window_comp2 != 0U)
  {
    c2 = (LL_COMP_ReadOutputLevel(COMP2) != 0UL) ? 1U : 0U;
    g_comp2_out = c2;
    /* Within window: V_VREFINT (~1216 mV) < V_PB1 < V_DAC1 (2200 mV) => c2==1 && c1==0 */
    win_in = ((c2 == 1U) && (c1 == 0U)) ? 1U : 0U;
    g_win_within = win_in;

    if ((s_sweep_dir_up != 0U) && (c2 == 1U) && (s_win_low_rise_mv == 0U))
    {
      s_win_low_rise_mv = target_mv;
    }
    else if ((s_sweep_dir_up == 0U) && (c2 == 0U) && (s_win_low_fall_mv == 0U))
    {
      s_win_low_fall_mv = target_mv;
    }
  }

  if (c1 != 0U)
  {
    led_on(MX_STATUS_LED);
  }
  else
  {
    led_off(MX_STATUS_LED);
  }

  /* Teleplot 4-channel live stream (compatible with VS Code Teleplot / VOFA+) */
  printf(">inp_mv:%u\r\n>inm_mv:%u\r\n>comp1_out:%u\r\n>win_in:%u\r\n",
         (unsigned int)g_inp_mv,
         (unsigned int)g_inm_mv,
         (unsigned int)(c1 * 1000U),
         (unsigned int)(win_in * 1000U));

  s_sweep_pos++;
  if (s_sweep_pos >= (SWEEP_HALF_STEPS * 2U))
  {
    if (cfg->enable_window_comp2 == 0U)
    {
      printf("[STAGE %u %s] V_inm=%u mV | V_rise=%u mV | V_fall=%u mV | Hyst=%d mV (DS typ=%u mV) | IRQs=%lu\r\n",
             (unsigned int)g_stage_idx,
             cfg->name,
             (unsigned int)cfg->inm_dac1_mv,
             (unsigned int)g_rise_trip_mv,
             (unsigned int)g_fall_trip_mv,
             (int)g_meas_hyst_mv,
             (unsigned int)cfg->ds_hyst_typ_mv,
             (unsigned long)g_comp_irq_cnt);
    }
    else
    {
      printf("[STAGE %u %s] Low(VREFINT~%u)=%u/%u mV | High(DAC1=%u)=%u/%u mV | IRQs=%lu\r\n",
             (unsigned int)g_stage_idx,
             cfg->name,
             (unsigned int)VREFINT_TYP_MV,
             (unsigned int)s_win_low_rise_mv,
             (unsigned int)s_win_low_fall_mv,
             (unsigned int)cfg->inm_dac1_mv,
             (unsigned int)g_rise_trip_mv,
             (unsigned int)g_fall_trip_mv,
             (unsigned long)g_comp_irq_cnt);
    }

    uint8_t next_idx = (uint8_t)((g_stage_idx + 1U) % STAGE_COUNT);
    if (comp_apply_stage(next_idx) != HAL_OK)
    {
      return EXEC_STATUS_ERROR;
    }
  }

  return EXEC_STATUS_OK;
}

app_status_t app_deinit(void)
{
  comp2_window_enable(0U);
  mx_example_comp_deinit();
  return EXEC_STATUS_OK;
}
