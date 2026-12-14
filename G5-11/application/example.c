/**
  ******************************************************************************
  * @file    example.c
  * @brief   STM32G5 #11: 8-channel DAC & OPAMP internal interconnect:
  *          DAC6 (15 MSPS internal) -> OPAMP3 (High-Speed Follower / PGA 2x / 4x
  *          on PB1, OPAINTOEN=0) -> ADC1_IN12 zero-wiring closed-loop sweep
  *          with OPAMP3 user offset calibration and Teleplot 4-curve streaming.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "example.h"

/* Private typedef -----------------------------------------------------------*/
typedef enum
{
  DEMO_MODE_FOLLOWER_1X = 0U, /* 1x follower full-swing sine + 0/3300 mV rail probes */
  DEMO_MODE_PGA_2X      = 1U, /* 2x non-inverting PGA linear amplification           */
  DEMO_MODE_PGA_4X_CLIP = 2U, /* 4x non-inverting PGA + VOHSAT rail-clip demo        */
  DEMO_MODE_COUNT       = 3U
} opamp_demo_mode_t;

/* Private define ------------------------------------------------------------*/
#define VREFPLUS_MV            ((uint32_t)VDD_VALUE) /* 3300 mV on NUCLEO-G564RE (SB21=ON) */
#define ADC_POLL_TIMEOUT_MS    10U
#define ADC_AVG_SAMPLES        4U
#define STEP_PERIOD_MS         50U    /* 20 Hz Teleplot point rate (~4.9 ms TX << 50 ms) */
#define MODE_SWITCH_MS         4000U  /* 4 s per mode (5 full 16-point cycles)           */
#define WAVE_POINTS            16U
#define SETTLE_NOP_LOOPS       1000U  /* ~25-36 us @ 280 MHz (volatile counter, >> 93 ns DAC6 + 51 ns OPAMP) */

/* Private constants ---------------------------------------------------------*/
/* Normalized 16-point sine wave in [0 .. 1000] */
static const uint16_t s_sine_norm[WAVE_POINTS] =
{
  500U, 691U, 854U, 962U, 1000U, 962U, 854U, 691U,
  500U, 309U, 146U,  38U,    0U,  38U, 146U, 309U
};

/* Private variables ---------------------------------------------------------*/
static hal_opamp_handle_t *s_opamp = NULL;
static hal_dac_handle_t   *s_dac   = NULL;
static hal_adc_handle_t   *s_adc   = NULL;

static uint8_t  s_opamp_running = 0U;
static uint8_t  s_led_state     = 0U;
static uint32_t s_last_step_ms  = 0U;
static uint32_t s_last_mode_ms  = 0U;
static uint32_t s_wave_idx      = 0U;

/* Observable debugger Watch variables */
volatile uint32_t g_analog_hw_check_mask = 0UL; /* Expected 0x0F */
volatile uint32_t g_math_selftest_ok     = 0UL; /* Expected 1    */
volatile uint32_t g_opamp_mode_idx       = 0UL;
volatile uint32_t g_trim_factory_p       = 0UL;
volatile uint32_t g_trim_factory_n       = 0UL;
volatile uint32_t g_trim_user_p          = 0UL;
volatile uint32_t g_trim_user_n          = 0UL;
volatile uint32_t g_dac6_mcr_snapshot    = 0UL;
volatile uint32_t g_opamp3_csr_snapshot  = 0UL;
volatile uint32_t g_dac_code             = 0UL;
volatile uint32_t g_dac_mv               = 0UL;
volatile uint32_t g_exp_mv               = 0UL;
volatile uint32_t g_adc_code             = 0UL;
volatile uint32_t g_adc_mv               = 0UL;
volatile int32_t  g_err_mv               = 0L;
volatile uint32_t g_meas_gain_x100       = 100UL;
volatile uint32_t g_sample_cnt           = 0UL;

/* Private function prototypes -----------------------------------------------*/
static void         short_settle_delay(void);
static const char  *mode_name_str(uint32_t mode);
static uint32_t     run_math_selftest(void);
static uint32_t     verify_hw_invariants(void);
static hal_status_t opamp3_apply_mode(opamp_demo_mode_t mode);
static hal_status_t adc1_sample_avg(uint16_t *out_code);

static void short_settle_delay(void)
{
  for (volatile uint32_t i = 0UL; i < SETTLE_NOP_LOOPS; i++)
  {
    __NOP();
  }
}

static const char *mode_name_str(uint32_t mode)
{
  switch (mode)
  {
    case (uint32_t)DEMO_MODE_FOLLOWER_1X: return "M0_FOLLOWER_1x";
    case (uint32_t)DEMO_MODE_PGA_2X:      return "M1_PGA_2x";
    case (uint32_t)DEMO_MODE_PGA_4X_CLIP: return "M2_PGA_4x_CLIP";
    default:                              return "UNKNOWN";
  }
}

static uint32_t run_math_selftest(void)
{
  /* 1. Verify 12-bit DAC voltage-to-code conversion at 0 / 1650 / 3300 mV */
  const uint32_t c_zero = HAL_DAC_CALC_VOLTAGE_TO_DATA(3300UL, 0UL, HAL_DAC_DATA_ALIGN_12_BITS_RIGHT);
  const uint32_t c_mid  = HAL_DAC_CALC_VOLTAGE_TO_DATA(3300UL, 1650UL, HAL_DAC_DATA_ALIGN_12_BITS_RIGHT);
  const uint32_t c_full = HAL_DAC_CALC_VOLTAGE_TO_DATA(3300UL, 3300UL, HAL_DAC_DATA_ALIGN_12_BITS_RIGHT);
  if ((c_zero != 0UL) || (c_mid < 2047UL) || (c_mid > 2048UL) || (c_full != 4095UL))
  {
    return 0UL;
  }

  /* 2. Verify 12-bit ADC code-to-voltage inverse at midscale (2048 -> 1650 mV) */
  const uint32_t v_mid = HAL_ADC_CALC_DATA_TO_VOLTAGE(3300UL, 2048UL, HAL_ADC_RESOLUTION_12_BIT);
  if ((v_mid < 1649UL) || (v_mid > 1651UL))
  {
    return 0UL;
  }

  /* 3. Verify PGA gain fixed-point helper (1200 mV / 600 mV -> 200 = 2.00x) */
  const uint32_t g2 = (1200UL * 100UL + 300UL) / 600UL;
  if (g2 != 200UL)
  {
    return 0UL;
  }

  return 1UL;
}

static uint32_t verify_hw_invariants(void)
{
  uint32_t mask = 0UL;
  const uint32_t dac_mcr  = DAC6->MCR;
  const uint32_t dac_cr   = DAC6->CR;
  const uint32_t op_csr   = OPAMP3->CSR;
  const uint32_t pb1_mod  = (GPIOB->MODER >> 2U) & 0x3UL;
  const uint32_t pb1_pupd = (GPIOB->PUPDR >> 2U) & 0x3UL;

  /* Bit 0: DAC6 MODE1 == 011 (unbuffered internal), HFSEL[2:0] == 010 (>160 MHz), EN1 == 1 */
  if ((((dac_mcr & DAC_MCR_MODE1) >> DAC_MCR_MODE1_Pos) == 3UL) &&
      ((dac_mcr & DAC_MCR_HFSEL) == DAC_MCR_HFSEL_1) &&
      ((dac_cr & DAC_CR_EN1) != 0UL))
  {
    mask |= (1UL << 0);
  }

  /* Bit 1: OPAMP3 OPAEN=1, OPAHSM=1 (High-Speed), OPAINTOEN=0 (PB1 external), VP_SEL=11 (DAC6_CH1) */
  if (((op_csr & OPAMP_CSR_OPAEN) != 0UL) &&
      ((op_csr & OPAMP_CSR_OPAHSM) != 0UL) &&
      ((op_csr & OPAMP_CSR_OPAINTOEN) == 0UL) &&
      (((op_csr & OPAMP_CSR_VP_SEL) >> OPAMP_CSR_VP_SEL_Pos) == 3UL))
  {
    mask |= (1UL << 1);
  }

  /* Bit 2: OPAMP3 user offset calibration active (USERTRIM == 1) */
  if ((op_csr & OPAMP_CSR_USERTRIM) != 0UL)
  {
    mask |= (1UL << 2);
  }

  /* Bit 3: PB1 configured as Analog (11) with no pull (00) and ADC1 enabled */
  if ((pb1_mod == 3UL) && (pb1_pupd == 0UL) && ((ADC1->CR & ADC_CR_ADEN) != 0UL))
  {
    mask |= (1UL << 3);
  }

  return mask;
}

static hal_status_t opamp3_apply_mode(opamp_demo_mode_t mode)
{
  hal_opamp_config_t                  cfg    = {0};
  hal_opamp_config_input_connection_t in_cfg = {0};

  if (s_opamp_running != 0U)
  {
    if (HAL_OPAMP_Stop(s_opamp) != HAL_OK)
    {
      return HAL_ERROR;
    }
    s_opamp_running = 0U;
  }

  cfg.speed_mode         = HAL_OPAMP_SPEED_MODE_HIGH;
  cfg.configuration_mode = (mode == DEMO_MODE_FOLLOWER_1X) ? HAL_OPAMP_MODE_FOLLOWER : HAL_OPAMP_MODE_PGA;
  cfg.opamp_output       = HAL_OPAMP_OUTPUT_CONNECTION_EXTERNAL; /* OPAINTOEN = 0 -> PB1 + ADC1_IN12 */
  if (HAL_OPAMP_SetConfig(s_opamp, &cfg) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /*
   * IMPORTANT (stm32g5xx_hal_opamp.c): HAL_OPAMP_SetConfig() resets VP_SEL to IO0 (PB0).
   * Always re-bind VP_SEL = DAC6_CH1 right after HAL_OPAMP_SetConfig().
   */
  in_cfg.inverting_input     = HAL_OPAMP_INVERTING_INPUT_INT;
  in_cfg.non_inverting_input = HAL_OPAMP_NON_INVERTING_INPUT_DAC6_CH1;
  if (HAL_OPAMP_SetConfigInputConnection(s_opamp, &in_cfg) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (HAL_OPAMP_SetPGAExternalMode(s_opamp, HAL_OPAMP_PGA_EXT_NONE) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* Avoid ES0656 Die44A_ES_37 degraded PGA gains (16, -1, -3); use 2x / 4x */
  if (mode == DEMO_MODE_PGA_2X)
  {
    if (HAL_OPAMP_SetGain(s_opamp, HAL_OPAMP_PGA_GAIN_2) != HAL_OK)
    {
      return HAL_ERROR;
    }
  }
  else if (mode == DEMO_MODE_PGA_4X_CLIP)
  {
    if (HAL_OPAMP_SetGain(s_opamp, HAL_OPAMP_PGA_GAIN_4) != HAL_OK)
    {
      return HAL_ERROR;
    }
  }

  if (HAL_OPAMP_Start(s_opamp) != HAL_OK)
  {
    return HAL_ERROR;
  }
  s_opamp_running = 1U;
  g_opamp3_csr_snapshot = OPAMP3->CSR;

  /* Wait >> tWAKEUP (max 2.0 us) before first ADC read */
  HAL_Delay(1U);
  return HAL_OK;
}

static hal_status_t adc1_sample_avg(uint16_t *out_code)
{
  uint32_t sum = 0UL;

  for (uint32_t i = 0UL; i < ADC_AVG_SAMPLES; i++)
  {
    if (HAL_ADC_REG_StartConv(s_adc) != HAL_OK)
    {
      return HAL_ERROR;
    }
    if (HAL_ADC_REG_PollForConv(s_adc, ADC_POLL_TIMEOUT_MS) != HAL_OK)
    {
      return HAL_ERROR;
    }
    sum += (uint32_t)HAL_ADC_REG_ReadConversionData(s_adc);
  }

  *out_code = (uint16_t)((sum + (ADC_AVG_SAMPLES / 2UL)) / ADC_AVG_SAMPLES);
  return HAL_OK;
}

app_status_t app_init(void)
{
  hal_opamp_config_t               hs_cfg       = {0};
  hal_opamp_trimming_offset_pair_t factory_trim = {0};
  hal_opamp_trimming_offset_pair_t user_trim    = {0};

  /* 1. Initialize DAC6 (15 MSPS internal unbuffered DAC).
   *    NOTE: Unlike official interconnect_adc_dac, do NOT call HAL_DAC_CalibrateChannelBuffer()
   *    on DAC6 — RM0514 Table 247 & §28.4.14 specify internal DAC5..10 have no output buffer,
   *    and stm32g5xx_hal_dac.c asserts IS_DAC_BUFFER_INSTANCE(hdac) which fails for DAC6.
   */
  s_dac = mx_example_dac_init();
  if (s_dac == NULL)
  {
    return EXEC_STATUS_ERROR;
  }

  if (HAL_DAC_SetChannelData(s_dac, MX_DAC_CHANNEL,
                             HAL_DAC_CALC_VOLTAGE_TO_DATA(VREFPLUS_MV, VREFPLUS_MV / 2UL,
                                                          HAL_DAC_DATA_ALIGN_12_BITS_RIGHT)) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }
  if (HAL_DAC_StartChannel(s_dac, MX_DAC_CHANNEL) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }
  g_dac6_mcr_snapshot = DAC6->MCR;

  /* 2. Initialize OPAMP3, switch to High-Speed + OPAINTOEN=0, and run real user offset calibration */
  s_opamp = mx_example_opamp_init();
  if (s_opamp == NULL)
  {
    return EXEC_STATUS_ERROR;
  }

  hs_cfg.speed_mode         = HAL_OPAMP_SPEED_MODE_HIGH;
  hs_cfg.configuration_mode = HAL_OPAMP_MODE_FOLLOWER;
  hs_cfg.opamp_output       = HAL_OPAMP_OUTPUT_CONNECTION_EXTERNAL; /* CALOUT requires OPAINTOEN = 0 */
  if (HAL_OPAMP_SetConfig(s_opamp, &hs_cfg) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  HAL_OPAMP_GetConfigTrimming(s_opamp, &factory_trim, HAL_OPAMP_POWER_MODE_NORMAL);
  g_trim_factory_p = factory_trim.trim_offset_p;
  g_trim_factory_n = factory_trim.trim_offset_n;

  if (HAL_OPAMP_Calibrate(s_opamp, HAL_OPAMP_POWER_MODE_NORMAL) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }
  HAL_OPAMP_GetConfigTrimming(s_opamp, &user_trim, HAL_OPAMP_POWER_MODE_NORMAL);
  g_trim_user_p = user_trim.trim_offset_p;
  g_trim_user_n = user_trim.trim_offset_n;

  /* Start in Mode 0 (Follower 1x, High-Speed, DAC6_CH1 -> PB1) */
  g_opamp_mode_idx = (uint32_t)DEMO_MODE_FOLLOWER_1X;
  if (opamp3_apply_mode(DEMO_MODE_FOLLOWER_1X) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  /* 3. Initialize & calibrate ADC1 (IN12 shared with PB1 = OPAMP3_VOUT) */
  s_adc = mx_example_adc_init();
  if (s_adc == NULL)
  {
    return EXEC_STATUS_ERROR;
  }
  if (HAL_ADC_Start(s_adc) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }
  if (HAL_ADC_Calibrate(s_adc) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  /* 4. Run startup hardware invariants + fixed-point math self-test */
  g_analog_hw_check_mask = verify_hw_invariants();
  g_math_selftest_ok     = run_math_selftest();

  s_last_step_ms = HAL_GetTick();
  s_last_mode_ms = s_last_step_ms;

  printf("\r\n[G5-11] DAC6 -> OPAMP3 (PB1/CN10-24,26) -> ADC1_IN12 Zero-Wire Loopback Ready\r\n");
  printf("[G5-11] hw_mask=0x%02" PRIX32 " (exp 0x0F) | math_ok=%" PRIu32
         " | trim factory=(%" PRIu32 ",%" PRIu32 ") user=(%" PRIu32 ",%" PRIu32 ")\r\n",
         g_analog_hw_check_mask, g_math_selftest_ok,
         g_trim_factory_p, g_trim_factory_n, g_trim_user_p, g_trim_user_n);
  printf("[G5-11] DAC6_MCR=0x%08" PRIX32 " OPAMP3_CSR=0x%08" PRIX32 " | mode=%s\r\n",
         g_dac6_mcr_snapshot, g_opamp3_csr_snapshot, mode_name_str(g_opamp_mode_idx));

  return EXEC_STATUS_INIT_OK;
}

app_status_t app_process(void)
{
  const uint32_t now_ms = HAL_GetTick();

  /* 1. Rotate OPAMP3 operating mode every 4000 ms (Follower 1x -> PGA 2x -> PGA 4x clip) */
  if ((uint32_t)(now_ms - s_last_mode_ms) >= MODE_SWITCH_MS)
  {
    s_last_mode_ms = now_ms;
    g_opamp_mode_idx = (g_opamp_mode_idx + 1UL) % (uint32_t)DEMO_MODE_COUNT;
    s_wave_idx = 0UL;

    /* Pre-drop DAC6 to safe 200 mV before raising PGA gain so PB1 does not spike to rail */
    (void)HAL_DAC_SetChannelData(s_dac, MX_DAC_CHANNEL,
                                 HAL_DAC_CALC_VOLTAGE_TO_DATA(VREFPLUS_MV, 200UL,
                                                              HAL_DAC_DATA_ALIGN_12_BITS_RIGHT));

    if (opamp3_apply_mode((opamp_demo_mode_t)g_opamp_mode_idx) != HAL_OK)
    {
      return EXEC_STATUS_ERROR;
    }

    s_led_state ^= 1U;
    if (s_led_state != 0U)
    {
      led_on(MX_STATUS_LED);
    }
    else
    {
      led_off(MX_STATUS_LED);
    }

    printf("[G5-11] SWITCH -> %s | OPAMP3_CSR=0x%08" PRIX32 " | prev_gain=%" PRIu32 ".%02" PRIu32 "x\r\n",
           mode_name_str(g_opamp_mode_idx), g_opamp3_csr_snapshot,
           g_meas_gain_x100 / 100UL, g_meas_gain_x100 % 100UL);
    s_last_step_ms = HAL_GetTick();
  }

  /* 2. Generate next DAC6 point, sample OPAMP3_VOUT via ADC1_IN12, stream Teleplot 4 curves */
  if ((uint32_t)(now_ms - s_last_step_ms) >= STEP_PERIOD_MS)
  {
    s_last_step_ms = now_ms;

    uint32_t target_dac_mv = 0UL;
    uint32_t ideal_gain    = 1UL;
    const uint32_t norm    = (uint32_t)s_sine_norm[s_wave_idx];

    if (g_opamp_mode_idx == (uint32_t)DEMO_MODE_FOLLOWER_1X)
    {
      ideal_gain = 1UL;
      if (s_wave_idx == 14UL)
      {
        target_dac_mv = 0UL;            /* Low-rail VOLSAT probe */
      }
      else if (s_wave_idx == 15UL)
      {
        target_dac_mv = VREFPLUS_MV;    /* High-rail VOHSAT probe */
      }
      else
      {
        target_dac_mv = 250UL + ((2800UL * norm) / 1000UL); /* 250 .. 3050 mV linear sine */
      }
    }
    else if (g_opamp_mode_idx == (uint32_t)DEMO_MODE_PGA_2X)
    {
      ideal_gain    = 2UL;
      target_dac_mv = 200UL + ((1100UL * norm) / 1000UL);   /* 200..1300 mV -> 400..2600 mV */
    }
    else
    {
      ideal_gain    = 4UL;
      target_dac_mv = 150UL + ((750UL * norm) / 1000UL);    /* 150..900 mV -> 600..3600 mV (clips!) */
    }

    const uint32_t dac_code = HAL_DAC_CALC_VOLTAGE_TO_DATA(VREFPLUS_MV, target_dac_mv,
                                                           HAL_DAC_DATA_ALIGN_12_BITS_RIGHT);
    if (HAL_DAC_SetChannelData(s_dac, MX_DAC_CHANNEL, dac_code) != HAL_OK)
    {
      return EXEC_STATUS_ERROR;
    }

    short_settle_delay();

    uint16_t adc_code = 0U;
    if (adc1_sample_avg(&adc_code) != HAL_OK)
    {
      return EXEC_STATUS_ERROR;
    }

    const uint32_t adc_mv = HAL_ADC_CALC_DATA_TO_VOLTAGE(VREFPLUS_MV, adc_code, HAL_ADC_RESOLUTION_12_BIT);
    const uint32_t exp_mv = target_dac_mv * ideal_gain;

    g_dac_code = dac_code;
    g_dac_mv   = target_dac_mv;
    g_exp_mv   = (exp_mv > VREFPLUS_MV) ? VREFPLUS_MV : exp_mv;
    g_adc_code = (uint32_t)adc_code;
    g_adc_mv   = adc_mv;
    g_err_mv   = (int32_t)adc_mv - (int32_t)g_exp_mv;

    /* Compute live gain only inside linear unsaturated region */
    if ((target_dac_mv >= 200UL) && (exp_mv <= (VREFPLUS_MV - 250UL)))
    {
      g_meas_gain_x100 = ((adc_mv * 100UL) + (target_dac_mv / 2UL)) / target_dac_mv;
    }

    g_sample_cnt++;
    s_wave_idx = (s_wave_idx + 1UL) % WAVE_POINTS;

    /* Teleplot 4 real-time curves (>var:val) */
    printf(">dac_mv:%" PRIu32 "\r\n", g_dac_mv);
    printf(">exp_mv:%" PRIu32 "\r\n", g_exp_mv);
    printf(">adc_mv:%" PRIu32 "\r\n", g_adc_mv);
    printf(">err_mv:%" PRId32 "\r\n", g_err_mv);
  }

  __WFI();
  return EXEC_STATUS_OK;
}

app_status_t app_deinit(void)
{
  if (s_opamp_running != 0U)
  {
    (void)HAL_OPAMP_Stop(s_opamp);
    s_opamp_running = 0U;
  }
  mx_example_opamp_deinit();
  mx_example_dac_deinit();
  mx_example_adc_deinit();
  return EXEC_STATUS_OK;
}
