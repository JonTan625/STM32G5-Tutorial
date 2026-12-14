/**
  ******************************************************************************
  * @file    example.c
  * @brief   STM32G5 #10: 5 MSPS ADC1 + GPDMA1 circular linked-list ping-pong
  *          (TIM8_TRGO 1 kHz, 3-ch scan PA0/VREFINT/TS), VREFBUF safety check,
  *          DTS digital temperature comparison, and Teleplot UART waveform stream.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "example.h"

/* Private define ------------------------------------------------------------*/
#define ADC_CH_COUNT                  (3UL)     /* Rank1: PA0, Rank2: VREFINT, Rank3: TS */
#define PINGPONG_HALF_FRAMES          (16UL)    /* 16 ms per half-buffer @ 1 kHz         */
#define PINGPONG_TOTAL_FRAMES         (PINGPONG_HALF_FRAMES * 2UL)
#define DMA_ACCESS_ALIGNMENT          (8U)

#define TELEPLOT_DECIMATE_HALVES      (6UL)     /* 6 * 16 ms = 96 ms (~10.4 Hz plot)     */
#define SUMMARY_EVERY_PLOTS           (10UL)    /* Human-readable log every ~1 s         */

#define TIM8_EXPECTED_PSC             (4374UL)  /* 280 MHz / (4375 * 64) = 1 000 Hz      */
#define TIM8_EXPECTED_ARR             (63UL)

#define DTS_HSREF_DIV_MAX             (127UL)   /* Closest PCLK1 divider to < 1 MHz      */
#define DTS_SMP_CYCLES                (15UL)
#define DTS_POLL_TIMEOUT_MS           (15UL)

/* Private variables ---------------------------------------------------------*/
hal_adc_handle_t *pADC = NULL;
hal_tim_handle_t *pTIM = NULL;

/* 8-byte aligned non-cacheable DMA circular linked-list node & ping-pong buffer. */
__attribute__((section("non_cacheable_area"), aligned(DMA_ACCESS_ALIGNMENT)))
static hal_dma_node_t g_adc_dma_node;

__attribute__((section("non_cacheable_area"), aligned(DMA_ACCESS_ALIGNMENT)))
uint16_t g_adc_pingpong[PINGPONG_TOTAL_FRAMES][ADC_CH_COUNT];

/* Live Watch & Teleplot observables */
volatile uint32_t g_pingpong_ready_mask   = 0UL;  /* Bit0: ping(HT), Bit1: pong(TC) */
volatile uint32_t g_ht_cnt                = 0UL;
volatile uint32_t g_tc_cnt                = 0UL;
volatile uint32_t g_adc_err_cnt           = 0UL;
volatile uint32_t g_adc_overrun_halves    = 0UL;

volatile uint32_t g_vdda_mv               = VDD_VALUE;
volatile uint32_t g_pa0_mv                = 0UL;
volatile int32_t  g_temp_adc_c            = 0L;
volatile int32_t  g_temp_dts_x10          = 0L;
volatile uint32_t g_dts_ready_ok          = 0UL;

volatile uint32_t g_calfact_single        = 0UL;
volatile uint32_t g_calfact_diff          = 0UL;
volatile uint32_t g_adc1_cfgr1_snapshot   = 0UL;
volatile uint32_t g_dma_cllr_snapshot     = 0UL;
volatile uint32_t g_vrefbuf_csr_snapshot  = 0UL;
volatile uint32_t g_adc_hw_check_mask     = 0UL;
volatile uint32_t g_adc_math_selftest_ok  = 0UL;

static uint32_t s_half_processed_cnt = 0UL;
static uint32_t s_plot_cnt           = 0UL;
static uint8_t  s_led_state          = 0U;

/* Private function prototypes -----------------------------------------------*/
static void AdcHalfCpltCallback(hal_adc_handle_t *hADC);
static void AdcFullCpltCallback(hal_adc_handle_t *hADC);
static void AdcErrorCallback(hal_adc_handle_t *hADC);
static hal_status_t configure_adc_3ch_and_circular_dma(void);
static uint32_t dts_init_hw(void);
static uint32_t dts_read_temp_x10(int32_t *out_temp_x10);
static uint32_t verify_hw_invariants(void);
static uint32_t run_adc_math_selftest(void);
static void process_half_buffer(uint32_t start_frame);

app_status_t app_init(void)
{
  pADC = mx_example_adc_init();
  if (pADC == NULL)
  {
    return EXEC_STATUS_ERROR;
  }

  pTIM = mx_example_tim_init();
  if (pTIM == NULL)
  {
    return EXEC_STATUS_ERROR;
  }

  /* 1. Upgrade ADC1 to 3-channel scan + GPDMA1_CH1 to circular linked-list ping-pong. */
  if (configure_adc_3ch_and_circular_dma() != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  if ((HAL_ADC_RegisterDataTransferHalfCallback(pADC, AdcHalfCpltCallback) != HAL_OK) ||
      (HAL_ADC_RegisterDataTransferCpltCallback(pADC, AdcFullCpltCallback) != HAL_OK) ||
      (HAL_ADC_RegisterErrorCallback(pADC, AdcErrorCallback) != HAL_OK))
  {
    return EXEC_STATUS_ERROR;
  }

  /* 2. HAL2 sequence: Start (LDO wake) -> Calibrate (diff + single-ended) -> Read CALFACT. */
  if (HAL_ADC_Start(pADC) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  if (HAL_ADC_Calibrate(pADC) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  hal_adc_calib_t calib = {0};
  if (HAL_ADC_GetCalibrationFactor(pADC, &calib) == HAL_OK)
  {
    g_calfact_single = calib.factors[0];
    g_calfact_diff   = calib.factors[1];
  }

  /* 3. Enable VREFBUF clock only for read-only safety audit (never enable ENVR on SB21=ON). */
  HAL_RCC_VREFBUF_EnableClock();
  g_vrefbuf_csr_snapshot = VREFBUF->CSR;

  /* 4. Initialize on-chip Digital Temperature Sensor (DTS) for ADC vs DTS cross-check. */
  g_dts_ready_ok = dts_init_hw();

  /* 5. Start circular linked-list DMA (auto-enables ADC_CFGR1.DMNGT=11 UNLIMITED) + TIM8. */
  if (HAL_ADC_REG_StartConv_DMA(pADC, (uint8_t *)g_adc_pingpong,
                                sizeof(g_adc_pingpong)) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  if (HAL_TIM_Start(pTIM) != HAL_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  /* 6. Snapshot registers & run boot invariants + math self-tests. */
  g_adc1_cfgr1_snapshot  = ADC1->CFGR1;
  g_dma_cllr_snapshot    = GPDMA1_CH1->CLLR;
  g_adc_hw_check_mask    = verify_hw_invariants();
  g_adc_math_selftest_ok = run_adc_math_selftest();

  printf("\r\n[G5-10] ADC1 3ch + GPDMA1 Circular Ping-Pong + DTS + Teleplot Ready\r\n");
  printf("[G5-10] hw_mask=0x%02" PRIX32 " (exp 0x0F) | math_ok=%" PRIu32
         " | cal_se=%" PRIu32 " cal_df=%" PRIu32 " | dts_rdy=%" PRIu32 "\r\n",
         g_adc_hw_check_mask, g_adc_math_selftest_ok,
         g_calfact_single, g_calfact_diff, g_dts_ready_ok);
  printf("[G5-10] CFGR1=0x%08" PRIX32 " CLLR=0x%08" PRIX32 " VREFBUF_CSR=0x%08" PRIX32 "\r\n",
         g_adc1_cfgr1_snapshot, g_dma_cllr_snapshot, g_vrefbuf_csr_snapshot);

  return EXEC_STATUS_INIT_OK;
}

app_status_t app_process(void)
{
  if (g_adc_err_cnt != 0UL)
  {
    printf("[G5-10][ERR] ADC/DMA error count=%" PRIu32 "\r\n", g_adc_err_cnt);
    return EXEC_STATUS_ERROR;
  }

  uint32_t pending = 0UL;
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  pending = g_pingpong_ready_mask;
  g_pingpong_ready_mask = 0UL;
  __set_PRIMASK(primask);

  if ((pending & 0x01U) != 0UL)
  {
    process_half_buffer(0UL);
  }
  if ((pending & 0x02U) != 0UL)
  {
    process_half_buffer(PINGPONG_HALF_FRAMES);
  }

  if (pending == 0UL)
  {
    __WFI();
  }

  return EXEC_STATUS_OK;
}

app_status_t app_deinit(void)
{
  (void)HAL_TIM_Stop(pTIM);
  (void)HAL_ADC_REG_StopConv_DMA(pADC);
  mx_example_adc_deinit();
  mx_example_tim_deinit();
  return EXEC_STATUS_OK;
}

static hal_status_t configure_adc_3ch_and_circular_dma(void)
{
  /* Configure 3-channel regular scan sequence triggered by TIM8_TRGO (1 kHz). */
  hal_adc_reg_config_t reg_cfg = {0};
  reg_cfg.trigger_src       = HAL_ADC_REG_TRIG_TIM8_TRGO;
  reg_cfg.trigger_edge      = HAL_ADC_REG_TRIG_EDGE_RISING;
  reg_cfg.sequencer_length  = ADC_CH_COUNT;
  reg_cfg.sequencer_discont = HAL_ADC_REG_SEQ_DISCONT_DISABLE;
  reg_cfg.continuous        = HAL_ADC_REG_CONV_SINGLE;
  reg_cfg.overrun           = HAL_ADC_REG_OVR_DATA_OVERWRITTEN;
  if (HAL_ADC_REG_SetConfig(pADC, &reg_cfg) != HAL_OK)
  {
    return HAL_ERROR;
  }

  hal_adc_channel_config_t ch_cfg = {0};
  ch_cfg.group      = HAL_ADC_GROUP_REGULAR;
  ch_cfg.input_mode = HAL_ADC_IN_SINGLE_ENDED;

  /* Rank 1: PA0 (A0) external fast channel (ADC1_INP1), 256.5 cycles = 3.66 us @ 70 MHz. */
  ch_cfg.sequencer_rank = 1U;
  ch_cfg.sampling_time  = HAL_ADC_SAMPLING_TIME_256CYCLES_5;
  if (HAL_ADC_SetConfigChannel(pADC, HAL_ADC_CHANNEL_1, &ch_cfg) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* Rank 2: Internal VREFINT, 848.5 cycles = 12.12 us (> 4.3 us DS14920 p95 min). */
  ch_cfg.sequencer_rank = 2U;
  ch_cfg.sampling_time  = HAL_ADC_SAMPLING_TIME_848CYCLES_5;
  if (HAL_ADC_SetConfigChannel(pADC, HAL_ADC_CHANNEL_VREFINT, &ch_cfg) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* Rank 3: Internal Temperature Sensor, 848.5 cycles = 12.12 us (> 9 us DS14920 p140 min). */
  ch_cfg.sequencer_rank = 3U;
  ch_cfg.sampling_time  = HAL_ADC_SAMPLING_TIME_848CYCLES_5;
  if (HAL_ADC_SetConfigChannel(pADC, HAL_ADC_CHANNEL_TEMPSENSOR, &ch_cfg) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* Upgrade GPDMA1_CH1 to self-looping circular linked-list node for zero-CPU ping-pong. */
  hal_dma_direct_xfer_config_t dma_cfg = {0};
  dma_cfg.request         = HAL_GPDMA1_REQUEST_ADC1;
  dma_cfg.direction       = HAL_DMA_DIRECTION_PERIPH_TO_MEMORY;
  dma_cfg.src_inc         = HAL_DMA_SRC_ADDR_FIXED;
  dma_cfg.dest_inc        = HAL_DMA_DEST_ADDR_INCREMENTED;
  dma_cfg.src_data_width  = HAL_DMA_SRC_DATA_WIDTH_HALFWORD;
  dma_cfg.dest_data_width = HAL_DMA_DEST_DATA_WIDTH_HALFWORD;
  dma_cfg.priority        = HAL_DMA_PRIORITY_HIGH;

  if (HAL_DMA_SetConfigPeriphLinkedListCircularXfer(pADC->hdma_reg, &g_adc_dma_node, &dma_cfg) != HAL_OK)
  {
    return HAL_ERROR;
  }

  return HAL_OK;
}

static uint32_t dts_init_hw(void)
{
  HAL_RCC_DTS_EnableClock();

  /* Configure divider & sampling time first, then enable TS1 (mirrors HAL_DTS sequence). */
  DTS->CFGR1 = (DTS_HSREF_DIV_MAX << DTS_CFGR1_HSREF_CLK_DIV_Pos) |
               (DTS_SMP_CYCLES << DTS_CFGR1_TS1_SMP_TIME_Pos);
  DTS->CFGR1 |= DTS_CFGR1_TS1_EN;

  const uint32_t t0 = HAL_GetTick();
  while ((DTS->SR & DTS_SR_TS1_RDY) == 0UL)
  {
    if ((uint32_t)(HAL_GetTick() - t0) >= DTS_POLL_TIMEOUT_MS)
    {
      return 0UL;
    }
  }
  return 1UL;
}

static uint32_t dts_read_temp_x10(int32_t *out_temp_x10)
{
  if ((g_dts_ready_ok == 0UL) || (out_temp_x10 == NULL))
  {
    return 0UL;
  }

  const uint32_t t0val = DTS->T0VALR1;
  const uint32_t fmt0_hz = (t0val & DTS_T0VALR1_TS1_FMT0_Msk) * 100UL;
  const int32_t  t0_c = (((t0val & DTS_T0VALR1_TS1_T0_Msk) >> DTS_T0VALR1_TS1_T0_Pos) == 0UL) ? 30L : 130L;
  const int32_t  ramp = (int32_t)(DTS->RAMPVALR & DTS_RAMPVALR_TS1_RAMP_COEFF_Msk);
  if (ramp == 0L)
  {
    return 0UL;
  }

  DTS->ICIFR = DTS_ICIFR_TS1_CITEF;
  DTS->ITENR |= DTS_ITENR_TS1_ITEEN;
  DTS->CFGR1 |= DTS_CFGR1_TS1_START;

  const uint32_t start_ms = HAL_GetTick();
  while ((DTS->SR & DTS_SR_TS1_ITEF) == 0UL)
  {
    if ((uint32_t)(HAL_GetTick() - start_ms) >= DTS_POLL_TIMEOUT_MS)
    {
      DTS->CFGR1 &= ~DTS_CFGR1_TS1_START;
      return 0UL;
    }
  }

  const uint32_t mfreq = DTS->DR & DTS_DR_TS1_MFREQ_Msk;
  DTS->CFGR1 &= ~DTS_CFGR1_TS1_START;
  DTS->ICIFR = DTS_ICIFR_TS1_CITEF;

  if (mfreq == 0UL)
  {
    return 0UL;
  }

  const uint64_t pclk1_hz = (uint64_t)HAL_RCC_GetPCLK1Freq();
  const int32_t  meas_hz  = (int32_t)((pclk1_hz * (uint64_t)DTS_SMP_CYCLES) / (uint64_t)mfreq);
  *out_temp_x10 = (t0_c * 10L) + (((meas_hz - (int32_t)fmt0_hz) * 10L) / ramp);
  return 1UL;
}

static void process_half_buffer(uint32_t start_frame)
{
  uint32_t sum_pa0 = 0UL;
  uint32_t sum_vref = 0UL;
  uint32_t sum_ts = 0UL;

  for (uint32_t i = 0UL; i < PINGPONG_HALF_FRAMES; i++)
  {
    const uint32_t idx = start_frame + i;
    sum_pa0  += g_adc_pingpong[idx][0];
    sum_vref += g_adc_pingpong[idx][1];
    sum_ts   += g_adc_pingpong[idx][2];
  }

  const uint16_t avg_pa0  = (uint16_t)((sum_pa0 + (PINGPONG_HALF_FRAMES / 2UL)) / PINGPONG_HALF_FRAMES);
  const uint16_t avg_vref = (uint16_t)((sum_vref + (PINGPONG_HALF_FRAMES / 2UL)) / PINGPONG_HALF_FRAMES);
  const uint16_t avg_ts   = (uint16_t)((sum_ts + (PINGPONG_HALF_FRAMES / 2UL)) / PINGPONG_HALF_FRAMES);

  if (avg_vref > 0U)
  {
    g_vdda_mv = HAL_ADC_CALC_VREFANALOG_VOLTAGE(avg_vref, HAL_ADC_RESOLUTION_12_BIT);
  }
  g_pa0_mv     = HAL_ADC_CALC_DATA_TO_VOLTAGE(g_vdda_mv, avg_pa0, HAL_ADC_RESOLUTION_12_BIT);
  g_temp_adc_c = HAL_ADC_CALC_TEMPERATURE(g_vdda_mv, avg_ts, HAL_ADC_RESOLUTION_12_BIT);

  s_half_processed_cnt++;
  if ((s_half_processed_cnt % TELEPLOT_DECIMATE_HALVES) == 0UL)
  {
    int32_t dts_x10 = 0L;
    if (dts_read_temp_x10(&dts_x10) != 0UL)
    {
      g_temp_dts_x10 = dts_x10;
    }

    const char    *dts_sign     = (g_temp_dts_x10 < 0L) ? "-" : "";
    const int32_t  dts_abs_x10  = (g_temp_dts_x10 < 0L) ? (-g_temp_dts_x10) : g_temp_dts_x10;
    const int32_t  dts_abs_int  = dts_abs_x10 / 10L;
    const int32_t  dts_abs_frac = dts_abs_x10 % 10L;

    /* Teleplot real-time waveform protocol (>var:val). */
    printf(">vdda_mv:%" PRIu32 "\r\n", g_vdda_mv);
    printf(">pa0_mv:%" PRIu32 "\r\n", g_pa0_mv);
    printf(">temp_adc_c:%" PRId32 "\r\n", g_temp_adc_c);
    printf(">temp_dts_c:%s%" PRId32 ".%" PRId32 "\r\n", dts_sign, dts_abs_int, dts_abs_frac);

    s_plot_cnt++;
    if ((s_plot_cnt % SUMMARY_EVERY_PLOTS) == 0UL)
    {
      printf("[G5-10] ht=%" PRIu32 " tc=%" PRIu32 " ovr=%" PRIu32
             " | VDDA=%" PRIu32 "mV PA0=%" PRIu32 "mV | T_ADC=%" PRId32 "C T_DTS=%s%" PRId32 ".%" PRId32 "C\r\n",
             g_ht_cnt, g_tc_cnt, g_adc_overrun_halves,
             g_vdda_mv, g_pa0_mv, g_temp_adc_c,
             dts_sign, dts_abs_int, dts_abs_frac);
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
  }
}

static uint32_t verify_hw_invariants(void)
{
  uint32_t mask = 0UL;

  /* Bit 0: ADC1 enabled, DMNGT=11 (DMA unlimited circular), EXTEN=01 (rising edge). */
  const uint32_t dmngt = ADC1->CFGR1 & ADC_CFGR1_DMNGT;
  const uint32_t exten = ADC1->CFGR1 & ADC_CFGR1_EXTEN;
  if (((ADC1->CR & ADC_CR_ADEN) != 0UL) &&
      (dmngt == LL_ADC_REG_TRANSFER_DMA_UNLIMITED) &&
      (exten == ADC_CFGR1_EXTEN_0))
  {
    mask |= (1UL << 0U);
  }

  /* Bit 1: TIM8 exact 1.000 kHz TRGO pacing. */
  if ((TIM8->PSC == TIM8_EXPECTED_PSC) && (TIM8->ARR == TIM8_EXPECTED_ARR))
  {
    mask |= (1UL << 1U);
  }

  /* Bit 2: GPDMA1_CH1 hardware CLLR non-zero (active circular linked-list node). */
  if (GPDMA1_CH1->CLLR != 0UL)
  {
    mask |= (1UL << 2U);
  }

  /* Bit 3: VREFBUF stays in external reference mode (ENVR=0, HIZ=1) to protect SB21 3.3V rail. */
  if ((VREFBUF->CSR & (VREFBUF_CSR_ENVR | VREFBUF_CSR_HIZ)) == VREFBUF_CSR_HIZ)
  {
    mask |= (1UL << 3U);
  }

  return mask;
}

static uint32_t run_adc_math_selftest(void)
{
  /* 1. DS14920 p126-127: 5.00 MSPS = 80 MHz / (2.5 + 1.5 + 12) = 80 MHz / 16. */
  const uint32_t max_sps = 80000000UL / 16UL;
  /* 2. 3-ch scan @ 70 MHz: (256.5+13.5) + 2*(848.5+13.5) = 1994 cycles = 28 us < 1000 us. */
  const uint32_t scan_cycles = 270UL + (2UL * 862UL);
  const uint32_t scan_us = scan_cycles / 70UL;
  /* 3. Mid-scale 12-bit voltage check: 2048/4095 * 3300 mV = 1650 mV. */
  const uint32_t mid_mv = HAL_ADC_CALC_DATA_TO_VOLTAGE(3300UL, 2048UL, HAL_ADC_RESOLUTION_12_BIT);

  if ((max_sps == 5000000UL) && (scan_cycles == 1994UL) && (scan_us == 28UL) &&
      (mid_mv >= 1649UL) && (mid_mv <= 1651UL))
  {
    return 1UL;
  }
  return 0UL;
}

static void AdcHalfCpltCallback(hal_adc_handle_t *hADC)
{
  (void)hADC;
  if ((g_pingpong_ready_mask & 0x01U) != 0UL)
  {
    g_adc_overrun_halves++;
  }
  g_pingpong_ready_mask |= 0x01U;
  g_ht_cnt++;
}

static void AdcFullCpltCallback(hal_adc_handle_t *hADC)
{
  (void)hADC;
  if ((g_pingpong_ready_mask & 0x02U) != 0UL)
  {
    g_adc_overrun_halves++;
  }
  g_pingpong_ready_mask |= 0x02U;
  g_tc_cnt++;
}

static void AdcErrorCallback(hal_adc_handle_t *hADC)
{
  (void)hADC;
  g_adc_err_cnt++;
}
