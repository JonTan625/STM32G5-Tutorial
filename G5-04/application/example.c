/**
  *********************************************************************************
  * file           : example.c
  * brief          : Use of systick to measure a processing duration thanks to HAL API.
  *********************************************************************************
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "example.h"
#include "mx_icache.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
#define NUMBER                      34567901UL
/* G5 #04: three independent non-blocking task periods driven by 1 ms SysTick */
#define TASK_FAST_PERIOD_MS         100U
#define TASK_LED_PERIOD_MS          500U
#define TASK_TELEMETRY_PERIOD_MS    1000U

/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* Startup benchmark duration (ms) & clock/FLASH/SysTick/ICACHE snapshots for debugger Watch */
volatile uint32_t ProcessingDuration     = 0U;
volatile uint32_t g_sysclk_hz            = 0U;
volatile uint32_t g_hclk_hz              = 0U;
volatile uint32_t g_pclk1_hz             = 0U;
volatile uint32_t g_flash_latency_ws     = 0U;
volatile uint32_t g_systick_load_val     = 0U;
volatile uint32_t g_icache_hit_count     = 0U;
volatile uint32_t g_icache_miss_count    = 0U;
volatile uint32_t g_wrap_test_delta      = 0U;

/* Non-blocking task counters */
volatile uint32_t g_fast_tick_count      = 0U;
volatile uint32_t g_led_toggle_count     = 0U;
volatile uint32_t g_pg3_odr_snapshot     = 0U;
volatile uint32_t g_uptime_sec           = 0U;

static uint32_t s_last_fast_ms           = 0U;
static uint32_t s_last_led_ms            = 0U;
static uint32_t s_last_telemetry_ms      = 0U;
static hal_icache_handle_t *s_p_icache   = NULL;

/* Private functions prototype -----------------------------------------------*/
static uint8_t Prime(uint32_t n);
static uint8_t is_period_elapsed(uint32_t now_ms, uint32_t last_ms, uint32_t period_ms);

/** Unsigned 32-bit subtraction remains exact across the 49.7-day uint32_t wraparound.
  */
static uint8_t is_period_elapsed(uint32_t now_ms, uint32_t last_ms, uint32_t period_ms)
{
  return ((uint32_t)(now_ms - last_ms) >= period_ms) ? 1U : 0U;
}

/** ########## Step 1 ##########
  * Snapshots 280 MHz clock / FLASH / SysTick registers, enables ICACHE hit/miss monitors,
  * runs one prime benchmark, and initializes the non-blocking scheduler anchors.
  */
app_status_t app_init(void)
{
  uint32_t tick_start;
  uint8_t is_prime;

  /* Verify 280 MHz clock tree, 6 WS FLASH latency, and 279999 SysTick reload */
  g_sysclk_hz        = HAL_RCC_GetSYSCLKFreq();
  g_hclk_hz          = HAL_RCC_GetHCLKFreq();
  g_pclk1_hz         = HAL_RCC_GetPCLK1Freq();
  g_flash_latency_ws = (FLASH->ACR & FLASH_ACR_LATENCY_Msk) >> FLASH_ACR_LATENCY_Pos;
  g_systick_load_val = SysTick->LOAD;

  /* Self-check unsigned wraparound: 0x00000010 - 0xFFFFFFF0 == 32 */
  g_wrap_test_delta  = (uint32_t)(0x00000010UL - 0xFFFFFFF0UL);

  /* Enable 8 KB 2-way ICACHE hardware hit/miss monitors */
  s_p_icache = mx_icache_gethandle();
  if (s_p_icache != NULL)
  {
    (void)HAL_ICACHE_ResetMonitors(s_p_icache, HAL_ICACHE_MONITOR_ALL);
    (void)HAL_ICACHE_EnableMonitors(s_p_icache, HAL_ICACHE_MONITOR_ALL);
  }

  /* Run one startup compute benchmark to observe SysTick timing and ICACHE hit ratio */
  tick_start         = HAL_GetTick();
  is_prime           = Prime(NUMBER);
  ProcessingDuration = (uint32_t)(HAL_GetTick() - tick_start);

  if (s_p_icache != NULL)
  {
    g_icache_hit_count  = HAL_ICACHE_GetMonitorHitValue(s_p_icache);
    g_icache_miss_count = HAL_ICACHE_GetMonitorMissValue(s_p_icache);
  }

  if (is_prime == 0U)
  {
    return EXEC_STATUS_ERROR;
  }

  uint32_t anchor      = HAL_GetTick();
  s_last_fast_ms       = anchor;
  s_last_led_ms        = anchor;
  s_last_telemetry_ms  = anchor;

  PRINTF("[INFO] SYSCLK=%" PRIu32 " Hz, WS=%" PRIu32 ", LOAD=%" PRIu32 ", Prime=%" PRIu32 " ms\n",
         g_sysclk_hz, g_flash_latency_ws, g_systick_load_val, ProcessingDuration);

  return EXEC_STATUS_INIT_OK;
} /* end app_init */


/** ########## Step 2 ##########
  * Non-blocking cooperative scheduler: 100 ms fast tick, 500 ms LD1 (PG3) toggle, 1000 ms ICACHE snapshot.
  */
app_status_t app_process(void)
{
  uint32_t now = HAL_GetTick();

  if (is_period_elapsed(now, s_last_fast_ms, TASK_FAST_PERIOD_MS) != 0U)
  {
    s_last_fast_ms += TASK_FAST_PERIOD_MS;
    g_fast_tick_count++;
  }

  if (is_period_elapsed(now, s_last_led_ms, TASK_LED_PERIOD_MS) != 0U)
  {
    GPIO_TypeDef *p_gpiog = HAL_GPIO_GetLLInstance(PG3_PORT);

    s_last_led_ms += TASK_LED_PERIOD_MS;
    HAL_GPIO_TogglePin(PG3_PORT, PG3_PIN);
    g_led_toggle_count++;
    g_pg3_odr_snapshot = ((p_gpiog->ODR & PG3_PIN) != 0U) ? 1U : 0U;
  }

  if (is_period_elapsed(now, s_last_telemetry_ms, TASK_TELEMETRY_PERIOD_MS) != 0U)
  {
    s_last_telemetry_ms += TASK_TELEMETRY_PERIOD_MS;
    g_uptime_sec++;
    if (s_p_icache != NULL)
    {
      g_icache_hit_count  = HAL_ICACHE_GetMonitorHitValue(s_p_icache);
      g_icache_miss_count = HAL_ICACHE_GetMonitorMissValue(s_p_icache);
    }
    PRINTF("[INFO] t=%" PRIu32 "s fast=%" PRIu32 " led=%" PRIu32 " hit=%" PRIu32 " miss=%" PRIu32 "\n",
           g_uptime_sec, g_fast_tick_count, g_led_toggle_count, g_icache_hit_count, g_icache_miss_count);
  }

  /* Sleep until the next 1 ms SysTick interrupt to avoid busy-spinning */
  __WFI();

  return EXEC_STATUS_OK;
} /* end app_process */


/** Application deinitialization
  */
app_status_t app_deinit(void)
{
  return EXEC_STATUS_OK;
} /* end app_deinit */


/** brief: Check whether a number is prime
  * n: number to be checked
  * ret: 1 number is prime, 0 otherwise.
  */
static uint8_t Prime(uint32_t n)
{
  uint8_t ret = 1;

  for (uint32_t i = 2; i <= n / 2; i++)
  {
    if (n % i == 0)
    {
      /* Not a prime number */
      ret = 0;
      break;
    }
  }

  return ret;
}
