/**
  ******************************************************************************
  * file           : example.c
  * brief          : GPIO EXTI detection with HAL API
  ******************************************************************************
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

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* G5 #03: B1 (PC13) has no hardware debounce capacitor (UM3659); apply 50 ms guard window */
#define BTN_DEBOUNCE_GUARD_MS 50U

/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
hal_exti_handle_t *pEXTI; /* pointer referencing the EXTI handle from the generated code */

/* G5 #03: volatile variables for ISR-to-main handoff and debugger Watch cross-check */
volatile uint8_t  g_btn_event_flag     = 0U;
volatile uint32_t g_exti_raw_irq_count = 0U;
volatile uint32_t g_btn_valid_count    = 0U;
volatile uint32_t g_last_valid_tick    = 0U;
volatile uint32_t g_pc13_idr_snapshot  = 0U;
volatile uint32_t g_pg3_odr_snapshot   = 0U;
volatile uint32_t g_exti_rpr1_in_cb    = 0U;

/* Private functions prototype -----------------------------------------------*/
static void UserDetectedExtiCallback(hal_exti_handle_t *hexti, hal_exti_trigger_t trigger);

/** ########## Step 1 ##########
  * Configures PC13/PG3 and EXTI13, registers callback, and enables EXTI13 interrupt.
  */
app_status_t app_init(void)
{
  app_status_t return_status = EXEC_STATUS_ERROR;

  if (mx_example_exti_trigger_init() != SYSTEM_OK)
  {
    return EXEC_STATUS_ERROR;
  }

  pEXTI = mx_example_exti_trigger_gethandle();

  if (pEXTI != NULL)
  {
    if ((HAL_EXTI_RegisterTriggerCallback(pEXTI, &UserDetectedExtiCallback) == HAL_OK) &&
        (HAL_EXTI_Enable(pEXTI, HAL_EXTI_MODE_INTERRUPT) == HAL_OK))
    {
      PRINTF("[INFO] Step 1: EXTI13 (PC13) & LED (PG3) ready.\n");
      return_status = EXEC_STATUS_INIT_OK;
    }
  }

  return return_status;
} /* end app_init */


/** ########## Step 2 ##########
  * Sleeps with WFI until EXTI13 sets g_btn_event_flag, then debounces and toggles PG3 (LD1).
  */
app_status_t app_process(void)
{
  while (g_btn_event_flag == 0U)
  {
    __WFI();
  }

  g_btn_event_flag = 0U;

  uint32_t now = HAL_GetTick();
  if ((g_btn_valid_count == 0U) || ((now - g_last_valid_tick) >= BTN_DEBOUNCE_GUARD_MS))
  {
    GPIO_TypeDef *p_gpiog = HAL_GPIO_GetLLInstance(PG3_PORT);

    g_last_valid_tick = now;
    g_btn_valid_count++;
    HAL_GPIO_TogglePin(PG3_PORT, PG3_PIN);
    g_pg3_odr_snapshot = ((p_gpiog->ODR & PG3_PIN) != 0U) ? 1U : 0U;
    PRINTF("[INFO] B1 valid press #%" PRIu32 " (raw IRQ=%" PRIu32 "), PG3 ODR=%" PRIu32 "\n",
           g_btn_valid_count, g_exti_raw_irq_count, g_pg3_odr_snapshot);
  }

  return EXEC_STATUS_OK;
} /* end app_process */


/** ########## Step 3 ##########
  * Lightweight EXTI13 callback: never call HAL_Delay() here (EXTI13 prio 0 > SysTick prio 15).
  */
static void UserDetectedExtiCallback(hal_exti_handle_t *hexti, hal_exti_trigger_t trigger)
{
  STM32_UNUSED(hexti);
  STM32_UNUSED(trigger);

  g_exti_raw_irq_count++;
  g_pc13_idr_snapshot = LL_GPIO_IsInputPinSet(GPIOC, LL_GPIO_PIN_13);
  /* HAL_EXTI_IRQHandler() clears EXTI_RPR1.RPIF13 (W1C) before calling this callback -> reads 0 */
  g_exti_rpr1_in_cb   = LL_EXTI_IsActiveRisingFlag_0_31(LL_EXTI_LINE_13);
  g_btn_event_flag    = 1U;
}


/** ########## Step 4 ##########
  * Deinitializes the GPIO before leaving the scenario.
  */
app_status_t app_deinit(void)
{
  /* Stop the EXTI mode for the selected EXTI line */
  HAL_EXTI_Disable(pEXTI);

  PRINTF("[INFO] Step 4: Device deinitialization COMPLETED.\n");

  return EXEC_STATUS_OK;
} /* end app_deinit */
