/**
  ******************************************************************************
  * file           : example.c
  * brief          : example program body (GPIO toggle with HAL API)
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
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* G5 #02: observable variables for debugger Watch vs GPIOG->ODR register cross-check */
volatile uint32_t g_toggle_count = 0U;
volatile uint32_t g_pg3_odr_snapshot = 0U;
/* Private functions prototype -----------------------------------------------*/

/** ########## Step 1 ##########
  * The applicative code initializes the GPIO.
  */
app_status_t app_init(void)
{
  app_status_t return_status = EXEC_STATUS_ERROR;

  if (mx_example_gpio_init() == SYSTEM_OK)
  {
    return_status = EXEC_STATUS_INIT_OK;
  }

  return return_status;
} /* end app_init */


/** ########## Step 2 ##########
  * Toggles the GPIO state.
  */
app_status_t app_process(void)
{
  GPIO_TypeDef *p_gpio = HAL_GPIO_GetLLInstance(MX_EXAMPLE_GPIO_PORT);

  HAL_GPIO_TogglePin(MX_EXAMPLE_GPIO_PORT, MX_EXAMPLE_GPIO_PIN);
  g_toggle_count++;
  g_pg3_odr_snapshot = ((p_gpio->ODR & MX_EXAMPLE_GPIO_PIN) != 0U) ? 1U : 0U;
  return EXEC_STATUS_OK;
} /* end app_process */


app_status_t app_deinit(void)
{
  /** This API is not used in this example (infinite loop).
    * It is optimized out by the toolchain.
    */
  return EXEC_STATUS_ERROR;
} /* end app_deinit */
