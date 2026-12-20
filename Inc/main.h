/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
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
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32g4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define USR_LED1_Pin GPIO_PIN_13
#define USR_LED1_GPIO_Port GPIOC
#define S1_FBK_Pin GPIO_PIN_0
#define S1_FBK_GPIO_Port GPIOC
#define S2_FBK_Pin GPIO_PIN_1
#define S2_FBK_GPIO_Port GPIOC
#define S3_FBK_Pin GPIO_PIN_2
#define S3_FBK_GPIO_Port GPIOC
#define S4_FBK_Pin GPIO_PIN_3
#define S4_FBK_GPIO_Port GPIOC
#define S5_FBK_Pin GPIO_PIN_0
#define S5_FBK_GPIO_Port GPIOA
#define S6_FBK_Pin GPIO_PIN_1
#define S6_FBK_GPIO_Port GPIOA
#define S7_FBK_Pin GPIO_PIN_2
#define S7_FBK_GPIO_Port GPIOA
#define S8_FBK_Pin GPIO_PIN_3
#define S8_FBK_GPIO_Port GPIOA
#define WADC_DRDY_Pin GPIO_PIN_4
#define WADC_DRDY_GPIO_Port GPIOC
#define USR_LED2_Pin GPIO_PIN_5
#define USR_LED2_GPIO_Port GPIOC
#define BATT_ADC_Pin GPIO_PIN_0
#define BATT_ADC_GPIO_Port GPIOB
#define WADC_CS_Pin GPIO_PIN_12
#define WADC_CS_GPIO_Port GPIOB
#define WADC_SCLK_Pin GPIO_PIN_13
#define WADC_SCLK_GPIO_Port GPIOB
#define WADC_DOUT_DRDY_Pin GPIO_PIN_14
#define WADC_DOUT_DRDY_GPIO_Port GPIOB
#define WADC_DIN_Pin GPIO_PIN_15
#define WADC_DIN_GPIO_Port GPIOB
#define S1_PWM_Pin GPIO_PIN_6
#define S1_PWM_GPIO_Port GPIOC
#define S2_PWM_Pin GPIO_PIN_7
#define S2_PWM_GPIO_Port GPIOC
#define S3_PWM_Pin GPIO_PIN_8
#define S3_PWM_GPIO_Port GPIOC
#define S4_PWM_Pin GPIO_PIN_9
#define S4_PWM_GPIO_Port GPIOC
#define S5_PWM_Pin GPIO_PIN_8
#define S5_PWM_GPIO_Port GPIOA
#define S6_PWM_Pin GPIO_PIN_9
#define S6_PWM_GPIO_Port GPIOA
#define S7_PWM_Pin GPIO_PIN_10
#define S7_PWM_GPIO_Port GPIOA
#define S8_PWM_Pin GPIO_PIN_11
#define S8_PWM_GPIO_Port GPIOA
#define IMU_SCL_Pin GPIO_PIN_15
#define IMU_SCL_GPIO_Port GPIOA
#define USEN_ECHO_Pin GPIO_PIN_3
#define USEN_ECHO_GPIO_Port GPIOB
#define USEN_COMP_TRIG_Pin GPIO_PIN_6
#define USEN_COMP_TRIG_GPIO_Port GPIOB
#define IMU_INT1_Pin GPIO_PIN_7
#define IMU_INT1_GPIO_Port GPIOB
#define IMU_SDA_Pin GPIO_PIN_9
#define IMU_SDA_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
