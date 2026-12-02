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
#include "stm32h7xx_hal.h"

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

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define AIN1_1_Pin GPIO_PIN_3
#define AIN1_1_GPIO_Port GPIOE
#define AIN2_1_Pin GPIO_PIN_4
#define AIN2_1_GPIO_Port GPIOE
#define IMU_MISO_Pin GPIO_PIN_5
#define IMU_MISO_GPIO_Port GPIOE
#define IMU_MOSI_Pin GPIO_PIN_6
#define IMU_MOSI_GPIO_Port GPIOE
#define IMU_CS_G_Pin GPIO_PIN_0
#define IMU_CS_G_GPIO_Port GPIOC
#define BIN2_1_Pin GPIO_PIN_1
#define BIN2_1_GPIO_Port GPIOC
#define TIMA_LB_Pin GPIO_PIN_0
#define TIMA_LB_GPIO_Port GPIOA
#define TIMB_LB_Pin GPIO_PIN_1
#define TIMB_LB_GPIO_Port GPIOA
#define IMU_CS_A_Pin GPIO_PIN_4
#define IMU_CS_A_GPIO_Port GPIOA
#define AIN1_2_Pin GPIO_PIN_5
#define AIN1_2_GPIO_Port GPIOA
#define PWMA_1_Pin GPIO_PIN_6
#define PWMA_1_GPIO_Port GPIOA
#define PWMB_1_Pin GPIO_PIN_7
#define PWMB_1_GPIO_Port GPIOA
#define AIN2_2_Pin GPIO_PIN_4
#define AIN2_2_GPIO_Port GPIOC
#define BIN1_2_Pin GPIO_PIN_5
#define BIN1_2_GPIO_Port GPIOC
#define PWMA_2_Pin GPIO_PIN_0
#define PWMA_2_GPIO_Port GPIOB
#define PWMB_2_Pin GPIO_PIN_1
#define PWMB_2_GPIO_Port GPIOB
#define BIN1_1_Pin GPIO_PIN_10
#define BIN1_1_GPIO_Port GPIOE
#define TIMB_RF_Pin GPIO_PIN_11
#define TIMB_RF_GPIO_Port GPIOE
#define IMU_SCK_Pin GPIO_PIN_12
#define IMU_SCK_GPIO_Port GPIOE
#define BIN2_2_Pin GPIO_PIN_10
#define BIN2_2_GPIO_Port GPIOD
#define TIMA_RB_Pin GPIO_PIN_6
#define TIMA_RB_GPIO_Port GPIOC
#define TIMB_RB_Pin GPIO_PIN_7
#define TIMB_RB_GPIO_Port GPIOC
#define TIMA_RF_Pin GPIO_PIN_8
#define TIMA_RF_GPIO_Port GPIOA
#define TIMA_LF_Pin GPIO_PIN_15
#define TIMA_LF_GPIO_Port GPIOA
#define IMU_INT3_Pin GPIO_PIN_4
#define IMU_INT3_GPIO_Port GPIOD
#define IMU_INT3_EXTI_IRQn EXTI4_IRQn
#define BT_MOD_RX_Pin GPIO_PIN_5
#define BT_MOD_RX_GPIO_Port GPIOD
#define BT_MOD_TX_Pin GPIO_PIN_6
#define BT_MOD_TX_GPIO_Port GPIOD
#define TIMB_LF_Pin GPIO_PIN_3
#define TIMB_LF_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
#define TRACK_MOD_TX_Pin GPIO_PIN_7
#define TRACK_MOD_TX_GPIO_Port GPIOE
#define TRACK_MOD_RX_Pin GPIO_PIN_8
#define TRACK_MOD_RX_GPIO_Port GPIOE
#define LCD_MOD_TX_Pin GPIO_PIN_0
#define LCD_MOD_TX_GPIO_Port GPIOE
#define LCD_MOD_RX_Pin GPIO_PIN_1
#define LCD_MOD_RX_GPIO_Port GPIOE

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
