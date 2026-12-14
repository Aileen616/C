#pragma once
#include "main.h"
typedef struct { uint32_t CR1, CCER, BDTR; } TIM_TypeDef;
typedef struct { uint32_t pulse[4]; TIM_TypeDef *Instance; } TIM_HandleTypeDef;
enum { TIM_CR1_CEN = 1, TIM_CCER_CC2E = 1 << 4, TIM_BDTR_MOE = 1 << 15 };
extern TIM_HandleTypeDef htim4, htim15;
enum { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4, HAL_OK = 0 };
#define HAL_TIM_PWM_Start(t,c) (HAL_OK)
#define HAL_TIM_PWM_Stop(t,c) ((void)0)
#define __HAL_TIM_SET_COMPARE(t,c,v) ((t)->pulse[c] = (v))
#define __HAL_TIM_GET_COMPARE(t,c) ((t)->pulse[c])
