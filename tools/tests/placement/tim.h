#pragma once
#include "main.h"
typedef struct { uint32_t pulse[4]; } TIM_HandleTypeDef;
static TIM_HandleTypeDef htim4, htim15;
enum { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4, HAL_OK = 0 };
#define HAL_TIM_PWM_Start(t,c) (HAL_OK)
#define HAL_TIM_PWM_Stop(t,c) ((void)0)
#define __HAL_TIM_SET_COMPARE(t,c,v) ((t)->pulse[c] = (v))
