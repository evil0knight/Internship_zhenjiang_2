/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file tim.h
 *
 * @author YA | R&D Dept. | Fangzhou Technology
 *
 * @brief Declare the motor PWM timer initialization interfaces.
 *
 * @version V1.0 2026-07-21
 *
 *****************************************************************************/

#ifndef __TIM_H__
#define __TIM_H__

//******************************** Includes *********************************//

#include "main.h"

//******************************** Includes *********************************//

//******************************** Declaring ********************************//

extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

/**
 * @brief Initialize TIM3 for four motor PWM outputs.
 * @param[in] None.
 * @param[out] None.
 * @return None.
 */
void MX_TIM3_Init(void);

/**
 * @brief Initialize TIM4 for four motor PWM outputs.
 * @param[in] None.
 * @param[out] None.
 * @return None.
 */
void MX_TIM4_Init(void);

/**
 * @brief Configure motor PWM GPIO alternate functions.
 * @param[in,out] p_timer Timer handle being initialized.
 * @param[out] None.
 * @return None.
 */
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *p_timer);

//******************************** Declaring ********************************//

#endif /* __TIM_H__ */
