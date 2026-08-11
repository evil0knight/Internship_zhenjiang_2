/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file tim.c
 *
 * @author YA | R&D Dept. | Fangzhou Technology
 *
 * @brief Implement the motor PWM timer initialization.
 *
 * @version V1.0 2026-07-21
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "tim.h"

//******************************** Includes *********************************//

//******************************** Defines **********************************//

#define MOTOR_TIMER_PRESCALER          49U
#define MOTOR_TIMER_PERIOD             19999U
#define MOTOR_TIMER_NEUTRAL_COMPARE    1500U

//******************************** Defines **********************************//

//******************************** Variables ********************************//

TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

//******************************** Variables ********************************//

//******************************** Functions ********************************//

static void motor_timer_init(
    TIM_HandleTypeDef *p_timer,
    TIM_TypeDef *p_instance);

//******************************** Functions ********************************//

//******************************** Functions ********************************//

/**
 * @brief Configure one four-channel timer for motor PWM output.
 * @param[in,out] p_timer Timer handle to initialize.
 * @param[in] p_instance Timer peripheral instance.
 * @param[out] None.
 * @return None.
 */
static void motor_timer_init(
    TIM_HandleTypeDef *p_timer,
    TIM_TypeDef *p_instance)
{
    TIM_MasterConfigTypeDef master_config = {0};
    TIM_OC_InitTypeDef output_config = {0};

    p_timer->Instance = p_instance;
    p_timer->Init.Prescaler = MOTOR_TIMER_PRESCALER;
    p_timer->Init.CounterMode = TIM_COUNTERMODE_UP;
    p_timer->Init.Period = MOTOR_TIMER_PERIOD;
    p_timer->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    p_timer->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_PWM_Init(p_timer) != HAL_OK)
    {
        Error_Handler();
    }

    master_config.MasterOutputTrigger = TIM_TRGO_RESET;
    master_config.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(
        p_timer,
        &master_config) != HAL_OK)
    {
        Error_Handler();
    }

    output_config.OCMode = TIM_OCMODE_PWM1;
    output_config.Pulse = MOTOR_TIMER_NEUTRAL_COMPARE;
    output_config.OCPolarity = TIM_OCPOLARITY_HIGH;
    output_config.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(
        p_timer,
        &output_config,
        TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_TIM_PWM_ConfigChannel(
        p_timer,
        &output_config,
        TIM_CHANNEL_2) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_TIM_PWM_ConfigChannel(
        p_timer,
        &output_config,
        TIM_CHANNEL_3) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_TIM_PWM_ConfigChannel(
        p_timer,
        &output_config,
        TIM_CHANNEL_4) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_TIM_MspPostInit(p_timer);
}

/**
 * @brief Initialize TIM3 for four motor PWM outputs.
 * @param[in] None.
 * @param[out] None.
 * @return None.
 */
void MX_TIM3_Init(void)
{
    motor_timer_init(&htim3, TIM3);
}

/**
 * @brief Initialize TIM4 for four motor PWM outputs.
 * @param[in] None.
 * @param[out] None.
 * @return None.
 */
void MX_TIM4_Init(void)
{
    motor_timer_init(&htim4, TIM4);
}

/**
 * @brief Enable one motor PWM timer clock.
 * @param[in,out] p_timer Timer handle being initialized.
 * @param[out] None.
 * @return None.
 */
void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *p_timer)
{
    if (p_timer->Instance == TIM3)
    {
        __HAL_RCC_TIM3_CLK_ENABLE();
    }
    else if (p_timer->Instance == TIM4)
    {
        __HAL_RCC_TIM4_CLK_ENABLE();
    }
}

/**
 * @brief Configure motor PWM GPIO alternate functions.
 * @param[in,out] p_timer Timer handle being initialized.
 * @param[out] None.
 * @return None.
 */
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *p_timer)
{
    GPIO_InitTypeDef gpio_config = {0};

    if (p_timer->Instance == TIM3)
    {
        __HAL_RCC_GPIOA_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();

        gpio_config.Pin = GPIO_PIN_6 | GPIO_PIN_7;
        gpio_config.Mode = GPIO_MODE_AF_PP;
        gpio_config.Pull = GPIO_NOPULL;
        gpio_config.Speed = GPIO_SPEED_FREQ_LOW;
        gpio_config.Alternate = GPIO_AF2_TIM3;
        HAL_GPIO_Init(GPIOA, &gpio_config);

        gpio_config.Pin = GPIO_PIN_0 | GPIO_PIN_1;
        HAL_GPIO_Init(GPIOB, &gpio_config);
    }
    else if (p_timer->Instance == TIM4)
    {
        __HAL_RCC_GPIOD_CLK_ENABLE();

        gpio_config.Pin = GPIO_PIN_12 | GPIO_PIN_13 |
                          GPIO_PIN_14 | GPIO_PIN_15;
        gpio_config.Mode = GPIO_MODE_AF_PP;
        gpio_config.Pull = GPIO_NOPULL;
        gpio_config.Speed = GPIO_SPEED_FREQ_LOW;
        gpio_config.Alternate = GPIO_AF2_TIM4;
        HAL_GPIO_Init(GPIOD, &gpio_config);
    }
}

/**
 * @brief Disable one motor PWM timer clock.
 * @param[in,out] p_timer Timer handle being deinitialized.
 * @param[out] None.
 * @return None.
 */
void HAL_TIM_PWM_MspDeInit(TIM_HandleTypeDef *p_timer)
{
    if (p_timer->Instance == TIM3)
    {
        __HAL_RCC_TIM3_CLK_DISABLE();
    }
    else if (p_timer->Instance == TIM4)
    {
        __HAL_RCC_TIM4_CLK_DISABLE();
    }
}

//******************************** Functions ********************************//
