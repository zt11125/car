#include "tim.h"

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

void MX_TIM1_Init(void)
{
    TIM_ClockConfigTypeDef clock = {0};
    TIM_MasterConfigTypeDef master = {0};

    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 71;
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = 999;
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    clock.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    master.MasterOutputTrigger = TIM_TRGO_RESET;
    master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIM_Base_Init(&htim1) != HAL_OK ||
        HAL_TIM_ConfigClockSource(&htim1, &clock) != HAL_OK ||
        HAL_TIMEx_MasterConfigSynchronization(&htim1, &master) != HAL_OK)
        Error_Handler();
}

void MX_TIM3_Init(void)
{
    TIM_OC_InitTypeDef pwm = {0};

    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 0;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 3599;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    pwm.OCMode = TIM_OCMODE_PWM1;
    pwm.OCPolarity = TIM_OCPOLARITY_HIGH;
    pwm.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_Init(&htim3) != HAL_OK ||
        HAL_TIM_PWM_ConfigChannel(&htim3, &pwm, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_ConfigChannel(&htim3, &pwm, TIM_CHANNEL_2) != HAL_OK)
        Error_Handler();
    HAL_TIM_MspPostInit(&htim3);
}

void MX_TIM4_Init(void)
{
    TIM_OC_InitTypeDef pwm = {0};

    htim4.Instance = TIM4;
    htim4.Init.Prescaler = 71;
    htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim4.Init.Period = 999;
    htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    pwm.OCMode = TIM_OCMODE_PWM1;
    pwm.OCPolarity = TIM_OCPOLARITY_LOW;
    pwm.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_Init(&htim4) != HAL_OK ||
        HAL_TIM_PWM_ConfigChannel(&htim4, &pwm, TIM_CHANNEL_3) != HAL_OK)
        Error_Handler();
    HAL_TIM_MspPostInit(&htim4);
}

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *timer)
{
    if (timer->Instance == TIM1)
    {
        __HAL_RCC_TIM1_CLK_ENABLE();
        HAL_NVIC_SetPriority(TIM1_UP_IRQn, 2U, 0U);
        HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
    }
}

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *timer)
{
    GPIO_InitTypeDef gpio = {0};
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    if (timer->Instance == TIM3)
    {
        __HAL_RCC_GPIOA_CLK_ENABLE();
        gpio.Pin = PWMA_Pin | PWMB_Pin;
        HAL_GPIO_Init(GPIOA, &gpio);
    }
    else if (timer->Instance == TIM4)
    {
        __HAL_RCC_GPIOB_CLK_ENABLE();
        gpio.Pin = LED_PWM_Pin;
        HAL_GPIO_Init(LED_PWM_GPIO_Port, &gpio);
    }
}

void HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef *timer)
{
    if (timer->Instance == TIM1)
    {
        HAL_NVIC_DisableIRQ(TIM1_UP_IRQn);
        __HAL_RCC_TIM1_CLK_DISABLE();
    }
}

void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *timer)
{
    if (timer->Instance == TIM3)
        __HAL_RCC_TIM3_CLK_ENABLE();
    else if (timer->Instance == TIM4)
        __HAL_RCC_TIM4_CLK_ENABLE();
}

void HAL_TIM_PWM_MspDeInit(TIM_HandleTypeDef *timer)
{
    if (timer->Instance == TIM3)
    {
        HAL_GPIO_DeInit(GPIOA, PWMA_Pin | PWMB_Pin);
        __HAL_RCC_TIM3_CLK_DISABLE();
    }
    else if (timer->Instance == TIM4)
    {
        HAL_GPIO_DeInit(LED_PWM_GPIO_Port, LED_PWM_Pin);
        __HAL_RCC_TIM4_CLK_DISABLE();
    }
}
