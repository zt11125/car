#include "gpio.h"

void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOB, AIN1_Pin | AIN2_Pin | BIN1_Pin | BIN2_Pin | STBY_Pin, GPIO_PIN_RESET);
    /* The existing active buzzer module is low-triggered. */
    HAL_GPIO_WritePin(BUZ_GPIO_Port, BUZ_Pin, GPIO_PIN_SET);

    gpio.Pin = AIN1_Pin | AIN2_Pin | BIN1_Pin | BIN2_Pin | STBY_Pin | BUZ_Pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin = KEY_START_Pin | KEY_MODE_Pin | KEY_DIST_Pin;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* J_S4 is the module OUT. A disconnected input reads low. */
    gpio.Pin = GRAY4_Pin;
    gpio.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GRAY4_GPIO_Port, &gpio);

    /* J_S1, J_S2 and J_S3 select AD0, AD1 and AD2. */
    gpio.Pin = GRAY1_Pin | GRAY2_Pin | GRAY3_Pin;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_WritePin(GPIOA, gpio.Pin, GPIO_PIN_RESET);
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin = KEY_STOP_Pin;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(KEY_STOP_GPIO_Port, &gpio);
}
