#include "iwdg.h"

IWDG_HandleTypeDef hiwdg;

void MX_IWDG_Init(void)
{
    hiwdg.Instance = IWDG;
    hiwdg.Init.Prescaler = IWDG_PRESCALER_64;
    hiwdg.Init.Reload = 374U; /* 600 ms at the nominal 40 kHz LSI. */
    if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
        Error_Handler();
}
