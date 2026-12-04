#include "adc.h"

ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

/* USER CODE BEGIN 0 */
static volatile uint16_t adc_value __attribute__((aligned(4)));
static volatile bool adc_complete;
static volatile bool adc_error;
/* USER CODE END 0 */

void MX_ADC1_Init(void)
{
    ADC_ChannelConfTypeDef channel = {0};

    hadc1.Instance = ADC1;
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 1U;
    if (HAL_ADC_Init(&hadc1) != HAL_OK)
        Error_Handler();

    channel.SamplingTime = ADC_SAMPLETIME_71CYCLES_5;
    channel.Channel = ADC_CHANNEL_1;
    channel.Rank = ADC_REGULAR_RANK_1;
    if (HAL_ADC_ConfigChannel(&hadc1, &channel) != HAL_OK)
        Error_Handler();
}

void HAL_ADC_MspInit(ADC_HandleTypeDef *adc)
{
    if (adc->Instance != ADC1)
        return;

    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = TEMP_Pin;
    gpio.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(TEMP_GPIO_Port, &gpio);

    hdma_adc1.Instance = DMA1_Channel1;
    hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode = DMA_NORMAL;
    hdma_adc1.Init.Priority = DMA_PRIORITY_LOW;
    if (HAL_DMA_Init(&hdma_adc1) != HAL_OK)
        Error_Handler();
    __HAL_LINKDMA(adc, DMA_Handle, hdma_adc1);
}

void HAL_ADC_MspDeInit(ADC_HandleTypeDef *adc)
{
    if (adc->Instance == ADC1)
    {
        __HAL_RCC_ADC1_CLK_DISABLE();
        HAL_GPIO_DeInit(TEMP_GPIO_Port, TEMP_Pin);
        HAL_DMA_DeInit(adc->DMA_Handle);
    }
}

/* USER CODE BEGIN 1 */
static HAL_StatusTypeDef start_temperature_conversion(void)
{
    adc_complete = false;
    HAL_StatusTypeDef result = HAL_ADC_Start_DMA(&hadc1, (uint32_t *)&adc_value, 1U);
    if (result != HAL_OK)
        adc_error = true;
    return result;
}

HAL_StatusTypeDef ADC1_StartTemperature(void)
{
    HAL_StatusTypeDef result = HAL_ADCEx_Calibration_Start(&hadc1);
    if (result != HAL_OK)
    {
        adc_error = true;
        return result;
    }
    return start_temperature_conversion();
}

bool ADC1_ReadTemperature(uint16_t *sample)
{
    if (!adc_complete || adc_error)
    {
        adc_error = true;
        return false;
    }

    *sample = adc_value;
    return start_temperature_conversion() == HAL_OK;
}

bool ADC1_HasError(void)
{
    return adc_error;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *adc)
{
    if (adc == &hadc1)
        adc_complete = true;
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *adc)
{
    if (adc == &hadc1)
        adc_error = true;
}
/* USER CODE END 1 */
