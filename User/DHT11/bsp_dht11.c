#include "bsp_dht11.h"

static uint32_t cycles_per_us = 72;
static float temperature = 0.0;
static float humidity = 0.0;
static uint32_t last_read_tick = 0;
static DHT11_Status read_status = DHT11_WAITING;
static uint8_t raw_data[5];


void DHT11_DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    cycles_per_us = SystemCoreClock / 1000000U;
    if (cycles_per_us == 0U)
    {
        cycles_per_us = 1U;
    }
}

void DHT11_DelayUs(uint32_t us)
{
    uint32_t start;
    uint32_t ticks;

    start = DWT->CYCCNT;
    ticks = us * cycles_per_us;

    while ((DWT->CYCCNT - start) < ticks)
    {
    }
}
/*微妙级延时*/

static void DHT11_SetOutput(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    GPIO_InitStruct.Pin = DHT11_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(DHT11_GPIO_Port, &GPIO_InitStruct);
}

static void DHT11_SetInput(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    GPIO_InitStruct.Pin = DHT11_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(DHT11_GPIO_Port, &GPIO_InitStruct);
}

static uint8_t DHT11_WaitLevel(GPIO_PinState level)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t timeout = 120U * cycles_per_us;

    while (HAL_GPIO_ReadPin(DHT11_GPIO_Port, DHT11_Pin) != level)
    {
        if ((DWT->CYCCNT - start) >= timeout)
        {
            return 0;
        }
    }

    return 1;
}

static uint8_t DHT11_Rec_Byte(uint8_t *value)
{
    uint8_t i;
    uint8_t data = 0;

    for (i = 0; i < 8; i++)
    {
        if (!DHT11_WaitLevel(GPIO_PIN_SET))
        {
            return 0;
        }

        DHT11_DelayUs(40);
        data <<= 1;
        if (HAL_GPIO_ReadPin(DHT11_GPIO_Port, DHT11_Pin) == GPIO_PIN_SET)
        {
            data |= 1U;
        }

        if (!DHT11_WaitLevel(GPIO_PIN_RESET))
        {
            return 0;
        }
    }

    *value = data;
    return 1;
}

static DHT11_Status DHT11_ReadData(uint8_t data[5])
{
    uint8_t i;
    uint32_t primask;
    DHT11_Status status;

    DHT11_SetOutput();
    HAL_GPIO_WritePin(DHT11_GPIO_Port, DHT11_Pin, GPIO_PIN_RESET);
    HAL_Delay(20);

    primask = __get_PRIMASK();
    __disable_irq();

    HAL_GPIO_WritePin(DHT11_GPIO_Port, DHT11_Pin, GPIO_PIN_SET);
    DHT11_SetInput();

    if (!DHT11_WaitLevel(GPIO_PIN_RESET))
    {
        status = DHT11_NO_RESPONSE;
        goto done;
    }

    if (!DHT11_WaitLevel(GPIO_PIN_SET) || !DHT11_WaitLevel(GPIO_PIN_RESET))
    {
        status = DHT11_RESPONSE_TIMEOUT;
        goto done;
    }

    for (i = 0; i < 5; i++)
    {
        if (!DHT11_Rec_Byte(&data[i]))
        {
            status = DHT11_DATA_TIMEOUT;
            goto done;
        }
    }

    status = ((uint8_t)(data[0] + data[1] + data[2] + data[3]) == data[4])
        ? DHT11_OK : DHT11_BAD_CHECKSUM;

done:
    __set_PRIMASK(primask);
    return status;
}

HAL_StatusTypeDef DHT11_Init(void)
{
    DHT11_SetInput();
    DHT11_DWT_Init();

    temperature = 0.0f;
    humidity = 0.0f;
    read_status = DHT11_WAITING;
    last_read_tick = HAL_GetTick();

    return HAL_OK;
}


void DHT11_Update(void)
{
    uint32_t now;

    now = HAL_GetTick();

    if ((uint32_t)(now - last_read_tick) < 3000U)
    {
        return;
    }

    last_read_tick = now;
    read_status = DHT11_ReadData(raw_data);
    if (read_status != DHT11_OK)
    {
        return;
    }

    humidity = (float)raw_data[0] + (float)raw_data[1] * 0.1f;
    temperature = (float)raw_data[2] + (float)(raw_data[3] & 0x7FU) * 0.1f;
    if ((raw_data[3] & 0x80U) != 0U)
    {
        temperature = -temperature;
    }
}

DHT11_Status DHT11_GetStatus(void)
{
    return read_status;
}

const uint8_t *DHT11_GetRawData(void)
{
    return raw_data;
}

uint8_t DHT11_IsValid(void)
{
    return read_status == DHT11_OK;
}

float DHT11_GetTemperature(void)
{
    return temperature;
}

float DHT11_GetHumidity(void)
{
    return humidity;
}

uint8_t DHT11_IsOverTemp(void)
{
    if (!DHT11_IsValid())
    {
        return 0;
    }
    return (temperature >= 40) ? 1 : 0;
}




