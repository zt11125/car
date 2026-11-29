#ifndef __DHT11_H
#define __DHT11_H

#include "main.h"

typedef enum
{
    DHT11_WAITING = 0,
    DHT11_OK,
    DHT11_NO_RESPONSE,
    DHT11_RESPONSE_TIMEOUT,
    DHT11_DATA_TIMEOUT,
    DHT11_BAD_CHECKSUM
} DHT11_Status;


void DHT11_DelayUs(uint32_t us);
void DHT11_DWT_Init(void);

HAL_StatusTypeDef DHT11_Init(void);
void DHT11_Update(void);
DHT11_Status DHT11_GetStatus(void);
uint8_t DHT11_IsValid(void);
const uint8_t *DHT11_GetRawData(void);

float DHT11_GetTemperature(void);
float DHT11_GetHumidity(void);
uint8_t DHT11_IsOverTemp(void);

#endif
