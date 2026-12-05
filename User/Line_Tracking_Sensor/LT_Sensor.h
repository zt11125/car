#ifndef __LT_SENSOR_H
#define __LT_SENSOR_H
#include "gpio.h"
#include <stdbool.h>

#define LT_SENSOR_COUNT 8U

void LT_Sensor_Get(uint16_t Data[]);
void LT_Sensor_Tick(void);
bool LT_Sensor_Ready(void);

#endif
