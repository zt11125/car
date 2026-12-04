#ifndef __LT_SENSOR_H
#define __LT_SENSOR_H
#include "gpio.h"
#include <stdbool.h>

#define LT_SENSOR_COUNT 8U

void LT_Sensor_Get(uint16_t Data[]);
void LT_Sensor_Tick(void);
bool LT_Sensor_Ready(void);
void LT_Sensor_GetRaw(uint16_t Data[]);
void LT_Sensor_Calibrate(const volatile uint16_t Data[]);
bool LT_Sensor_Calibrating(void);
const char *LT_Sensor_CalibrationMessage(void);
void LT_Sensor_CalibrationReset(void);

#endif
