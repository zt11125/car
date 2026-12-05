#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

/* Motor output and steering correction use PWM duty percentages. */
#define STANDARD_DUTY       30
#define STRAIGHT_DUTY_MAX          60
#define SPEED_RAGE          35.0f   // 左右轮 PWM 差值上限
#define LINE_LOST_DUTY       16
#define LEFT_DUTY_TRIM          5
#define RIGHT_DUTY_TRIM        5
#define LEFT_MOTOR_REVERSED  0
#define RIGHT_MOTOR_REVERSED 0
#define START_RAMP_MS    250U
#define LINE_LOST_TIMEOUT_MS     10000

#define GRAY_DEFAULT_BLACK_HIGH 1
#define GRAY_X1_ON_RIGHT        0

#define ADC_REFERENCE_MV 3300U //参考电压

#define TEMP_NTC_BETA_K     3095
#define TEMP_NTC_R25_OHM 10000
#define TEMP_PULLUP_OHM  10000

#define LINE_LOOP_MS 10U //循迹计算间隔
#define DISPLAY_MS 200U

typedef enum
{
	ST_STAIGHT=1,//直行
	ST_CIRCLE,   //圆环
	ST_SQUARE,   //方形
	ST_OVAL,     //椭圆
	ST_STAR,     //五角星
	ST_FIXED,    //定距
	ST_FAULT     //故障
} CarState_t;

#endif
