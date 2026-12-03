#define SPEED_V100              23.0f     
#define SPEED_FULL              50.0f     //速度满量程
#define SPEED_SCALE             (SPEED_FULL / SPEED_V100)

#define STANDARD_SPEED          20.0      //巡航目标
// #define STRAIGHT_SYNC_GAIN       0.10f    //每个脉冲差对应的目标差速
// #define STRAIGHT_SYNC_MAX_PULSES 60       //直行纠偏累计脉冲差上限
// #define STRAIGHT_START_DUTY      35       //直行起步固定占空比（%）
#define STRAIGHT_DUTY_MAX        45       //直行 PWM 占空比上限（%）
// #define STRAIGHT_ENCODER_TIMEOUT_MS 100   //启动后连续无前进脉冲的停车时间
#define RIGHT_ENCODER_DIRECTION_PULSES 8  //启动时确认右轮编码器方向所需的净脉冲
#define SPEED_RAGE              22.0      //差速上限
#define FIXED_PULSES_PER_METER   7000     //每米脉冲
#define FIXED_MIN_SPEED         (2.0f * SPEED_SCALE) //末端最低速度，原 2 counts/5ms

#define SPEED_CH1_KP            0.72f  // TIM2 CH1 驱动实车右轮
#define SPEED_CH2_KP            0.65f  // TIM2 CH2 驱动实车左轮
#define SPEED_KI                0.0065f
#define SPEED_KD                0.0f
// #define SPEED_OUT_MIN           (-30)

#define START_RAMP_MS              250   //启动时目标速度从零渐增
#define RUN_TIMEOUT_MS          20000    //超时
#define LAP_PULSE_CIRCLE   1000000       //目标脉冲们
#define LAP_PULSE_SQUARE   1000000
#define LAP_PULSE_OVAL     1000000
#define LAP_PULSE_STAR    1000000
#define LINE_LOST_TIMEOUT_MS 1000

// #define SPEED_INT_BAND  4           //误差控制

typedef enum {
		ST_STAIGHT=1,			//直行  
    ST_CIRCLE,        //圆环
    ST_SQUARE,        //方形
    ST_OVAL,          //椭圆
    ST_STAR,          //五角星
    ST_FIXED,         //定距
    ST_FAULT          //故障
} CarState_t;


