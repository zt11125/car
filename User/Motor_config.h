/* 速度标度：0 ~ SPEED_FULL 对应 0 ~ 100% 占空比
 * SPEED_V100 必须实测：100% 占空比、落地直行时 OLED 显示的原始 counts/5ms
 * 标定方法见 app.c 里的 SPEED_CALIB_DUTY 分支 */
#define SPEED_V100              23.0f     //实测满速 counts/5ms，先填 18，测完替换
#define SPEED_FULL              50.0f     //速度满量程
#define SPEED_SCALE             (SPEED_FULL / SPEED_V100)

#define STANDARD_SPEED          20.0      //巡航目标（0~50 标度）
#define STRAIGHT_LEFT_SPEED_FACTOR 0.93f  //default 模式左轮目标速度倍率
#define SPEED_RAGE              20.0      //差速上限（同 0~50 标度）
#define FIXED_PULSES_PER_METER   7000     //每米脉冲（实测）
#define FIXED_MIN_SPEED         (2.0f * SPEED_SCALE) //末端最低速度，原 2 counts/5ms

#define SPEED_KP                (0.9f / SPEED_SCALE)
#define SPEED_KI                (0.003f / SPEED_SCALE)
#define SPEED_OUT_MIN           (-30)

#define START_RAMP_MS              250   //启动时目标速度从零渐增
#define RUN_TIMEOUT_MS          20000    //超时
#define LAP_PULSE_CIRCLE   1000000       //目标脉冲们
#define LAP_PULSE_SQUARE   1000000
#define LAP_PULSE_OVAL     1000000
#define LAP_PULSE_STAR    1000000
#define LINE_LOST_TIMEOUT_MS 2000



typedef enum {
		ST_STAIGHT=1,			//直行
    ST_CIRCLE,        //圆环
    ST_SQUARE,        //方形
    ST_OVAL,          //椭圆
    ST_STAR,          //五角星
    ST_FIXED,         //定距
    ST_FAULT          //故障
} CarState_t;


