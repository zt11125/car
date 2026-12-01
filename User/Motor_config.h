#define STANDARD_SPEED          50.0      //标准速度
#define SPEED_RAGE        50.0           //差速上限
#define FIXED_PULSES_PER_METER   6500    //每米脉冲，必须实测标定后替换
#define FIXED_MIN_SPEED           5.0    //末端最低速度，防止摩擦停住
#define START_RAMP_MS              250U   //启动时目标速度从零渐增
#define RUN_TIMEOUT_MS          20000    //超时
#define LAP_PULSE_CIRCLE   1000000            //目标脉冲们
#define LAP_PULSE_SQUARE   1000000
#define LAP_PULSE_OVAL     1000000
#define LAP_PULSE_STAR    1000000


typedef enum {
		ST_STAIGHT=1,			//直行
    ST_CIRCLE,        //圆环
    ST_SQUARE,        //方形
    ST_OVAL,          //椭圆
    ST_STAR,          //五角星
    ST_FIXED,         //定距
    ST_FAULT          //故障
} CarState_t;


