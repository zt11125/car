#define STANDARD_SPEED 50.0f              //标准速度
#define SPEED_RAGE 50.0f                  //差速上限
#define FIXED_MIN_SPEED          5.0      //减速段速度
#define FIXED_PULSES_PER_METER         6500.0   //每米脉冲
#define FIXED_PULSES_BREAK             5200.0   //减速脉冲

typedef enum {
		ST_STAIGHT=1,			//直行
    ST_CIRCLE,        //圆环
    ST_SQUARE,        //方形
    ST_OVAL,          //椭圆
    ST_STAR,          //五角星
    ST_FIXED,         //定距
    ST_FAULT          //故障
} CarState_t;


