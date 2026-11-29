#define STANDARD_SPEED 50.0f
#define SPEED_RAGE 50.0f

typedef enum {
		ST_STAIGHT=1,			//直行
    ST_CIRCLE,        //圆环
    ST_SQUARE,        //方形
    ST_OVAL,          //椭圆
    ST_STAR,          //五角星
    ST_FIXED,         //定距
    ST_FAULT          //故障
} CarState_t;

