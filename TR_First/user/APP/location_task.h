#ifndef __LOCATION_TASK_H__
#define __LOCATION_TASK_H__

#include "main.h"
#include <stdbool.h>
#include "dt35.h"

//斜坡边界：手摆取平均，长边沿 x，x 大的那侧低
#define R_RAMP_X_NEAR   9.15f
#define R_RAMP_X_FAR    4.09f
#define R_RAMP_Y_MIN    -2.18f
#define R_RAMP_Y_MAX    -1.87f

#define R_RAMP_ON(x, y)        ((x) > R_RAMP_X_FAR && (x) < R_RAMP_X_NEAR && (y) > R_RAMP_Y_MIN && (y) < R_RAMP_Y_MAX)

//定距状态：取大地、取天空块、取灵石、上下斜坡
typedef enum
{
    eLocateIdle = 0,
    eLocateGround,      //取大地：前向 + 左向
    //2 原取天空块只锁左向已删除，编号留空
    eLocateSpirit = 3,  //取灵石：优先雷达，掉线可用左 DT35
    eLocateRamp,        //上下斜坡：雷达走底/顶两个点
    eLocateSlopeAlign,  //对准斜坡：偏航 180°，雷达锁 x/y
    eLocateSkyTurnFirst, //天空块对准 first：正跑或倒跑
    eLocateSkyTurnSecond,//天空块对准 second：只换第二点
    eLocatePutSky,      //自动放天空块：两个点走完放两臂
}Locate_Mode;

//定位源：DT35 定距 / lidar 坐标
typedef enum
{
    eLocateByDt35 = 0,
    eLocateByLidar,
}Locate_Source;

//天空块路线阶段：正跑四段，倒跑两段
typedef enum
{
    eSkyTurnFirst = 0,
    eSkyTurnStart,
    eSkyTurnPath,
    eSkyTurnSecond,
    eSkyTurnBackPath,    //原路径倒着跑
    eSkyTurnBackFirst,   //PID 去第一点
}SkyTurn_Step;

//天空块路线方向：第一次正跑，下一次倒跑
typedef enum
{
    eSkyTurnGo = 0,
    eSkyTurnBack,
}SkyTurn_Dir;

//上下斜坡方向：第一次上坡，下一次下坡
typedef enum
{
    eRampUp = 0,
    eRampDown,
}Ramp_Dir;

//上下斜坡当前目标点
typedef enum
{
    eRampBottom = 0,
    eRampTop,
}Ramp_Target;

//自动放天空块阶段
typedef enum
{
    ePutSkyIdle = 0,
    ePutSkyPoint1,      //去第一个点
    ePutSkyWait1,       //第一个点放完等 1s
    ePutSkyPoint2,      //去第二个点
    ePutSkyWait2,       //第二个点放完等 1s
}PutSky_Step;

typedef struct
{
    uint16_t path_index;//沿行进方向的最近点下标
    uint16_t path_target;//沿行进方向的预瞄点下标
    float path_ld;//前瞻距离 m
    SkyTurn_Step step;//天空块当前跑哪一段
    uint16_t seg;//进路线时贴在路线第几段
    float t;//进路线时在那一小段里的位置
    float reach;//普通点到点到位距离 m
    float pid_reach;//第二点 PID 对位距离 m
    SkyTurn_Dir dir;//当前/下一次跑的方向
    float off;//车离路线多远 m
    float back_start_x;//倒跑开始时的雷达 x
    float back_start_y;//倒跑开始时的雷达 y
    uint8_t home_done;//倒跑跑够 0.1m 后回零的标记
}SkyTurn;

typedef struct
{
    Ramp_Dir dir;//当前/下一次跑的方向
    Ramp_Target target;//当前目标点
    float speed;//限速 m/s
    float slow_dist;//提前减速距离 m
    float up_slow;//上坡减速限速 m/s
    float down_slow;//下坡减速限速 m/s
    float push;//上坡重力前馈 m/s
    float reach;//到位距离 m
}Ramp;

extern PID pid_lidar_x;              //lidar 定位 x 轴，输入 m，输出 m/s
extern PID pid_lidar_y;              //lidar 定位 y 轴，输入 m，输出 m/s
extern Locate_Source locate_source;  //当前定位源，按键进模式时改
extern Locate_Mode locate_mode;      //当前定位状态
void Left_Cbf(DT35_Move *dt35, Speed *body_speed);
void Locate_Key(void);                       //PE3 天空块路线、PE1 灵石、PE4 取大地、PE0 对准斜坡、PB7 上下斜坡
void Locate_Run(Speed *body_speed);          //按定位源锁距：DT35 走 mm，lidar 走 m 坐标
uint8_t Locate_Busy(void);                   //1 有定位模式开着
void Locate_Exit(void);                      //退出所有定位模式（DT35 和 lidar）
void Locate_Cancel(void);                    //一键取消定位，上下斜坡下次按反方向跑
void Locate_SkyTurn_First(void);             //天空块对准 first：第一次正跑，再按倒跑
void Locate_SkyTurn_Second(void);            //天空块对准 second：第一次正跑，再按倒跑
uint8_t Locate_SkyDir(void);                 //天空块当前方向：0 正跑 1 倒跑
void Auto_PutSky(void);                      //自动放天空块：坡内触发
uint8_t Locate_RampOn(float x, float y);     //斜坡区域判断
void LocationTask(void *argument);

#endif
