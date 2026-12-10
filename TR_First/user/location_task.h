#ifndef __LOCATION_TASK_H__
#define __LOCATION_TASK_H__

#include "main.h"
#include <stdbool.h>
#include "dt35.h"

//定距状态：取大地、取天空块、取灵石、斜坡吸附
typedef enum
{
    eLocateIdle = 0,
    eLocateGround,      //取大地：前向 + 左向
    eLocateSky,         //取天空块：只锁左向
    eLocateSpirit,      //取灵石：只锁左向
    eLocateSlope,       //斜坡吸附：只锁左向 160mm
    eLocateSlopeAlign,  //对准斜坡：偏航 -180°（就近），雷达锁 x/y
    eLocateSkyTurn,     //天空块转弯：雷达世界坐标逐点走
}Locate_Mode;

//定位源：DT35 定距 / lidar 坐标
typedef enum
{
    eLocateByDt35 = 0,
    eLocateByLidar,
}Locate_Source;

extern PID pid_lidar_x;              //lidar 定位 x 轴，输入 m，输出 m/s
extern PID pid_lidar_y;              //lidar 定位 y 轴，输入 m，输出 m/s
extern Locate_Source locate_source;  //当前定位源，按键进模式时改

void Left_Cbf(DT35_Move *dt35, Speed *body_speed);
void Locate_Key(void);                       //PE3 天空块、PE1 灵石、PE4 取大地、PE0 对准斜坡、PB7 斜坡吸附，进定位顺手取块开吸盘
void Locate_Run(Speed *body_speed);          //按定位源锁距：DT35 走 mm，lidar 走 m 坐标
uint8_t Locate_Busy(void);                   //1 有定位模式开着
void Locate_Exit(void);                      //退出所有定距/吸附（DT35 和 lidar）
void Locate_Slope_Guard(void);               //斜坡吸附时左边 DT35 跳到 2m 以上就退出吸附
void Locate_SkyTurn(void);                   //天空块转弯进/退，暂时没接手柄
void LocationTask(void *argument);

#endif
