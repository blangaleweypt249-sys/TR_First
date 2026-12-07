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
    eLocateSlopeAlign,  //对准斜坡：偏航保持 0°，只锁左向 500mm
}Locate_Mode;

void Left_Cbf(DT35_Move *dt35, Speed *body_speed);
void Locate_Key(void);                       //PE3 天空块、PE1 灵石、PE4 取大地、PE0 对准斜坡、PB7 斜坡吸附，进定位顺手取块开吸盘
void Locate_Run(Speed *body_speed);          //yaw 稳到 -90° 后用左 DT35 锁左右
uint8_t Locate_Busy(void);                   //1 有定位模式开着
void Locate_Exit(void);                      //退出所有 DT35 定距/吸附
void Locate_Slope_Guard(void);               //斜坡吸附时左边 DT35 跳到 2m 以上就退出吸附
void LocationTask(void *argument);

#endif
