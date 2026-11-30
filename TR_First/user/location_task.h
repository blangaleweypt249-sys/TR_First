#ifndef __LOCATION_TASK_H__
#define __LOCATION_TASK_H__

#include "main.h"
#include <stdbool.h>
#include "dt35.h"

void Left_Cbf(DT35_Move *dt35, Speed *body_speed);
void Locate_Key(void);                       //PE1 天空块、PE0 灵石定位，按一次进再按一次退
void Locate_Slope_Toggle(void);              //斜坡吸附：左 DT35 保持 160mm，按一次进再按一次退
void Locate_Run(Speed *body_speed);          //yaw 稳到 -90° 后用左 DT35 锁左右
void LocationTask(void *argument);

#endif
