#ifndef __NET_TASK_H__
#define __NET_TASK_H__

#include "main.h"

//Jetson 位姿
typedef struct
{
    float x;            //m
    float y;            //m
    float z;            //m
    float yaw;
    uint8_t valid;      //1 500ms 内收到过位姿
    uint32_t last_ms;   //最后一帧位姿的时刻
} Lidar;

extern Lidar lidar;

void NetTask(void *argument);

#endif
