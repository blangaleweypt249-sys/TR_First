#ifndef __NET_TASK_H__
#define __NET_TASK_H__

#include "main.h"

//Jetson 位姿
typedef struct
{
    float x;
    float y;
    float z;
} Lidar;

extern Lidar lidar;

void NetTask(void *argument);

#endif
