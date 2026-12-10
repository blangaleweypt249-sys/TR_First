#ifndef __CLIMB_TASK_H__
#define __CLIMB_TASK_H__

#include "main.h"

//自动上/下台阶模式
typedef enum
{
    eAutoIdle = 0,      //上电默认不触发
    eAutoUp,            //上台阶
    eAutoDown,          //下台阶（暂时只回零）
}Auto_Mode;

void ClimbTask(void *argument);
void Climb_LegHome(void);

#endif
