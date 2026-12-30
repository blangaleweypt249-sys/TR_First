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

//flag[0]是中腿    默认1
//flag[1]是前腿后  默认1
//flag[2]是前腿前  默认1
//flag[3]是后腿    默认1

#endif
