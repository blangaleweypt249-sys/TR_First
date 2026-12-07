#ifndef __ARM_TASK_H__
#define __ARM_TASK_H__

#include "main.h"

extern volatile uint8_t arm_fine;       //0 关 1 微调
extern volatile int8_t arm_fine_joint;  //-1 未选，0~3 左臂，4~7 右臂

void ArmTask(void *argument);

#endif
