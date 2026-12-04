#include "arm_task.h"
#include "mymain.h"
#include "Up_control.h"
#include "climb_task.h"

//遥控：按键 → 姿态/动作
static void Arm_Key(void)
{
    if (Handle_KeyRelease(eKeyLeft1)) // PB11 取地面一层
        Arm_SuckGround1();

    if (Handle_KeyRelease(eKeyLeft2)) // PB10 取地面二层
        Arm_SuckGround2();

    if (Handle_KeyRelease(eKeyLeft7)) // PD8 取天空
        Arm_SuckSky2();

    if (Handle_KeyRelease(eKeyLeft3)) // PB12 取灵石
        Arm_SuckSpirit();

    if (Handle_KeyRelease(eKeyLeft4)) // PB13 回零
        Arm_HomeAll();

    if (Handle_KeyRelease(eKeyLeft5)) // PB14 交接
        Arm_MoveTo(&left_arm, ball_done_pos);

    if (Handle_KeyRelease(eKeyRight6)) // PD2 竖直摆放
        Arm_EnterVertical();

    if (Handle_KeyRelease(eKeyRight7)) // PB5 滑台
        Arm_SlideToggle();

    if (Handle_KeyChange(eKeyUp5)) // PA4 两个吸盘一起切
        Arm_Suction_Toggle();

    if (Handle_KeyChange(eKeyUp6)) // PC2 单侧松开
        Arm_Suction_One();

    if (Handle_KeyRelease(eKeyRight8)) // PB6 一键回零
    {
        Arm_Home(&left_arm);
        Arm_Home(&right_arm);
        Arm_SlideHome();
        Climb_LegHome();
    }
}

//机械臂：5010 和 RS 一帧串着发，10ms 一拍
void ArmTask(void *argument)
{
    static uint32_t tick;

    (void)argument;

    while (boot_done == 0U)//等外设和机构初始化完成
        osDelay(10);

    tick = osKernelGetTickCount();

    for (;;)
    {
        Arm_PosTick();   //200ms 读一次大臂位置
        Arm_Key();       //遥控
        Arm_StageTick(); //分段状态机

        Arm_Send(&left_arm); //关节 1~4 和滑台一串发完，中间不等待
        Arm_Send(&right_arm);

        Arm_Suction_Off();

        tick += 10U;//100Hz
        if (osDelayUntil(tick) != osOK)
            tick = osKernelGetTickCount();//落后了重新对齐，别连发
    }
}
