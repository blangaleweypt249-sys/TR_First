#include "arm_task.h"
#include "mymain.h"
#include "Up_control.h"
#include "climb_task.h"
#include "location_task.h"

static void Arm_FineKey(void)
{
    if (Handle_KeyChange(eKeyUp3)) // PA6 微调开关
    {
        arm_fine = arm_fine ? 0U : 1U;
        arm_fine_joint = -1;

        if (arm_fine)
        {
            Arm_Hold(&left_arm);
            Arm_Hold(&right_arm);
        }
    }

    if (arm_fine == 0U)
        return;

    if (Handle_KeyRelease(eKeyLeft1)) // PB11 左1
        arm_fine_joint = 0;
    else if (Handle_KeyRelease(eKeyLeft2)) // PB10 左2
        arm_fine_joint = 1;
    else if (Handle_KeyRelease(eKeyLeft3)) // PB12 左3
        arm_fine_joint = 2;
    else if (Handle_KeyRelease(eKeyLeft4)) // PB13 左4
        arm_fine_joint = 3;
    else if (Handle_KeyRelease(eKeyLeft5)) // PB14 右1
        arm_fine_joint = 4;
    else if (Handle_KeyRelease(eKeyLeft6)) // PB15 右2
        arm_fine_joint = 5;
    else if (Handle_KeyRelease(eKeyLeft7)) // PD8 右3
        arm_fine_joint = 6;
    else if (Handle_KeyRelease(eKeyLeft8)) // PD9 右4
        arm_fine_joint = 7;
}

//遥控：按键 → 姿态/动作
static void Arm_Key(void)
{
    Arm_FineKey();

    if (arm_fine == 0U)
    {
        if (Handle_KeyRelease(eKeyLeft1)) // PB11 竖着取地面一层
            Arm_SuckGround1();

        if (Handle_KeyRelease(eKeyLeft2)) // PB10 竖取完毕动作
            Arm_VerticalSuckDone();

        if (Handle_KeyRelease(eKeyLeft8)) // PD9 斜坡摆放位姿
            Arm_EnterRampPut();

        if (Handle_KeyRelease(eKeyLeft7)) // PD8 天空块对准 second
            Locate_SkyTurn_Second();

        if (Handle_KeyRelease(eKeyLeft3)) // PB12 取灵石
            Arm_SuckSpirit();

        if (Handle_KeyRelease(eKeyLeft4)) // PB13 回零
            Arm_HomeAll();

        if (Handle_KeyRelease(eKeyLeft5)) // PB14 交接
            Arm_MoveTo(&left_arm, ball_done_pos);

        if (Handle_KeyRelease(eKeyLeft6)) // PB15 一键取消定位
            Locate_Cancel();
    }

    if (Handle_KeyRelease(eKeyRight7)) // PB5 滑台
        Arm_SlideToggle();

    if (Handle_KeyChange(eKeyUp4)) // 两个吸盘一起切
        Arm_Suction_Toggle();

    if (Handle_KeyChange(eKeyUp5)) // PA4 自动放天空块
        Auto_PutSky();

    if (Handle_KeyRelease(eKeyRight8)) // PB6 一键回零
    {
        uint8_t tick = HAL_GetTick();
        Arm_SlideHome();
        if(HAL_GetTick() - tick > 500U)
        {
        Arm_Home(&left_arm);
        Arm_Home(&right_arm);
        Climb_LegHome();
        }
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
        Arm_PosTick();   //200ms读取电机位置
        Arm_Key();       //遥控
        Arm_FineTick();  //微调步进
        Arm_StageTick(); //分段状态机

        Arm_Send(&left_arm); //关节 1~4 和滑台一串发完，中间不等待
        Arm_Send(&right_arm);

        Arm_Suction_Off();

        tick += 10U;//100Hz
        if (osDelayUntil(tick) != osOK)
            tick = osKernelGetTickCount();//落后了重新对齐，别连发
    }
}
