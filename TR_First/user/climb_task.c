#include "climb_task.h"
#include "init_task.h"
#include "Leg.h"
#include "Handle.h"
#include "DJI.h"
#include "helm_chassis.h"
#include "arm_task.h"
#include "cmsis_os2.h"

static float up_target;           //后腿伸缩目标，插值在 Climb_Leg 里做
float speed_cmd;   // 规划后的当前速度
float speed;              // 按键给的目标速度

//一键回零用：后腿目标直接回 0
void Climb_LegHome(void)
{
    up_target = 0.0f;
}

// 后腿伸缩，小轮点动没接按键
void ClimbTask(void *argument)
{
    static uint8_t front_out; // 前腿 1 伸出
    static uint8_t mid_out;   // 中腿 1 伸出

    (void)argument;

    while (boot_done == 0U) // 等外设和机构初始化完成
        osDelay(10);

    for (;;)
    {
        // if (Handle_KeyChange(eKeyUp2))   // 前腿 伸/收
        // {
        //     front_out = !front_out;
        //     Leg_Front(front_out);
        // }
        // if (Handle_KeyChange(eKeyUp3))   // 中腿 伸/收
        // {
        //     mid_out = !mid_out;
        //     Leg_Mid(mid_out);
        // }
        // if (Handle_KeyChange(eKeyUp4))   // 后腿 0/40 互切
        // {
        //     if (up_target > 20.0f)
        //         up_target = 0.0f;
        //     else
        //         up_target = 40.0f;
        // }

        // PD9 后腿 14 和 0 互切；微调时让给右臂关节 4
        if (arm_fine == 0U && Handle_KeyRelease(eKeyLeft8))
        {
            if (up_target > 7.0f)
                up_target = 0.0f;
            else
                up_target = 14.0f;
        }

        // 后腿伸缩
        Climb_Leg(up_target);
        if (front_flag == 1)
        {
            Leg_Front(0); // 前腿收回
        }

        speed = 0.0f;

        // 斜率规划：一拍走 0.002 加速、0.004 减速
        speed_cmd = speed_planning(speed, &speed_cmd, 0.002f, 0.004f);

        DJI_Speed(&leg_Left_2006, -speed_cmd * ms_to_rpm);
        DJI_Speed(&leg_Right_2006, speed_cmd * ms_to_rpm); // 镜像导致

        osDelay(5);
    }
}


