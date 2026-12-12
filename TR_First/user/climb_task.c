#include "climb_task.h"
#include "main.h"
#include "init_task.h"
#include "Leg.h"
#include "Handle.h"
#include "DJI.h"
#include "helm_chassis.h"
#include "arm_task.h"
#include "dt35.h"
#include "cmsis_os2.h"

static float up_target;           //后腿伸缩目标，插值在 Climb_Leg 里做
float speed_cmd;   // 规划后的当前速度
float speed;       // 按键给的目标速度

uint8_t leg_trig_flag[4];

static GPIO_TypeDef *legs[4]={GPIOB,GPIOB,GPIOD,GPIOC};
static uint16_t legs_name[4]={GPIO_PIN_10,GPIO_PIN_11,GPIO_PIN_2,GPIO_PIN_12};


uint8_t auto_step;          //0 = 没在跑，调试看这个
static Auto_Mode auto_mode;  //空闲/上台阶/下台阶
static uint32_t auto_tick;

//一键回零用：后腿目标直接回 0
void Climb_LegHome(void)
{
    up_target = 0.0f;
}

//PA7 切一次：上台阶 <-> 下台阶，上电默认什么都不触发
static void Auto_Key(void)
{
    auto_mode = (auto_mode == eAutoUp) ? eAutoDown : eAutoUp;

    auto_step = 0U;//换状态先把在跑的流程停掉

    if (auto_mode == eAutoUp)//上台阶
    {
        auto_step = 1U;
    }
    else//下台阶暂时只回零：前腿收、中腿收、后腿收，2006 停
    {
        Leg_Front(0U);
        Leg_Mid(0U);
        up_target = 0.0f;
    }
}

static void Auto_Up(void)
{
    switch (auto_step)
    {
        case 1:
            Leg_Front(1U);
            auto_tick = HAL_GetTick();
            auto_step = 2U;
            break;

        case 2:
            if (HAL_GetTick() - auto_tick < 50U)
                break;

            up_target = 20.0f;
            auto_step = 3U;
            break;

        case 3:
            if (leg_trig_flag[0] == 0U || leg_trig_flag[1] == 0U ||
                leg_trig_flag[2] == 0U || leg_trig_flag[3] == 0U)
                break;

            auto_step = 4U;
            break;

        case 4:
            if (leg_trig_flag[2] == 0U)
            {
                Leg_Front(0U);
                auto_step = 5U;
            }
            break;

        case 5:
            if (leg_trig_flag[1] == 0U)
            {
                Leg_Front(1U);
                up_target = 37.0f;
                auto_step = 6U;
            }
            break;
        
        case 6:
            if (leg_trig_flag[1] == 0U || leg_trig_flag[2] == 0U)
                break;

            auto_step = 7U;
            break;

        case 7:
            if (leg_trig_flag[2] == 0U)
            {
                Leg_Front(0U);
                auto_step = 8U;
            }
            break;

        case 8:
            if (leg_trig_flag[2] == 0U &&
                dt35_front.actual_dt35_distance < 60.0f)
            {
                Leg_Mid(1U);
                auto_tick = HAL_GetTick();
                auto_step = 9U;
            }
            break;

        case 9:
            if (HAL_GetTick() - auto_tick < 400U)
                break;

            up_target = 0.0f;
            auto_step = 0U;
            break;

        default:
            auto_step = 0U;
            break;
    }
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
        for(uint8_t i = 0; i<4; i++)
        {
            leg_trig_flag[i] = HAL_GPIO_ReadPin(legs[i],legs_name[i]);
        }
        // PD9 后腿 14 和 0 互切；微调时让给右臂关节 4
        if (arm_fine == 0U && Handle_KeyRelease(eKeyLeft8))
        {
            if (up_target > 7.0f)
                up_target = 0.0f;
            else
                up_target = 13.7f;
        }

        //PA7 自动上/下台阶
        if (Handle_KeyChange(eKeyUp2))
            Auto_Key();

        if (auto_step != 0U)
            Auto_Up();

        // 后腿伸缩：自动上台阶时 0.5 秒到位，平时 1 秒
        Climb_Leg(up_target, (auto_step != 0U) ? 500U : 1000U);
        if (front_flag == 1)
        {
            Leg_Front(0); // 前腿收回
        }

        //0.2m/s
        speed = (auto_step >= 4U && auto_step <= 8U) ? 0.2f : 0.0f;

        // 斜率规划：一拍走 0.002 加速、0.004 减速
        speed_cmd = speed_planning(speed, &speed_cmd, 0.002f, 0.004f);

        DJI_Speed(&leg_Left_2006, -speed_cmd * ms_to_rpm);
        DJI_Speed(&leg_Right_2006, speed_cmd * ms_to_rpm); // 镜像导致

        osDelay(5);
    }
}


