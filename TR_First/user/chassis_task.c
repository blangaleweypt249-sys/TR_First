#include "chassis_task.h"
#include "mymain.h"
#include "location_task.h"
#include "arm_task.h"
#include "location_task.h"

Speed world_speed;
Speed body_speed;
float speed_k = 0.0010f; //摇杆满量程 1000 对应 1m/s，快档再乘 2.5

//左摇杆的加减速规划状态，x/y 各一份
typedef struct
{
    float vx;
    float vy;
} Speed_Plan;

static Speed_Plan plan;

//肩键：按一次车身目标角叠 90°，下拨微调 0.05（左加右减）
//bit0/1 按下，bit2/3 下拨
static void car_angle_key(void)
{
    static uint8_t shoulder_last;
    uint8_t now;

    now = (uint8_t)((handle_data.shoulder[0] == 1U) |
                    ((handle_data.shoulder[1] == 1U) << 1) |
                    ((handle_data.shoulder[0] == 2U) << 2) |
                    ((handle_data.shoulder[1] == 2U) << 3));

    if ((now & 0x01U) && (shoulder_last & 0x01U) == 0U)
        car_angle.target_angle = wrap_pi(car_angle.target_angle + PI / 2.0f);
    if ((now & 0x02U) && (shoulder_last & 0x02U) == 0U)
        car_angle.target_angle = wrap_pi(car_angle.target_angle - PI / 2.0f);

    //下拨：一档 0.05 弧度
    if ((now & 0x04U) && (shoulder_last & 0x04U) == 0U)
        car_angle.target_angle = wrap_pi(car_angle.target_angle + 0.05f);
    if ((now & 0x08U) && (shoulder_last & 0x08U) == 0U)
        car_angle.target_angle = wrap_pi(car_angle.target_angle - 0.05f);

    shoulder_last = now;
}

//速度太小舵轮起不来
static void Speed_Min(Speed *speed)
{
    if (speed->vx > 0.008f && speed->vx < 0.03f)
        speed->vx = 0.04f;
    else if (speed->vx < -0.008f && speed->vx > -0.03f)
        speed->vx = -0.04f;

    if (speed->vy > 0.008f && speed->vy < 0.03f)
        speed->vy = 0.04f;
    else if (speed->vy < -0.008f && speed->vy > -0.03f)
        speed->vy = -0.04f;

    if(fabsf(speed->vx) <= 0.008f)
        speed->vx = 0.0f;
    if(fabsf(speed->vy) <= 0.008f)
        speed->vy = 0.0f;
}

void ChassisTask(void *argument)
{
    static uint32_t tick;

    (void)argument;

    while (boot_done == 0U)//等外设和机构初始化完成
        osDelay(10);

    tick = osKernelGetTickCount();

    for (;;)
    {
        //遥控400ms没有新的帧直接判定为断联
        uint8_t running = (handle_lock == 0U) && (Handle_Gap() <= 400U);

        if (running)
        {
            if (fabsf(handle_data.x) > 1.0f || fabsf(handle_data.y) > 1.0f)
            {
                body_speed.vx = speed_planning(-handle_data.x * 2.5f * speed_k, &plan.vx, 0.035f, 0.13f);
                body_speed.vy = speed_planning(handle_data.y * 2.5f * speed_k, &plan.vy, 0.035f, 0.13f);
            }
            else if (arm_fine_joint >= 0)//微调时右摇杆走关节，不走底盘
            {
                body_speed.vx = 0.0f;
                body_speed.vy = 0.0f;
                plan.vx = 0.0f;
                plan.vy = 0.0f;
            }
            else//右摇杆慢（×1）：不规划
            {
                body_speed.vx = -handle_data.x2 * speed_k;
                body_speed.vy = handle_data.y2 * speed_k;
                plan.vx = body_speed.vx;
                plan.vy = body_speed.vy;
            }
        }
        else
        {
            body_speed.vx = 0.0f;
            body_speed.vy = 0.0f;
            body_speed.vw = 0.0f;
        }
        Imu_du = (Imu_angle/PI) * 180;
        car_angle.actual_angle = Imu_angle;
        car_angle_key();
        Locate_Key();//PE3 天空块、PE1 灵石、PE4 取大地、PE0 对准斜坡、PB7 斜坡吸附
        //if (!handle_lock)
            //Located_By_Left_DT35(&dt35_left, &world_speed, Imu_angle);//左侧 DT35 定距 500mm
        //World_to_body(&world_speed, &body_speed, Imu_angle);
        if (running)//锁车/失联不跟姿态，helm_calculate 走静止分支
        {
            Locate_Run(&body_speed);//定距只改左右，前后还是摇杆
            Left_Cbf(&dt35_left, &body_speed);//左侧防撞
            Speed_Min(&body_speed);//速度太小舵轮起不来，给个最小速度
        }

        if (!handle_lock)//偏航保持不看遥控，上电就一直锁目标角
        {
            car_angle_maintain(&body_speed, &car_angle);
        }
        helm_calculate(&body_speed, &helm_chassis);

        //hfdcan1
        for (uint8_t i = 0; i < 4; i++)
        {
            if (Helm_Stall_Check(&helm_motor[i], i))
            {
                DJI_Stop(&helm_motor[i]);//堵转，立刻 0 电流
            }
            else
            {
                DJI_Position(&helm_motor[i], helm_chassis.set_angle[i]);
            }
        }
        for (uint8_t i = 0; i < 4; i++)
        {
            if (!running)
                vesc_set_rpm(&vesc_motor[i], 0.0f);//锁车/失联直接给0
            else
                vesc_set_rpm(&vesc_motor[i], helm_chassis.helm_speed[i] *
                    CosKspeed(helm_chassis.set_angle[i], wrap_angle(helm_motor[i].Feedback_angle)));
        }

        tick += 5U;
        if (osDelayUntil(tick) != osOK) tick = osKernelGetTickCount();
    }
}
