#include "chassis_task.h"
#include "mymain.h"
#include "location_task.h"
#include "location_task.h"

Speed world_speed;
Speed body_speed;
float speed_k = 0.0010f; //摇杆满量程 1000 对应 1m/s，快档再乘 2.5

//肩键：按一次车身目标角叠 90°，左肩 +，右肩 -；只认"按下"那一档
static void car_angle_key(void)
{
    static uint8_t shoulder_last;

    if (handle_data.shoulder[0] == 1U && (shoulder_last & 0x01U) == 0U)
        car_angle.target_angle = wrap_pi(car_angle.target_angle + PI / 2.0f);
    if (handle_data.shoulder[1] == 1U && (shoulder_last & 0x02U) == 0U)
        car_angle.target_angle = wrap_pi(car_angle.target_angle - PI / 2.0f);
    shoulder_last = (uint8_t)((handle_data.shoulder[0] == 1U) | ((handle_data.shoulder[1] == 1U) << 1));
}

//速度太小舵轮起不来
static void Speed_Min(Speed *speed)
{
    if (speed->vx > 0.016f && speed->vx < 0.03f)
        speed->vx = 0.04f;
    else if (speed->vx < -0.016f && speed->vx > -0.03f)
        speed->vx = -0.04f;

    if (speed->vy > 0.016f && speed->vy < 0.03f)
        speed->vy = 0.04f;
    else if (speed->vy < -0.016f && speed->vy > -0.03f)
        speed->vy = -0.04f;

    if(fabsf(speed->vx) <= 0.016f)
        speed->vx = 0.0f;
    if(fabsf(speed->vy) <= 0.016f)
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
        //遥控丢了 400ms 才当真的失联，偶尔掉帧不误停
        uint8_t running = (handle_lock == 0U) && (Handle_Gap() <= 400U);

        if (running)
        {
            //左摇杆快（×2.5），右摇杆慢（×1），左摇杆一动就优先用它
            if (fabsf(handle_data.x) > 1.0f || fabsf(handle_data.y) > 1.0f)
            {
                body_speed.vx = -handle_data.x * 2.5f * speed_k;
                body_speed.vy = handle_data.y * 2.5f * speed_k;
            }
            else
            {
                body_speed.vx = -handle_data.x2 * speed_k;
                body_speed.vy = handle_data.y2 * speed_k;
            }
        }
        else
        {
            body_speed.vx = 0.0f;
            body_speed.vy = 0.0f;
            body_speed.vw = 0.0f;
        }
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

        //hfdcan1 上只有这 8 台：4 个舵 + 4 个轮，算完立刻发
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

        tick += 5U;//200Hz，hfdcan1 一拍发完
        if (osDelayUntil(tick) != osOK)
            tick = osKernelGetTickCount();
    }
}
