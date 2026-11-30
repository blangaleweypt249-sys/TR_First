#include "location_task.h"
#include "mymain.h"
#include "init_task.h"

//定距目标：进模式时直接赋值，没进模式就没有目标
static float locate_left_dis;
static float locate_front_dis;

static uint8_t locate_mode;    //0 空闲 1 天空块 2 灵石 3 前向+左向
static uint8_t locate_stage;   //0 等 yaw 稳定 1 定距保持
static uint8_t locate_still;   //yaw 稳了多少拍

//左侧 DT35 防撞墙：按刹车距离限速，离墙越近允许的靠近速度越小
void Left_Cbf(DT35_Move *dt35, Speed *body_speed)
{
    float d = dt35->actual_dt35_distance;
    float allow;

    if (d < 20.0f)//没数据，后、右两路恒为 0
        return;

    allow = 0.0f;
    if (d > 120.0f)//按 2.5m/s² 刹停算
        allow = sqrtf(2.0f * 2.5f * (d - 120.0f) / 1000.0f);

    if (body_speed->vy > allow)
        body_speed->vy = allow;
}

//PE1 天空块、PE0 灵石、PE2 前向+左向：按一次进、再按一次退
void Locate_Key(void)
{
    uint8_t last = locate_mode;

    if (Handle_KeyRelease(eKeyDown1))//PE1 天空块
    {
        locate_mode = (locate_mode == 1U) ? 0U : 1U;
        locate_left_dis = 774.0f;
    }

    if (Handle_KeyRelease(eKeyDown2))//PE0 灵石
    {
        locate_mode = (locate_mode == 2U) ? 0U : 2U;
        locate_left_dis = 1470.0f;
    }

    if (Handle_KeyRelease(eKeyRight5))//PE2 前向 300 + 左向 378
    {
        locate_mode = (locate_mode == 3U) ? 0U : 3U;
        locate_front_dis = 350.0f;
        locate_left_dis = 378.0f;
    }

    if (locate_mode == last)
        return;

    locate_stage = (locate_mode == 3U) ? 1U : 0U;//前向+左向不用等 yaw
    locate_still = 0U;

    if (locate_mode == 1U || locate_mode == 2U)
    {
        car_angle.target_angle = -PI / 2.0f;//先转到 -90°
        pid_reset(&pid_dt35_left);//重新进清掉积分
    }
    else if (locate_mode == 3U)
    {
        pid_reset(&pid_dt35_front);//重新进清掉积分
        pid_reset(&pid_dt35_left);
    }
}

//斜坡吸附：左 DT35 保持 160mm，按一次进、再按一次退
void Locate_Slope_Toggle(void)
{
    if (locate_mode == 4U)
    {
        locate_mode = 0U;
        return;
    }

    locate_mode = 4U;
    locate_left_dis = 160.0f;
    locate_stage = 1U;//不用等 yaw，直接锁左向
    locate_still = 0U;
    pid_reset(&pid_dt35_left);
}

//按模式锁距离：天空块/灵石只锁左侧，PE2 前向和左侧一起锁
void Locate_Run(Speed *body_speed)
{
    float allow, s;

    if (locate_mode == 0U)//没触发：一点不吸附，速度全听摇杆
        return;

    if (locate_stage == 0U)//PE1/PE0 先等 yaw 到 -90° 稳住
    {
        if (fabsf(wrap_pi(car_angle.target_angle - car_angle.actual_angle)) < 0.03f)//1.7° 内
            locate_still++;
        else
            locate_still = 0U;

        if (locate_still >= 20U)//5ms 一拍，稳 100ms
            locate_stage = 1U;

        return;
    }

    if (locate_mode == 3U)//前向 300 + 左向 378
    {
        if (dt35_front.actual_dt35_distance < 20.0f || dt35_left.actual_dt35_distance < 20.0f)//没数据
            return;

        body_speed->vx = -calc_pid(&pid_dt35_front, dt35_front.actual_dt35_distance, locate_front_dis) * 2.0f / 1000.0f;
        body_speed->vy = -calc_pid(&pid_dt35_left, dt35_left.actual_dt35_distance, locate_left_dis) / 1000.0f;

        //前向限速：2m 外 4m/s，2m→1m 线性降到 1m/s，1m 内按 0.5m/s² 慢慢靠近
        s = fabsf(dt35_front.actual_dt35_distance - locate_front_dis) / 1000.0f;
        if (s >= 2.0f)
            allow = 4.0f;
        else if (s >= 1.0f)
            allow = 1.0f + 3.0f * (s - 1.0f);
        else
            allow = sqrtf(2.0f * 0.5f * s);
        if (allow > 3.5f * s + 0.05f)
            allow = 3.5f * s + 0.05f;

        if (body_speed->vx > allow)
            body_speed->vx = allow;
        else if (body_speed->vx < -allow)
            body_speed->vx = -allow;
        return;
    }

    if (dt35_left.actual_dt35_distance < 20.0f)//没数据
        return;

    body_speed->vy = -calc_pid(&pid_dt35_left, dt35_left.actual_dt35_distance, locate_left_dis) / 1000.0f;//pid 输出 mm/s
}

void LocationTask(void *argument)
{
    (void)argument;

    while (boot_done == 0U)//等外设和机构初始化完成
        osDelay(10);

    for (;;)
    {
        if (osMessageQueueGet(imuQueueHandle, receive_imu, NULL, 0U) == osOK)
        {
            Imu_Analysis(receive_imu);
        }
        if (osMessageQueueGet(dt35QueueHandle, receive_dt35, NULL, 0U) == osOK)
        {
            DT35_Analysis(receive_dt35);
        }
        osDelay(5);
    }
}
