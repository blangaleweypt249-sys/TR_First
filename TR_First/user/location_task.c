#include "location_task.h"
#include "mymain.h"
#include "init_task.h"
#include "Up_control.h"

//定距目标：进模式时直接赋值，没进模式就没有目标
static float locate_left_dis;
static float locate_front_dis;

static Locate_Mode locate_mode;//定距状态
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

void Locate_Key(void)
{
    Locate_Mode last = locate_mode;

    //==================== PE3：天空块 ====================
    if (Handle_KeyRelease(eKeyRight2))
    {
        if (locate_mode == eLocateSky)
        {
            locate_mode = eLocateIdle;
        }
        else
        {
            locate_mode = eLocateSky;
            Arm_SuckSky2();              //进定位就自动取天空块，两臂吸盘一起开
        }
        locate_left_dis = 774.0f;
    }

    //==================== PE1：取灵石====================
    if (Handle_KeyRelease(eKeyRight3))
    {
        if (locate_mode == eLocateSpirit)
        {
            locate_mode = eLocateIdle;
        }
        else
        {
            locate_mode = eLocateSpirit;
            Arm_SuckSpirit();            //进定位就自动取灵石，两臂吸盘一起开
        }
        locate_left_dis = 1443.0f;  // 模式 2 的左向目标距离
    }

    //==================== PE4：取大地====================
    if (Handle_KeyRelease(eKeyRight1))
    {
        if (locate_mode == eLocateGround)
        {
            locate_mode = eLocateIdle;
        }
        else
        {
            //没数据就不进入，别拿旧距离跑
            if ((uint32_t)(HAL_GetTick() - dt35_front.last_ms) > 150U ||
                (uint32_t)(HAL_GetTick() - dt35_left.last_ms) > 150U)
                return;

            locate_mode = eLocateGround;
            Arm_SuckGround2();           //进定位就自动吸二层地块，两臂吸盘一起开
        }
        locate_front_dis = 261.0f;   //最终停位：离块 261mm
        locate_left_dis  = 378.0f;
    }

    //==================== PB7：斜坡吸附====================
    if (Handle_KeyRelease(eKeyRight5))
    {
        if (locate_mode == eLocateSlope)
        {
            locate_mode = eLocateIdle;
        }
        else
        {
            locate_mode = eLocateSlope;
        }
        locate_left_dis = 160.0f;   // 左 DT35 贴住斜坡保持 160mm
    }

    //==================== PE0：对准斜坡，偏航 0°，左锁 mm ====================
    if (Handle_KeyRelease(eKeyRight4))
    {
        if (locate_mode == eLocateSlopeAlign)
        {
            locate_mode = eLocateIdle;
        }
        else
        {
            locate_mode = eLocateSlopeAlign;
        }
        locate_left_dis = 1694.0f;
    }

    //==================== 状态没变就直接返回 ====================
    if (locate_mode == last)
    {
        return;
    }

    //==================== 状态真的变了，做初始化 ====================
    if (locate_mode == eLocateGround || locate_mode == eLocateSlope || locate_mode == eLocateSlopeAlign)
    {
        locate_stage = 1U;   //不用等 yaw，进来就直接锁距
    }
    else
    {
        locate_stage = 0U;
    }

    locate_still = 0U;

    if (locate_mode == eLocateSky || locate_mode == eLocateSpirit)
    {
        // 取天空块/取灵石：只测左侧距离，先把车转到 -90°，让侧向传感器对准目标
        car_angle.target_angle = -PI / 2.0f;
        pid_reset(&pid_dt35_left);
    }
    else if (locate_mode == eLocateGround)
    {
        // 取大地：前向和左向同时测
        pid_reset(&pid_dt35_front);
        pid_reset(&pid_dt35_left);
    }
    else if (locate_mode == eLocateSlope)
    {
        // 斜坡吸附：朝向保持不动，只锁左侧 160mm，前后还是摇杆
        pid_reset(&pid_dt35_left);
    }
    else if (locate_mode == eLocateSlopeAlign)
    {
        // 对准斜坡：车头回 0°，左锁 500mm
        car_angle.target_angle = 0.0f;
        pid_reset(&pid_dt35_left);
    }
}

//DT35 定距中：任何定位模式开着（含斜坡吸附）
uint8_t Locate_Busy(void)
{
    return (locate_mode != eLocateIdle) ? 1U : 0U;
}

//退出所有 DT35 定距/吸附
void Locate_Exit(void)
{
    locate_mode = eLocateIdle;
    locate_stage = 0U;
    locate_still = 0U;
}

//按状态锁距离：取天空块/取灵石/斜坡吸附只锁左侧，取大地前向和左侧一起锁
void Locate_Run(Speed *body_speed)
{
    float allow, s;

    if (locate_mode == eLocateIdle)//没触发
        return;

    if (locate_stage == 0U)//PE3/PE1 先等 yaw 到 -90° 稳住
    {
        if (fabsf(wrap_pi(car_angle.target_angle - car_angle.actual_angle)) < 0.03f)//1.7° 内
            locate_still++;
        else
            locate_still = 0U;

        if (locate_still >= 20U)//5ms 一拍，稳 100ms
            locate_stage = 1U;

        return;
    }

    //DT35 断线保护
    if ((uint32_t)(HAL_GetTick() - dt35_left.last_ms) > 150U ||
        (locate_mode == eLocateGround &&
         (uint32_t)(HAL_GetTick() - dt35_front.last_ms) > 150U))
    {
        body_speed->vx = 0.0f;
        body_speed->vy = 0.0f;
        return;
    }

    if (locate_mode == eLocateGround)//取大地：前向 + 左向
    {
        if (dt35_front.actual_dt35_distance < 20.0f || dt35_left.actual_dt35_distance < 20.0f)//没数据
            return;

        s = fabsf(dt35_front.actual_dt35_distance - locate_front_dis) / 1000.0f;

        //快到了（<0.3m）位置环增益再收 20%
        body_speed->vx = -calc_pid(&pid_dt35_front, dt35_front.actual_dt35_distance, locate_front_dis)* ((s < 0.3f) ? 0.8f : 1.0f) / 1000.0f;
        body_speed->vy = -calc_pid(&pid_dt35_left, dt35_left.actual_dt35_distance, locate_left_dis) / 1000.0f;

        //分档限速
        if (s > 2.5f)
            allow = 4.5f;
        else if (s > 0.8f)
            allow = 1.8f;
        else if (s > 0.3f)
            allow = 0.5f;
        else
            allow = 0.2f;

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

//斜坡吸附保护：左边 DT35 突然跳到 2m 以上，说明没贴住斜坡
//直接退出吸附，摇杆立刻交回手上
void Locate_Slope_Guard(void)
{
    if (locate_mode != eLocateSlope)//只管斜坡吸附
        return;

    if (dt35_left.actual_dt35_distance > 2000.0f)
    {
        locate_mode = eLocateIdle;
        locate_stage = 0U;
    }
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

        Locate_Slope_Guard();//斜坡吸附时左边测距跳变就退出
        osDelay(5);
    }
}
