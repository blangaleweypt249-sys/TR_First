#include "location_task.h"
#include "mymain.h"
#include "init_task.h"
#include "Up_control.h"
#include "net_task.h"

//定距目标
float locate_left_dis;
float locate_front_dis;
float locate_x;
float locate_y;

Locate_Mode locate_mode;//定距状态
Locate_Source locate_source = eLocateByDt35;//当前定位源
uint8_t locate_suc_flag;   //0 等 yaw 稳定 1 定距保持
uint8_t locate_still;      //yaw 稳了多少拍

PID pid_lidar_x;
PID pid_lidar_y;

//雷达在线：100Hz 位姿
static uint8_t Locate_Lidar_Ready(void)
{
    if (lidar.valid == 0U)
        return 0U;

    if ((uint32_t)(HAL_GetTick() - lidar.last_ms) > 50U)
        return 0U;

    return 1U;
}

//DT35 在线
static uint8_t Locate_Dt35_Ready(Locate_Mode mode)
{
    if ((uint32_t)(HAL_GetTick() - dt35_left.last_ms) > 150U)
        return 0U;

    if (mode == eLocateGround && (uint32_t)(HAL_GetTick() - dt35_front.last_ms) > 150U)
        return 0U;

    return 1U;
}

//进模式：填目标、查定位源、做初始化，返回 1 表示这次是进入
static uint8_t Locate_Enter(Locate_Mode mode)
{
    if (locate_mode == mode)//再按一次就退出
    {
        Locate_Exit();
        return 0U;
    }

    switch (mode)
    {
        case eLocateGround://取大地：前向 + 左向，走 DT35
            locate_source = eLocateByDt35;
            locate_front_dis = 271.0f;
            locate_left_dis = 378.0f;
            break;

        case eLocateSky://天空块：只锁左向
            locate_source = eLocateByDt35;
            locate_left_dis = 774.0f;
            break;

        case eLocateSpirit://灵石：只锁左向
            locate_source = eLocateByDt35;
            locate_left_dis = 1443.0f;
            break;

        case eLocateSlope://斜坡吸附：贴住保持 160mm
            locate_source = eLocateByDt35;
            locate_left_dis = 160.0f;
            break;

        case eLocateSlopeAlign://对准斜坡：雷达锁 x/y，DT35 备用
            locate_source = eLocateByLidar;
            locate_x = 8.66f;
            locate_y = -2.03f;
            locate_left_dis = 1694.0f;
            break;

        default:
            break;
    }

    //对准斜坡：雷达没数据就用左侧 DT35 顶
    if (mode == eLocateSlopeAlign && !Locate_Lidar_Ready())
        locate_source = eLocateByDt35;

    //没数据就不进，别拿旧值跑
    if (locate_source == eLocateByLidar)
    {
        if (!Locate_Lidar_Ready())
            return 0U;
    }
    else if (!Locate_Dt35_Ready(mode))
    {
        return 0U;
    }

    locate_mode = mode;
    locate_still = 0U;

    if (mode == eLocateSky || mode == eLocateSpirit)
    {
        locate_suc_flag = 0U;//先把车转到 -90°，等 yaw 稳住
        car_angle.target_angle = -PI / 2.0f;
    }
    else
    {
        locate_suc_flag = 1U;//其余进来直接锁距
        if (mode == eLocateSlopeAlign)
            car_angle.target_angle = car_angle.actual_angle;//对坡不改朝向，雷达分支里再往 +180° 转
    }

    pid_reset(&pid_lidar_x);
    pid_reset(&pid_lidar_y);
    pid_reset(&pid_dt35_front);
    pid_reset(&pid_dt35_left);

    return 1U;
}

//按键：进定位顺手取块开吸盘
void Locate_Key(void)
{
    //PE3 天空块
    if (Handle_KeyRelease(eKeyRight2))
    {
        if (Locate_Enter(eLocateSky))
            Arm_SuckSky2();//两臂吸盘一起开
    }

    //PE1 灵石
    if (Handle_KeyRelease(eKeyRight3))
    {
        if (Locate_Enter(eLocateSpirit))
            Arm_SuckSpirit();
    }

    //PE4 取大地
    if (Handle_KeyRelease(eKeyRight1))
    {
        if (Locate_Enter(eLocateGround))
            Arm_SuckGround2();
    }

    //PB7 斜坡吸附
    if (Handle_KeyRelease(eKeyRight5))
        Locate_Enter(eLocateSlope);

    //PE0 对准斜坡
    if (Handle_KeyRelease(eKeyRight4))
        Locate_Enter(eLocateSlopeAlign);
}

//定位中：任何定位模式开着
uint8_t Locate_Busy(void)
{
    return (locate_mode != eLocateIdle) ? 1U : 0U;
}

//退出所有定距/吸附（DT35 和 lidar）
void Locate_Exit(void)
{
    locate_mode = eLocateIdle;
    locate_suc_flag = 0U;
    locate_still = 0U;
}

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

//lidar 定位：世界系 x/y 锁到目标，最后统一转车身
static void Locate_Run_Lidar(Speed *body_speed)
{
    float allow, s;

    if (!Locate_Lidar_Ready())//雷达掉线：退出定位并停车
    {
        Locate_Exit();
        body_speed->vx = 0.0f;
        body_speed->vy = 0.0f;
        return;
    }

    s = hypotf(locate_x - lidar.x, locate_y - lidar.y);//离目标还有多远，m

    //雷达给的是世界系坐标，PID 也出世界系速度，最后统一转车身
    world_speed.vx = calc_pid(&pid_lidar_x, lidar.x, locate_x);
    world_speed.vy = calc_pid(&pid_lidar_y, lidar.y, locate_y);
    world_speed.vw = 0.0f;

    //分档限速
    if (s > 1.0f)
        allow = 1.8f;
    else if (s > 0.3f)
        allow = 0.6f;
    else
        allow = 0.20f;

    if (world_speed.vx > allow)
        world_speed.vx = allow;
    else if (world_speed.vx < -allow)
        world_speed.vx = -allow;

    if (world_speed.vy > allow)
        world_speed.vy = allow;
    else if (world_speed.vy < -allow)
        world_speed.vy = -allow;

    if (locate_mode == eLocateSlopeAlign)//车头只往正方向转到 +180°
    {
        float to_pi = wrap_pi(PI - car_angle.actual_angle);//离 +180° 最近的差

        if (fabsf(to_pi) < 0.45f)//到 180° 附近了，目标直接给 180°，不再加了
            car_angle.target_angle = PI;
        else
            car_angle.target_angle = wrap_pi(car_angle.actual_angle + 0.4f);//还没到，正方向压过去
    }

    World_to_body(&world_speed, body_speed, car_angle.actual_angle);
}

//DT35 定位：左/前测距锁到目标
static void Locate_Run_Dt35(Speed *body_speed)
{
    float allow, s;

    if (!Locate_Dt35_Ready(locate_mode))//断线就停车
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

        //快到了（<0.3m）位置环增益再收 40%
        body_speed->vx = -calc_pid(&pid_dt35_front, dt35_front.actual_dt35_distance, locate_front_dis) * ((s < 0.3f) ? 0.6f : 1.0f) / 1000.0f;
        body_speed->vy = -calc_pid(&pid_dt35_left, dt35_left.actual_dt35_distance, locate_left_dis) / 1000.0f;

        //分档限速
        if (s > 2.5f)
            allow = 4.5f;
        else if (s > 0.8f)
            allow = 1.5f;
        else if (s > 0.3f)
            allow = 0.5f;
        else
            allow = 0.18f;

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

//按定位源锁距：DT35 走 mm，lidar 走世界系 m
void Locate_Run(Speed *body_speed)
{
    if (locate_mode == eLocateIdle)//没触发
        return;

    if (locate_suc_flag == 0U)//PE3/PE1 先等 yaw 到 -90° 稳住
    {
        if (fabsf(wrap_pi(car_angle.target_angle - car_angle.actual_angle)) < 0.03f)//1.7° 内
            locate_still++;
        else
            locate_still = 0U;

        if (locate_still >= 20U)//5ms 一拍，稳 100ms
            locate_suc_flag = 1U;

        return;
    }

    if (locate_source == eLocateByLidar)
        Locate_Run_Lidar(body_speed);
    else
        Locate_Run_Dt35(body_speed);
}

//斜坡吸附保护：左边 DT35 突然跳到 2m 以上，说明没贴住斜坡
//直接退出吸附，摇杆立刻交回手上
void Locate_Slope_Guard(void)
{
    if (locate_mode != eLocateSlope || locate_source != eLocateByDt35)//只管 DT35 的斜坡吸附
        return;

    if (dt35_left.actual_dt35_distance > 2000.0f)
    {
        locate_mode = eLocateIdle;
        locate_suc_flag = 0U;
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
