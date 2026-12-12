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

typedef struct
{
    float x;
    float y;
    float yaw;
}Path_Point;

static const Path_Point path_points[] =
{
    {3.38f, -0.72f, 3.14f},//1
    {3.33f, -0.72f, 3.17f},//2
    {3.28f, -0.72f, 3.19f},//3
    {3.23f, -0.72f, 3.22f},//4
    {3.18f, -0.73f, 3.24f},//5
    {3.13f, -0.73f, 3.27f},//6
    {3.08f, -0.74f, 3.30f},//7
    {3.03f, -0.75f, 3.32f},//8
    {2.99f, -0.76f, 3.35f},//9
    {2.94f, -0.77f, 3.37f},//10
    {2.89f, -0.78f, 3.40f},//11
    {2.84f, -0.79f, 3.42f},//12
    {2.79f, -0.81f, 3.45f},//13
    {2.75f, -0.82f, 3.48f},//14
    {2.70f, -0.84f, 3.50f},//15
    {2.65f, -0.86f, 3.53f},//16
    {2.61f, -0.88f, 3.55f},//17
    {2.56f, -0.90f, 3.58f},//18
    {2.52f, -0.92f, 3.61f},//19
    {2.48f, -0.94f, 3.63f},//20
    {2.43f, -0.97f, 3.66f},//21
    {2.39f, -0.99f, 3.68f},//22
    {2.35f, -1.02f, 3.71f},//23
    {2.31f, -1.04f, 3.73f},//24
    {2.26f, -1.07f, 3.76f},//25
    {2.22f, -1.10f, 3.79f},//26
    {2.19f, -1.13f, 3.81f},//27
    {2.15f, -1.16f, 3.84f},//28
    {2.11f, -1.20f, 3.86f},//29
    {2.07f, -1.23f, 3.89f},//30
    {2.04f, -1.26f, 3.91f},//31
    {2.00f, -1.30f, 3.94f},//32
    {1.97f, -1.33f, 3.97f},//33
    {1.93f, -1.37f, 3.99f},//34
    {1.90f, -1.41f, 4.02f},//35
    {1.87f, -1.45f, 4.04f},//36
    {1.84f, -1.49f, 4.07f},//37
    {1.81f, -1.53f, 4.09f},//38
    {1.78f, -1.57f, 4.12f},//39
    {1.76f, -1.61f, 4.15f},//40
    {1.73f, -1.65f, 4.17f},//41
    {1.71f, -1.69f, 4.20f},//42
    {1.68f, -1.74f, 4.22f},//43
    {1.66f, -1.78f, 4.25f},//44
    {1.64f, -1.82f, 4.27f},//45
    {1.62f, -1.87f, 4.30f},//46
    {1.60f, -1.91f, 4.33f},//47
    {1.58f, -1.96f, 4.35f},//48
    {1.56f, -2.01f, 4.38f},//49
    {1.55f, -2.05f, 4.40f},//50
    {1.53f, -2.10f, 4.43f},//51
    {1.52f, -2.15f, 4.45f},//52
    {1.51f, -2.20f, 4.48f},//53
    {1.50f, -2.25f, 4.51f},//54
    {1.49f, -2.29f, 4.53f},//55
    {1.48f, -2.34f, 4.56f},//56
    {1.47f, -2.39f, 4.58f},//57
    {1.47f, -2.44f, 4.61f},//58
    {1.46f, -2.49f, 4.64f},//59
    {1.46f, -2.54f, 4.66f},//60
    {1.46f, -2.59f, 4.69f},//61
    {1.46f, -2.64f, 4.71f},//62
};

static uint16_t path_index;

//从头开始转，清一次位置环
static void Locate_SkyTurnStart(void)
{
    path_index = 0U;
    pid_reset(&pid_lidar_x);
    pid_reset(&pid_lidar_y);
}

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
        case eLocateGround://取大地：优先雷达锁 x/y，DT35 备用
            locate_source = eLocateByLidar;
            locate_x = 9.755f;
            locate_y = -0.80f;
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

        case eLocateSkyTurn://天空块转弯：雷达世界坐标逐点走
            locate_source = eLocateByLidar;
            Locate_SkyTurnStart();
            break;

        default:
            break;
    }

    //取大地、对准斜坡：雷达没数据就用 DT35 顶
    if ((mode == eLocateGround || mode == eLocateSlopeAlign) && !Locate_Lidar_Ready())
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
    //PE3 天空块对准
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

//天空块转弯进/退，暂时没接手柄
void Locate_SkyTurn(void)
{
    Locate_Enter(eLocateSkyTurn);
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

    //世界坐标系
    world_speed.vx = calc_pid(&pid_lidar_x, lidar.x, locate_x);
    world_speed.vy = calc_pid(&pid_lidar_y, lidar.y, locate_y);
    world_speed.vw = 0.0f;

    //分档限速
    if (locate_mode == eLocateGround)
    {
        if (s > 2.5f)
            allow = 4.3f;
        else if (s > 1.5f)
            allow = 2.0f;
        else if (s > 0.8f)
            allow = 1.0f;
        else if (s > 0.3f)
            allow = 0.4f;
        else
            allow = 0.2f;
    }
    else if (s > 1.0f)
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
            allow = 4.0f;
        else if (s > 0.8f)
            allow = 1.2f;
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

//天空块转弯：前视点跟着走，速度恒 1m/s，朝向用前视点的 yaw
static void Locate_Run_SkyTurn(Speed *body_speed)
{
    const Path_Point *p;
    const uint16_t last = sizeof(path_points) / sizeof(path_points[0]) - 1U;
    float dx, dy, v, acc;
    uint16_t i;

    if (lidar.valid == 0U || (uint32_t)(HAL_GetTick() - lidar.last_ms) > 50U)//雷达掉线就停
    {
        Locate_Exit();
        body_speed->vx = 0.0f;
        body_speed->vy = 0.0f;
        return;
    }

    //过点就往前推，2.5m/s 一拍可能跨好几个点
    while (path_index < last &&
           hypotf(path_points[path_index].x - lidar.x, path_points[path_index].y - lidar.y) < 0.10f)
    {
        path_index++;
    }

    if (hypotf(path_points[last].x - lidar.x, path_points[last].y - lidar.y) < 0.10f)//到终点了
    {
        Locate_Exit();
        body_speed->vx = 0.0f;
        body_speed->vy = 0.0f;
        return;
    }

    //往前找预瞄点：从车到当前点的距离开始，沿点表累加到 0.6m
    i = path_index;
    acc = hypotf(path_points[i].x - lidar.x, path_points[i].y - lidar.y);

    while (i < last && acc < 0.6f)
    {
        acc += hypotf(path_points[i + 1U].x - path_points[i].x, path_points[i + 1U].y - path_points[i].y);
        i++;
    }

    p = &path_points[i];

    car_angle.target_angle = wrap_pi(p->yaw);//朝向取预瞄点的 yaw

    dx = p->x - lidar.x;
    dy = p->y - lidar.y;
    v = hypotf(dx, dy);

    if (v > 0.001f)//速度大小固定 1m/s，方向指向预瞄点
    {
        world_speed.vx = dx / v * 1.0f;
        world_speed.vy = dy / v * 1.0f;
    }
    else
    {
        world_speed.vx = 0.0f;
        world_speed.vy = 0.0f;
    }
    world_speed.vw = 0.0f;

    World_to_body(&world_speed, body_speed, car_angle.actual_angle);
}
//按定位源锁距：DT35 走 mm，lidar 走世界系 m
void Locate_Run(Speed *body_speed)
{
    if (locate_mode == eLocateIdle)//没触发
        return;

    if (locate_mode == eLocateSkyTurn)//天空块转弯：世界坐标逐点走
    {
        Locate_Run_SkyTurn(body_speed);
        return;
    }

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
