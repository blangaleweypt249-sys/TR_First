#include "location_task.h"
#include "mymain.h"
#include "WpLib.h"
#include "init_task.h"
#include "Up_control.h"
#include "net_task.h"

//定距目标
/*==================== 定位状态 ====================*/
float locate_left_dis;
float locate_front_dis;
float locate_x;
float locate_y;

Locate_Mode locate_mode;//定距状态
Locate_Source locate_source = eLocateByDt35;//当前定位源

PID pid_lidar_x;
PID pid_lidar_y;

typedef struct
{
    float x;
    float y;
    float yaw;
}Path_Point;

/*==================== 点位表：红场 ====================*/
//天空块对准 first 路径点
static const Path_Point R_path_points_first[] =
{
    {2.80f, -0.75f, 3.14f},//1
    {2.76f, -0.75f, 3.17f},//2
    {2.72f, -0.75f, 3.20f},//3
    {2.69f, -0.76f, 3.23f},//4
    {2.65f, -0.76f, 3.26f},//5
    {2.61f, -0.77f, 3.29f},//6
    {2.57f, -0.77f, 3.32f},//7
    {2.53f, -0.78f, 3.35f},//8
    {2.49f, -0.79f, 3.37f},//9
    {2.45f, -0.80f, 3.40f},//10
    {2.41f, -0.81f, 3.43f},//11
    {2.37f, -0.82f, 3.46f},//12
    {2.34f, -0.83f, 3.49f},//13
    {2.30f, -0.85f, 3.52f},//14
    {2.26f, -0.86f, 3.55f},//15
    {2.23f, -0.88f, 3.58f},//16
    {2.19f, -0.90f, 3.61f},//17
    {2.16f, -0.91f, 3.64f},//18
    {2.12f, -0.93f, 3.67f},//19
    {2.09f, -0.95f, 3.69f},//20
    {2.05f, -0.98f, 3.72f},//21
    {2.02f, -1.00f, 3.75f},//22
    {1.99f, -1.02f, 3.78f},//23
    {1.96f, -1.05f, 3.81f},//24
    {1.93f, -1.07f, 3.84f},//25
    {1.90f, -1.10f, 3.87f},//26
    {1.87f, -1.12f, 3.90f},//27
    {1.84f, -1.15f, 3.93f},//28
    {1.81f, -1.18f, 3.96f},//29
    {1.78f, -1.21f, 3.99f},//30
    {1.76f, -1.24f, 4.01f},//31
    {1.73f, -1.27f, 4.04f},//32
    {1.71f, -1.30f, 4.07f},//33
    {1.68f, -1.33f, 4.10f},//34
    {1.66f, -1.37f, 4.13f},//35
    {1.64f, -1.40f, 4.16f},//36
    {1.62f, -1.43f, 4.19f},//37
    {1.60f, -1.47f, 4.22f},//38
    {1.58f, -1.50f, 4.25f},//39
    {1.57f, -1.54f, 4.28f},//40
    {1.55f, -1.58f, 4.31f},//41
    {1.53f, -1.61f, 4.33f},//42
    {1.52f, -1.65f, 4.36f},//43
    {1.51f, -1.69f, 4.39f},//44
    {1.49f, -1.73f, 4.42f},//45
    {1.48f, -1.76f, 4.45f},//46
    {1.47f, -1.80f, 4.48f},//47
    {1.47f, -1.84f, 4.51f},//48
    {1.46f, -1.88f, 4.54f},//49
    {1.45f, -1.92f, 4.57f},//50
    {1.45f, -1.96f, 4.60f},//51
    {1.44f, -2.00f, 4.63f},//52
    {1.44f, -2.04f, 4.65f},//53
    {1.44f, -2.08f, 4.68f},//54
    {1.44f, -2.12f, 4.7124f},//55
};

//天空块对准 second 路径点
static const Path_Point R_path_points_second[] =
{
    {2.80f, -0.75f, 3.14f},//1
    {2.77f, -0.75f, 3.17f},//2
    {2.73f, -0.75f, 3.19f},//3
    {2.69f, -0.76f, 3.22f},//4
    {2.65f, -0.76f, 3.24f},//5
    {2.61f, -0.76f, 3.27f},//6
    {2.57f, -0.77f, 3.29f},//7
    {2.53f, -0.78f, 3.32f},//8
    {2.49f, -0.78f, 3.34f},//9
    {2.45f, -0.79f, 3.37f},//10
    {2.41f, -0.80f, 3.39f},//11
    {2.38f, -0.81f, 3.42f},//12
    {2.34f, -0.82f, 3.44f},//13
    {2.30f, -0.83f, 3.47f},//14
    {2.26f, -0.85f, 3.49f},//15
    {2.23f, -0.86f, 3.52f},//16
    {2.19f, -0.88f, 3.54f},//17
    {2.15f, -0.89f, 3.57f},//18
    {2.12f, -0.91f, 3.59f},//19
    {2.08f, -0.93f, 3.62f},//20
    {2.05f, -0.94f, 3.64f},//21
    {2.01f, -0.96f, 3.67f},//22
    {1.98f, -0.98f, 3.69f},//23
    {1.95f, -1.00f, 3.72f},//24
    {1.91f, -1.03f, 3.74f},//25
    {1.88f, -1.05f, 3.76f},//26
    {1.85f, -1.07f, 3.79f},//27
    {1.82f, -1.10f, 3.81f},//28
    {1.79f, -1.12f, 3.84f},//29
    {1.76f, -1.15f, 3.86f},//30
    {1.73f, -1.17f, 3.89f},//31
    {1.70f, -1.20f, 3.91f},//32
    {1.67f, -1.23f, 3.94f},//33
    {1.65f, -1.26f, 3.96f},//34
    {1.62f, -1.29f, 3.99f},//35
    {1.59f, -1.32f, 4.01f},//36
    {1.57f, -1.35f, 4.04f},//37
    {1.55f, -1.38f, 4.06f},//38
    {1.52f, -1.41f, 4.09f},//39
    {1.50f, -1.44f, 4.11f},//40
    {1.48f, -1.47f, 4.14f},//41
    {1.46f, -1.51f, 4.16f},//42
    {1.44f, -1.54f, 4.19f},//43
    {1.42f, -1.58f, 4.21f},//44
    {1.40f, -1.61f, 4.24f},//45
    {1.38f, -1.65f, 4.26f},//46
    {1.36f, -1.68f, 4.29f},//47
    {1.35f, -1.72f, 4.31f},//48
    {1.33f, -1.75f, 4.34f},//49
    {1.32f, -1.79f, 4.36f},//50
    {1.31f, -1.83f, 4.39f},//51
    {1.30f, -1.87f, 4.41f},//52
    {1.28f, -1.90f, 4.44f},//53
    {1.27f, -1.94f, 4.46f},//54
    {1.26f, -1.98f, 4.49f},//55
    {1.26f, -2.02f, 4.51f},//56
    {1.25f, -2.06f, 4.54f},//57
    {1.24f, -2.10f, 4.56f},//58
    {1.24f, -2.14f, 4.59f},//59
    {1.23f, -2.17f, 4.61f},//60
    {1.23f, -2.21f, 4.64f},//61
    {1.23f, -2.25f, 4.66f},//62
    {1.23f, -2.29f, 4.69f},//63
    {1.22f, -2.33f, 4.7124f},//64
};

//第一次取天空块
static const float R_skyturn_pos_first[2][2] =
{
    {8.67f, -0.76f},//第一点
    {1.437f, -4.462f},//第二点
};

//第二次取天空块
static const float R_skyturn_pos_second[2][2] =
{
    {8.67f, -0.76f},//第一点
    {1.224f, -4.69f},//第二点
};

//单点目标
static const float R_ground_pos[2] = {9.754f, -0.725f};//取大地
static const float R_spirit_pos[2] = {9.303f, -5.051f};//取灵石
static const float R_slope_align_pos[2] = {8.66f, -2.03f};//对准斜坡坡口外 0.5m

//自动放天空块：先去第一个点放右臂，等 1s 再去第二个点放左臂
static const float R_put_sky_pos[2][2] =
{
    {4.60f, -2.06f},
    {4.97f, -2.07f},
};

//斜坡点位
static const float R_ramp_pos[2][2] =
{
    {9.00f, -2.02f},//斜坡底
    {5.01f, -2.02f},//斜坡顶
};

/*==================== 模式状态 ====================*/
//第一次、第二次取天空块的路线状态
static SkyTurn skyturn_first =
{
    .step = eSkyTurnFirst,
    .reach = 0.20f,
    .pid_reach = 0.005f,
    .dir = eSkyTurnGo,
};

static SkyTurn skyturn_second =
{
    .step = eSkyTurnFirst,
    .reach = 0.20f,
    .pid_reach = 0.005f,
    .dir = eSkyTurnGo,
};

static Ramp ramp =
{
    .dir = eRampUp,
    .target = eRampTop,
    .speed = 3.0f,
    .slow_dist = 0.8f,
    .up_slow = 2.0f,
    .down_slow = 2.0f,
    .push = 0.2f,
    .reach = 0.05f,
};

//自动放天空块
static PutSky_Step put_sky_step;//自动放天空块阶段
static uint8_t put_sky_still;//到位连续拍数
static uint8_t put_sky_slide_home;//右臂回零 0.5s 后再回滑台
static uint32_t put_sky_tick;//放完的时刻
static uint32_t put_sky_off_tick;//雷达掉线开始时刻，0 表示没断

/*==================== 内部接口声明 ====================*/
static uint8_t Locate_Lidar_Ready(void);
static uint8_t Locate_Dt35_Ready(Locate_Mode mode);
static uint8_t Locate_Ramp_Allow(Locate_Mode mode);
static uint8_t Locate_Enter(Locate_Mode mode);
static void Locate_RampKey(void);
static void SkyTurn_Start(SkyTurn *sky, const Path_Point *path, uint16_t count,
                          const float pos[2][2], Locate_Mode mode);
static void Locate_Run_Lidar(Speed *body_speed);
static void Locate_Run_Ramp(Speed *body_speed);
static void Locate_Run_Dt35(Speed *body_speed);
static void Pure_Pursuit(const Path_Point *path, uint16_t count, float v_max, float ld_min,
                         SkyTurn *sky);
static void Locate_Run_SkyTurn_Go(SkyTurn *sky, const Path_Point *path, uint16_t count,
                                  const float pos[2][2], Speed *body_speed);
static void Locate_Run_SkyTurn_Back(SkyTurn *sky, const Path_Point *path, uint16_t count,
                                    const float pos[2][2], Speed *body_speed);
static void Locate_Run_PutSky(Speed *body_speed);

/*==================== 任务入口 ====================*/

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

/*==================== 对外入口 ====================*/

//按键：进定位顺手取块开吸盘
void Locate_Key(void)
{
    //PE3 天空块对准 first
    if (Handle_KeyRelease(eKeyRight2))
        Locate_SkyTurn_First();

    //PE1 灵石
    if (Handle_KeyRelease(eKeyRight3))
        Locate_Enter(eLocateSpirit);

    //PE4 取大地
    if (Handle_KeyRelease(eKeyRight1))
    {
        if (Locate_Enter(eLocateGround))
            Arm_SuckGround1();//取地面：用竖直取位姿
    }

    //PB7 上下斜坡：第一次上坡，再按下坡
    if (Handle_KeyRelease(eKeyRight5))
        Locate_RampKey();

    //PE0 对准斜坡
    if (Handle_KeyRelease(eKeyRight4))
        Locate_Enter(eLocateSlopeAlign);
}

//按定位源锁距：DT35 走 mm，lidar 走世界系 m
void Locate_Run(Speed *body_speed)
{
    if (locate_mode == eLocateIdle)//没触发
        return;

    if (Locate_Ramp_Allow(locate_mode) == 0U)//进坡后其他定位退掉
    {
        Locate_Exit();
        return;
    }

    if (locate_mode == eLocateSpirit)//灵石：优先雷达、掉线切左 DT35
    {
        Locate_Source source = eLocateByLidar;
        float yaw_target = -PI / 2.0f;
        float yaw_err = wrap_pi(yaw_target - car_angle.actual_angle);

        if (!Locate_Lidar_Ready())
            source = eLocateByDt35;

        if (source != locate_source)
        {
            locate_source = source;
            pid_reset(&pid_lidar_x);
            pid_reset(&pid_lidar_y);
            pid_reset(&pid_dt35_left);
        }

        //朝 -90° 转，目标超前量比斜坡对准的 0.625 小，转得稍慢一点
        if (fabsf(yaw_err) > 0.5f)
            car_angle.target_angle = wrap_pi(car_angle.actual_angle + ((yaw_err > 0.0f) ? 0.5f : -0.5f));
        else
            car_angle.target_angle = yaw_target;
    }

    if (locate_mode == eLocateSkyTurnFirst)//天空块对准first
    {
        const uint16_t count = sizeof(R_path_points_first) / sizeof(R_path_points_first[0]);

        if (skyturn_first.dir == eSkyTurnGo)
            Locate_Run_SkyTurn_Go(&skyturn_first, R_path_points_first, count, R_skyturn_pos_first, body_speed);
        else
            Locate_Run_SkyTurn_Back(&skyturn_first, R_path_points_first, count, R_skyturn_pos_first, body_speed);
        return;
    }

    if (locate_mode == eLocateSkyTurnSecond)//天空块对准second
    {
        const uint16_t count = sizeof(R_path_points_second) / sizeof(R_path_points_second[0]);

        if (skyturn_second.dir == eSkyTurnGo)
            Locate_Run_SkyTurn_Go(&skyturn_second, R_path_points_second, count, R_skyturn_pos_second, body_speed);
        else
            Locate_Run_SkyTurn_Back(&skyturn_second, R_path_points_second, count, R_skyturn_pos_second, body_speed);
        return;
    }

    if (locate_mode == eLocatePutSky)//自动放天空块
    {
        Locate_Run_PutSky(body_speed);
        return;
    }

    if (locate_mode == eLocateRamp)//上下斜坡
    {
        Locate_Run_Ramp(body_speed);
        return;
    }

    if (locate_source == eLocateByLidar)
        Locate_Run_Lidar(body_speed);
    else
        Locate_Run_Dt35(body_speed);
}

void Auto_PutSky(void)
{
    if (lidar.valid == 0U || Locate_RampOn(lidar.x, lidar.y) == 0U)//必须在坡上
        return;

    Locate_Exit();//进来先把别的定位（含 DT35）停掉

    locate_mode = eLocatePutSky;
    locate_source = eLocateByLidar;

    Arm_SuckSky2();//两臂摆到取天空块姿态并吸住
    right_arm.slide_target = 420.0f;//右臂滑台到 420

    put_sky_step = ePutSkyPoint1;
    put_sky_still = 0U;
    put_sky_slide_home = 0U;
    put_sky_tick = HAL_GetTick();
    put_sky_off_tick = 0U;

    pid_reset(&pid_lidar_x);
    pid_reset(&pid_lidar_y);
}

//天空块对准 first：第一次正跑，再按倒跑
void Locate_SkyTurn_First(void)
{
    const uint16_t count = sizeof(R_path_points_first) / sizeof(R_path_points_first[0]);

    SkyTurn_Start(&skyturn_first, R_path_points_first, count, R_skyturn_pos_first, eLocateSkyTurnFirst);
}

//天空块对准 second：第一次正跑，再按倒跑，只换第二点
void Locate_SkyTurn_Second(void)
{
    const uint16_t count = sizeof(R_path_points_second) / sizeof(R_path_points_second[0]);

    SkyTurn_Start(&skyturn_second, R_path_points_second, count, R_skyturn_pos_second, eLocateSkyTurnSecond);
}

//天空块对准方向：0 正跑 1 倒跑，不在天空块对准时返回 0
uint8_t Locate_SkyDir(void)
{
    if (locate_mode == eLocateSkyTurnFirst)
        return (uint8_t)skyturn_first.dir;

    if (locate_mode == eLocateSkyTurnSecond)
        return (uint8_t)skyturn_second.dir;

    return 0U;
}

//退出所有定位模式（DT35 和 lidar）
void Locate_Exit(void)
{
    locate_mode = eLocateIdle;
}

//一键取消：退出当前定位；上下斜坡切到另一方向，下次按还能接着换向跑
void Locate_Cancel(void)
{
    if (locate_mode == eLocateRamp)
        ramp.dir = (ramp.dir == eRampUp) ? eRampDown : eRampUp;
    Locate_Exit();
}

//定位中：任何定位模式开着
uint8_t Locate_Busy(void)
{
    return (locate_mode != eLocateIdle) ? 1U : 0U;
}

/*==================== 模式进入与切换 ====================*/

//进模式：填目标、查定位源、做初始化，返回 1 表示这次是进入
static uint8_t Locate_Enter(Locate_Mode mode)
{
    if (locate_mode == mode)//再按一次就退出
    {
        Locate_Exit();
        return 0U;
    }

    if (Locate_Ramp_Allow(mode) == 0U)//坡内其他定位不进
        return 0U;

    switch (mode)
    {
        case eLocateGround://取大地：优先雷达锁 x/y，DT35 备用
            locate_source = eLocateByLidar;
            locate_x = R_ground_pos[0];
            locate_y = R_ground_pos[1];
            locate_front_dis = 271.0f;
            locate_left_dis = 280.3f;
            break;

        case eLocateSpirit://灵石：优先雷达锁 x/y，雷达掉线才用左 DT35
            locate_source = eLocateByLidar;
            locate_x = R_spirit_pos[0];
            locate_y = R_spirit_pos[1];
            locate_left_dis = 1460.0f;
            break;

        case eLocateRamp://上下斜坡：雷达走底/顶两个点
            locate_source = eLocateByLidar;
            break;

        case eLocateSlopeAlign://对准斜坡：雷达锁 x/y，DT35 备用
            locate_source = eLocateByLidar;
            locate_x = R_slope_align_pos[0];
            locate_y = R_slope_align_pos[1];
            locate_left_dis = 1694.0f;
            break;

        case eLocateSkyTurnFirst://天空块对准 first：第一点→路径起点→原路径→第二点
        case eLocateSkyTurnSecond://天空块对准 second：第二点不同
            locate_source = eLocateByLidar;
            break;

        default:
            break;
    }

    //取大地、对准斜坡、取灵石：雷达没数据才用 DT35 顶
    if ((mode == eLocateGround || mode == eLocateSlopeAlign || mode == eLocateSpirit) && !Locate_Lidar_Ready())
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

    if (mode == eLocateSpirit)
        car_angle.target_angle = -PI / 2.0f;

    if (mode == eLocateSlopeAlign)
        car_angle.target_angle = car_angle.actual_angle;//对坡不改朝向，雷达分支里再往 +180° 转

    pid_reset(&pid_lidar_x);
    pid_reset(&pid_lidar_y);
    pid_reset(&pid_dt35_front);
    pid_reset(&pid_dt35_left);

    return 1U;
}

//上下斜坡键：第一次上坡，再按下坡，必须在坡上触发
static void Locate_RampKey(void)
{
    Ramp_Dir dir, old_dir;
    float dx, dy, d, t;
    float p0x, p0y, p1x, p1y;
    const float (*pos)[2];

    if (Locate_Lidar_Ready() == 0U || Locate_RampOn(lidar.x, lidar.y) == 0U)//不在坡上不触发
        return;

    dir = ramp.dir;
    if (locate_mode == eLocateRamp)//正在跑再按就换方向
        dir = (dir == eRampUp) ? eRampDown : eRampUp;

    if (locate_mode == eLocateRamp)
        Locate_Exit();

    old_dir = ramp.dir;
    ramp.dir = dir;
    if (Locate_Enter(eLocateRamp) == 0U)
    {
        ramp.dir = old_dir;
        return;
    }

    //底=0 顶=1，看车在路线哪一段
    pos = R_ramp_pos;
    p0x = pos[0][0];
    p0y = pos[0][1];
    p1x = pos[1][0];
    p1y = pos[1][1];
    dx = p1x - p0x;
    dy = p1y - p0y;
    t = ((lidar.x - p0x) * dx + (lidar.y - p0y) * dy) / (dx * dx + dy * dy);
    if (dir == eRampUp)
    {
        d = hypotf(p0x - lidar.x, p0y - lidar.y);
        if (t <= 0.0f && d >= ramp.reach)//还没到底，先去底
            ramp.target = eRampBottom;
        else
            ramp.target = eRampTop;//中间或过了底直接去顶
    }
    else
    {
        d = hypotf(p1x - lidar.x, p1y - lidar.y);
        if (t >= 1.0f && d >= ramp.reach)//还没到顶，先去顶
            ramp.target = eRampTop;
        else
            ramp.target = eRampBottom;//中间直接到底
    }
}

//第一次正跑，再按倒跑，到位自动切下一次方向
static void SkyTurn_Start(SkyTurn *sky, const Path_Point *path, uint16_t count,
                          const float pos[2][2], Locate_Mode mode)
{
    SkyTurn_Dir dir, old_dir;
    float ax, ay, bx, by, dx, dy, t, t_raw, px, py, dist2;
    float min_dist = 1e9f;
    uint16_t i;

    if (Locate_Lidar_Ready() == 0U)//雷达不在线不触发
        return;

    dir = sky->dir;
    if (locate_mode == mode)//正在跑再按就换方向
        dir = (dir == eSkyTurnGo) ? eSkyTurnBack : eSkyTurnGo;

    if (dir == eSkyTurnGo)
    {
        //找车贴在哪一段路线，算离路线多远
        sky->seg = 0U;
        sky->t = 0.0f;
        for (i = 0U; i <= count; i++)
        {
            if (i == 0U)
            {
                ax = pos[0][0];
                ay = pos[0][1];
                bx = path[0].x;
                by = path[0].y;
            }
            else if (i == count)
            {
                ax = path[count - 1U].x;
                ay = path[count - 1U].y;
                bx = pos[1][0];
                by = pos[1][1];
            }
            else
            {
                ax = path[i - 1U].x;
                ay = path[i - 1U].y;
                bx = path[i].x;
                by = path[i].y;
            }
            dx = bx - ax;
            dy = by - ay;
            t_raw = ((lidar.x - ax) * dx + (lidar.y - ay) * dy) / (dx * dx + dy * dy);
            if (t_raw < 0.0f)
                t = 0.0f;
            else if (t_raw > 1.0f)
                t = 1.0f;
            else
                t = t_raw;
            px = ax + t * dx;
            py = ay + t * dy;
            dist2 = (lidar.x - px) * (lidar.x - px) + (lidar.y - py) * (lidar.y - py);
            if (dist2 < min_dist)
            {
                min_dist = dist2;
                sky->seg = i;
                sky->t = t_raw;
            }
        }
        sky->off = sqrtf(min_dist);

        dx = pos[0][0] - lidar.x;
        dy = pos[0][1] - lidar.y;
        if (sky->off > 0.10f && hypotf(dx, dy) > 1.0f)
            return;//不在路径上又离第一点超过 1m
    }
    else
    {
        dx = pos[1][0] - lidar.x;
        dy = pos[1][1] - lidar.y;
        if (hypotf(dx, dy) > 0.5f)
            return;//倒跑只在第二点 0.5m 内触发
    }

    if (locate_mode == mode)
        Locate_Exit();

    old_dir = sky->dir;
    sky->dir = dir;
    if (Locate_Enter(mode) == 0U)
    {
        sky->dir = old_dir;
        return;
    }

    sky->path_index = 0U;
    sky->path_target = 0U;
    sky->path_ld = 0.0f;
    if (dir == eSkyTurnBack)
    {
        sky->path_index = count - 1U;
        sky->path_target = count - 1U;
        sky->step = eSkyTurnBackPath;
        sky->back_start_x = lidar.x;
        sky->back_start_y = lidar.y;
        sky->home_done = 0U;
    }
    else if (sky->seg == 0U)//第一点之前或去第一点路上
    {
        if (sky->t <= 0.0f)
            sky->step = eSkyTurnFirst;
        else
            sky->step = eSkyTurnStart;//第一点到起点之间，下一目标起点
    }
    else if (sky->seg == count)//终点到第二点之间，下一目标第二点
    {
        sky->step = eSkyTurnSecond;
    }
    else//在路径点中间，下一目标取这一段后面的点
    {
        sky->step = eSkyTurnPath;
        sky->path_index = sky->seg - 1U;
        sky->path_target = (sky->t > 0.0f) ? sky->seg : (sky->seg - 1U);
    }
}

/*==================== 各模式运行 ====================*/

//lidar 定位：世界系 x/y 锁到目标，最后统一转车身
static void Locate_Run_Lidar(Speed *body_speed)
{
    float allow, s;
    float yaw_target;

    if (!Locate_Lidar_Ready())//雷达掉线：停车等重连，保持当前定位
    {
        world_speed.vx = 0.0f;
        world_speed.vy = 0.0f;
        world_speed.vw = 0.0f;
        body_speed->vx = 0.0f;
        body_speed->vy = 0.0f;
        body_speed->vw = 0.0f;
        return;
    }

    s = hypotf(locate_x - lidar.x, locate_y - lidar.y);//离目标还有多远，m

    if (locate_mode == eLocateSpirit && s <= 0.005f)//灵石到位：退出定位，取灵石
    {
        car_angle.target_angle = -PI / 2.0f;//到位后朝向保持 -90°
        Locate_Exit();
        Arm_SuckSpirit();
        world_speed.vx = 0.0f;
        world_speed.vy = 0.0f;
        world_speed.vw = 0.0f;
        body_speed->vx = 0.0f;
        body_speed->vy = 0.0f;
        body_speed->vw = 0.0f;
        return;
    }

    if (locate_mode == eLocateGround && s <= 0.005f)//取大地到位：退出定位
    {
        Locate_Exit();
        world_speed.vx = 0.0f;
        world_speed.vy = 0.0f;
        world_speed.vw = 0.0f;
        body_speed->vx = 0.0f;
        body_speed->vy = 0.0f;
        body_speed->vw = 0.0f;
        return;
    }

    if (locate_mode == eLocateSlopeAlign && s < 0.10f)//差不多到了直接退
    {
        yaw_target = PI;
        car_angle.target_angle = yaw_target;//到位直接给 180°
        if (fabsf(wrap_pi(yaw_target - car_angle.actual_angle)) < 0.03f)//yaw 也对准才退
            Locate_Exit();
        world_speed.vx = 0.0f;
        world_speed.vy = 0.0f;
        world_speed.vw = 0.0f;
        body_speed->vx = 0.0f;
        body_speed->vy = 0.0f;
        body_speed->vw = 0.0f;
        return;
    }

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
    else if (locate_mode == eLocateSpirit)//灵石：最高 2.5m/s，近了降速
    {
        if (s > 1.0f)
            allow = 2.5f;
        else if (s > 0.3f)
            allow = 1.0f;
        else
            allow = 0.30f;
    }
    else if (s > 1.0f)//斜坡对准
        allow = 2.5f;
    else if (s > 0.3f)//近了降速
        allow = 1.0f;
    else
        allow = 0.30f;

    if (world_speed.vx > allow)
        world_speed.vx = allow;
    else if (world_speed.vx < -allow)
        world_speed.vx = -allow;

    if (world_speed.vy > allow)
        world_speed.vy = allow;
    else if (world_speed.vy < -allow)
        world_speed.vy = -allow;

    if (locate_mode == eLocateSlopeAlign)//车头按对称方向转到 180°
    {
        float to_pi;

        yaw_target = PI;
        to_pi = wrap_pi(yaw_target - car_angle.actual_angle);

        if (fabsf(to_pi) < 0.55f)//到 180° 附近了，目标直接给 180°
            car_angle.target_angle = yaw_target;
        else
            car_angle.target_angle = wrap_pi(car_angle.actual_angle + 0.55f);//正方向压过去
    }

    World_to_body(&world_speed, body_speed, car_angle.actual_angle);
}

//上下斜坡：PID 去当前目标点，到点换点或退出
static void Locate_Run_Ramp(Speed *body_speed)
{
    float target_x, target_y;
    float dx, dy, d, speed;
    const float (*pos)[2];

    pos = R_ramp_pos;

    if (!Locate_Lidar_Ready())//雷达掉线：停车等重连，保持当前斜坡点
    {
        world_speed.vx = 0.0f;
        world_speed.vy = 0.0f;
        world_speed.vw = 0.0f;
        body_speed->vx = 0.0f;
        body_speed->vy = 0.0f;
        body_speed->vw = 0.0f;
        return;
    }

    if (ramp.target == eRampBottom)
    {
        target_x = pos[0][0];
        target_y = pos[0][1];
    }
    else
    {
        target_x = pos[1][0];
        target_y = pos[1][1];
    }

    dx = target_x - lidar.x;
    dy = target_y - lidar.y;
    d = hypotf(dx, dy);
    if (d < ramp.reach)//到当前目标点了
    {
        world_speed.vx = 0.0f;
        world_speed.vy = 0.0f;
        world_speed.vw = 0.0f;
        body_speed->vx = 0.0f;
        body_speed->vy = 0.0f;
        body_speed->vw = 0.0f;

        if ((ramp.dir == eRampUp && ramp.target == eRampTop) ||
            (ramp.dir == eRampDown && ramp.target == eRampBottom))//到最终点了
        {
            ramp.dir = (ramp.dir == eRampUp) ? eRampDown : eRampUp;//切下一次方向
            Locate_Exit();
        }
        else//去下一个点
        {
            ramp.target = (ramp.dir == eRampUp) ? eRampTop : eRampBottom;
            pid_reset(&pid_lidar_x);
            pid_reset(&pid_lidar_y);
        }
        return;
    }

    world_speed.vx = calc_pid(&pid_lidar_x, lidar.x, target_x);
    world_speed.vy = calc_pid(&pid_lidar_y, lidar.y, target_y);
    world_speed.vw = 0.0f;
    if (ramp.dir == eRampUp && ramp.target == eRampTop)//上坡抵消重力
        world_speed.vx -= ramp.push;

    speed = ramp.speed;
    if (ramp.dir == eRampDown)//下坡分档减速，留惯性余量
    {
        if (d > 2.5f)
            speed = 3.0f;
        else if (d > 1.5f)
            speed = 2.5f;
        else if (d > 0.8f)
            speed = ramp.down_slow;
        else if (d > 0.3f)
            speed = 1.0f;
        else
            speed = 0.4f;
    }
    else if (d < ramp.slow_dist)//上坡提前减速
        speed = ramp.up_slow;

    if (world_speed.vx > speed)
        world_speed.vx = speed;
    else if (world_speed.vx < -speed)
        world_speed.vx = -speed;

    if (world_speed.vy > speed)
        world_speed.vy = speed;
    else if (world_speed.vy < -speed)
        world_speed.vy = -speed;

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
        float left_s;

        if (dt35_front.actual_dt35_distance < 20.0f || dt35_left.actual_dt35_distance < 20.0f)//没数据
            return;

        s = fabsf(dt35_front.actual_dt35_distance - locate_front_dis) / 1000.0f;
        left_s = fabsf(dt35_left.actual_dt35_distance - locate_left_dis) / 1000.0f;
        if (s <= 0.005f && left_s <= 0.005f)//前后、左右都在 0.005m 内：到位退出
        {
            Locate_Exit();
            body_speed->vx = 0.0f;
            body_speed->vy = 0.0f;
            body_speed->vw = 0.0f;
            return;
        }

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

//天空块正跑：第一点→路径起点→原路径→第二点
static void Locate_Run_SkyTurn_Go(SkyTurn *sky, const Path_Point *path, uint16_t count,
                                  const float pos[2][2], Speed *body_speed)
{
    float dx, dy, d, limit;

    if (!Locate_Lidar_Ready())//雷达掉线：停车等重连，保持当前天空块阶段
    {
        world_speed.vx = 0.0f;
        world_speed.vy = 0.0f;
        world_speed.vw = 0.0f;
        body_speed->vx = 0.0f;
        body_speed->vy = 0.0f;
        body_speed->vw = 0.0f;
        return;
    }

    switch (sky->step)
    {
        case eSkyTurnFirst://先去第一点
            dx = pos[0][0] - lidar.x;
            dy = pos[0][1] - lidar.y;
            d = hypotf(dx, dy);
            car_angle.target_angle = wrap_pi(path[0].yaw);
            if (d < sky->reach)
            {
                world_speed.vx = 0.0f;
                world_speed.vy = 0.0f;
                world_speed.vw = 0.0f;
                sky->step = eSkyTurnStart;
            }
            else
            {
                world_speed.vx = dx / d * 1.5f;
                world_speed.vy = dy / d * 1.5f;
                world_speed.vw = 0.0f;
            }
            break;

        case eSkyTurnStart://第一点去路径起点
            dx = path[0].x - lidar.x;
            dy = path[0].y - lidar.y;
            d = hypotf(dx, dy);
            car_angle.target_angle = wrap_pi(path[0].yaw);
            limit = (d < 1.0f) ? 2.5f : 4.0f;//快到起点降速
            if (d < sky->reach)
            {
                world_speed.vx = 0.0f;
                world_speed.vy = 0.0f;
                world_speed.vw = 0.0f;
                sky->path_index = 0U;
                sky->path_target = 0U;
                sky->step = eSkyTurnPath;
            }
            else
            {
                world_speed.vx = dx / d * limit;
                world_speed.vy = dy / d * limit;
                world_speed.vw = 0.0f;
            }
            break;

        case eSkyTurnPath://跑原路径
            dx = path[count - 1U].x - lidar.x;
            dy = path[count - 1U].y - lidar.y;
            if (hypotf(dx, dy) < sky->reach)//路径跑完
            {
                sky->step = eSkyTurnSecond;
                pid_reset(&pid_lidar_x);
                pid_reset(&pid_lidar_y);
                world_speed.vx = 0.0f;
                world_speed.vy = 0.0f;
                world_speed.vw = 0.0f;
                break;
            }
            Pure_Pursuit(path, count, 2.3f, 0.1f, sky);
            break;

        case eSkyTurnSecond://路径终点去第二点
            dx = pos[1][0] - lidar.x;
            dy = pos[1][1] - lidar.y;
            car_angle.target_angle = wrap_pi(path[count - 1U].yaw);
            if (hypotf(dx, dy) < sky->pid_reach)
            {
                world_speed.vx = 0.0f;
                world_speed.vy = 0.0f;
                world_speed.vw = 0.0f;
                pid_reset(&pid_lidar_x);
                pid_reset(&pid_lidar_y);
                car_angle.target_angle = car_angle.actual_angle;//到终点后保持当前朝向
                sky->dir = eSkyTurnBack;//下次按倒着跑
                Locate_Exit();
                Arm_SuckSky2();//摆取天空块位姿，双吸盘开
            }
            else
            {
                world_speed.vx = calc_pid(&pid_lidar_x, lidar.x, pos[1][0]);
                world_speed.vy = calc_pid(&pid_lidar_y, lidar.y, pos[1][1]);
                world_speed.vw = 0.0f;
                if (world_speed.vx > 2.0f)
                    world_speed.vx = 2.0f;
                else if (world_speed.vx < -2.0f)
                    world_speed.vx = -2.0f;
                if (world_speed.vy > 2.0f)
                    world_speed.vy = 2.0f;
                else if (world_speed.vy < -2.0f)
                    world_speed.vy = -2.0f;
            }
            break;

        default:
            break;
    }

    World_to_body(&world_speed, body_speed, car_angle.actual_angle);
}

//天空块路线倒跑：第二点→路径终点→原路径倒着→第一点
static void Locate_Run_SkyTurn_Back(SkyTurn *sky, const Path_Point *path, uint16_t count,
                                    const float pos[2][2], Speed *body_speed)
{
    float dx, dy, d, allow;

    if (!Locate_Lidar_Ready())//雷达掉线：停车等重连，保持当前天空块阶段
    {
        world_speed.vx = 0.0f;
        world_speed.vy = 0.0f;
        world_speed.vw = 0.0f;
        body_speed->vx = 0.0f;
        body_speed->vy = 0.0f;
        body_speed->vw = 0.0f;
        return;
    }

    if (sky->home_done == 0U &&
        hypotf(lidar.x - sky->back_start_x, lidar.y - sky->back_start_y) >= 0.1f)//倒跑跑够约 0.1m 再让机械臂回零
    {
        Arm_HomeAll();
        sky->home_done = 1U;
    }

    switch (sky->step)
    {
        case eSkyTurnBackPath://原路径倒着跑
            dx = path[0].x - lidar.x;
            dy = path[0].y - lidar.y;
            if (hypotf(dx, dy) < sky->reach)//到路径起点了
            {
                sky->step = eSkyTurnBackFirst;
                world_speed.vx = 0.0f;
                world_speed.vy = 0.0f;
                world_speed.vw = 0.0f;
                break;
            }
            Pure_Pursuit(path, count, 2.5f, 0.04f, sky);
            break;

        case eSkyTurnBackFirst://PID 去第一点
            dx = pos[0][0] - lidar.x;
            dy = pos[0][1] - lidar.y;
            d = hypotf(dx, dy);
            car_angle.target_angle = wrap_pi(path[0].yaw);
            if (d < sky->pid_reach)
            {
                world_speed.vx = 0.0f;
                world_speed.vy = 0.0f;
                world_speed.vw = 0.0f;
                pid_reset(&pid_lidar_x);
                pid_reset(&pid_lidar_y);
                car_angle.target_angle = car_angle.actual_angle;//到第一点后保持当前朝向
                sky->dir = eSkyTurnGo;//下次按正着跑
                Locate_Exit();
            }
            else
            {
                world_speed.vx = calc_pid(&pid_lidar_x, lidar.x, pos[0][0]);
                world_speed.vy = calc_pid(&pid_lidar_y, lidar.y, pos[0][1]);
                world_speed.vw = 0.0f;

                //分档限速
                if (d > 2.5f)
                    allow = 4.5f;
                else if (d > 0.8f)
                    allow = 2.0f;
                else
                    allow = 1.5f;

                if (world_speed.vx > allow)
                    world_speed.vx = allow;
                else if (world_speed.vx < -allow)
                    world_speed.vx = -allow;
                if (world_speed.vy > allow)
                    world_speed.vy = allow;
                else if (world_speed.vy < -allow)
                    world_speed.vy = -allow;
            }
            break;

        default:
            break;
    }

    World_to_body(&world_speed, body_speed, car_angle.actual_angle);
}

//自动放：PID 到点，0.025m 内稳 25ms 放对应吸盘
static void Locate_Run_PutSky(Speed *body_speed)
{
    float target_x;
    float target_y;
    float dist;
    float limit;
    const float (*pos)[2];

    pos = R_put_sky_pos;

    if (!Locate_Lidar_Ready())//雷达掉线：停车等重连，保持当前放块阶段
    {
        if (put_sky_off_tick == 0U)
            put_sky_off_tick = HAL_GetTick();
        body_speed->vx = 0.0f;
        body_speed->vy = 0.0f;
        body_speed->vw = 0.0f;
        return;
    }
    if (put_sky_off_tick != 0U)//雷达恢复，把断线时间补回等待计时
    {
        put_sky_tick += HAL_GetTick() - put_sky_off_tick;
        put_sky_off_tick = 0U;
    }

    if (put_sky_step == ePutSkyPoint2 || put_sky_step == ePutSkyWait2)
    {
        target_x = pos[1][0];
        target_y = pos[1][1];
    }
    else
    {
        target_x = pos[0][0];
        target_y = pos[0][1];
    }

    dist = hypotf(target_x - lidar.x, target_y - lidar.y);
    limit = (dist > 0.2f) ? 0.5f : 0.25f;//近了慢点对位

    world_speed.vx = calc_pid(&pid_lidar_x, lidar.x, target_x);
    world_speed.vy = calc_pid(&pid_lidar_y, lidar.y, target_y);
    world_speed.vw = 0.0f;

    if (world_speed.vx > limit)
        world_speed.vx = limit;
    else if (world_speed.vx < -limit)
        world_speed.vx = -limit;

    if (world_speed.vy > limit)
        world_speed.vy = limit;
    else if (world_speed.vy < -limit)
        world_speed.vy = -limit;

    World_to_body(&world_speed, body_speed, car_angle.actual_angle);

    if (put_sky_step == ePutSkyWait1 || put_sky_step == ePutSkyWait2)//放完停 1s
    {
        if (put_sky_step == ePutSkyWait1 && put_sky_slide_home == 0U &&
            HAL_GetTick() - put_sky_tick >= 500U)//右臂回零后再回滑台
        {
            Arm_SlideHome();
            put_sky_slide_home = 1U;
        }

        if (HAL_GetTick() - put_sky_tick < 1000U)
            return;

        if (put_sky_step == ePutSkyWait1)
        {
            put_sky_step = ePutSkyPoint2;
            put_sky_still = 0U;
            put_sky_tick = HAL_GetTick();
            return;
        }

        Arm_Home(&left_arm);//左臂回零
        put_sky_step = ePutSkyIdle;
        Locate_Exit();
        return;
    }

    if (dist > 0.025f)//没到位
    {
        put_sky_still = 0U;
        return;
    }

    if (++put_sky_still < 5U)//站住 25ms 才放
        return;

    put_sky_still = 0U;
    put_sky_tick = HAL_GetTick();

    if (put_sky_step == ePutSkyPoint1)
    {
        Arm_Suction(&right_arm, 2U);//放右吸盘
        Arm_Home(&right_arm);//右臂回零
        put_sky_slide_home = 0U;
        put_sky_step = ePutSkyWait1;
        return;
    }

    Arm_Suction(&left_arm, 2U);//放左吸盘
    put_sky_step = ePutSkyWait2;
    return;
}

/*==================== 底层判断与算法 ====================*/

//雷达在线：100Hz 位姿
static uint8_t Locate_Lidar_Ready(void)
{
    if (lidar.valid == 0U)
        return 0U;

    if ((uint32_t)(HAL_GetTick() - lidar.last_ms) > 100U)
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

//雷达在线且在坡内，只准上下斜坡、斜坡对准和放天空块；雷达不在线不拦 DT35
static uint8_t Locate_Ramp_Allow(Locate_Mode mode)
{
    if (Locate_Lidar_Ready() == 0U || Locate_RampOn(lidar.x, lidar.y) == 0U)
        return 1U;

    if (mode == eLocateRamp || mode == eLocateSlopeAlign || mode == eLocatePutSky)
        return 1U;

    return 0U;
}

//pure pursuit：点积判断越过当前点，再沿行进方向选预瞄点
static void Pure_Pursuit(const Path_Point *path, uint16_t count, float v_max, float ld_min,
                         SkyTurn *sky)
{
    const Path_Point *p;
    const uint16_t last = count - 1U;
    const float k = 0.15f;
    float dx, dy, d;
    uint16_t i;

    //1 点积判断是否越过当前路径点，进度只允许沿行进方向推
    sky->path_ld = k * v_max;
    if (sky->path_ld < ld_min)
        sky->path_ld = ld_min;

    if (sky->dir == eSkyTurnGo)
    {
        while (sky->path_index < last)
        {
            const Path_Point *a = &path[sky->path_index];
            const Path_Point *b = &path[sky->path_index + 1U];
            float dot = (b->x - a->x) * (lidar.x - a->x) + (b->y - a->y) * (lidar.y - a->y);

            if (dot < 0.0f)
                break;

            sky->path_index++;
        }

        i = (sky->path_target < sky->path_index) ? sky->path_index : sky->path_target;
        while (i < last &&
               hypotf(path[i].x - lidar.x, path[i].y - lidar.y) < sky->path_ld)
            i++;
    }
    else
    {
        while (sky->path_index > 0U)
        {
            const Path_Point *a = &path[sky->path_index];
            const Path_Point *b = &path[sky->path_index - 1U];
            float dot = (b->x - a->x) * (lidar.x - a->x) + (b->y - a->y) * (lidar.y - a->y);

            if (dot < 0.0f)
                break;

            sky->path_index--;
        }

        i = (sky->path_target > sky->path_index) ? sky->path_index : sky->path_target;
        while (i > 0U &&
               hypotf(path[i].x - lidar.x, path[i].y - lidar.y) < sky->path_ld)
            i--;
    }
    sky->path_target = i;
    p = &path[sky->path_target];

    car_angle.target_angle = wrap_pi(p->yaw);//朝向取该点原来的 yaw

    dx = p->x - lidar.x;
    dy = p->y - lidar.y;
    d = hypotf(dx, dy);

    if (d > 0.001f)//速度大小取 v_max，方向指向预瞄点
    {
        world_speed.vx = dx / d * v_max;
        world_speed.vy = dy / d * v_max;
    }
    else
    {
        world_speed.vx = 0.0f;
        world_speed.vy = 0.0f;
    }
    world_speed.vw = 0.0f;
}

/*==================== 其他接口 ====================*/

uint8_t Locate_RampOn(float x, float y)
{
    return R_RAMP_ON(x, y);
}
