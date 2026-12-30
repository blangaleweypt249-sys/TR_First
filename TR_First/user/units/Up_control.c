#include "Up_control.h"
#include "Handle.h"
#include "arm_task.h"

/*--------------------------------- 句柄 ---------------------------------*/
Arm left_arm;
Arm right_arm;

//微调：PA6 进入/退出，8 个键选关节，右摇杆前后走步长
volatile uint8_t arm_fine;
volatile int8_t arm_fine_joint = -1;

static Up_State up_state;

//0 左臂 1 右臂
static Arm *const arm_list[2] = {&left_arm, &right_arm};

//1为标零模式
static uint8_t arm_set_home;

//放下时刻：0 左臂，1 右臂
static uint32_t suction_off_tick[2];

//回零：0 空闲 1 等大臂1、2 2 等末端3、4 3 已稳
static uint8_t home_step[2];
static Arm_Wait home_wait[2];

//普通取放收尾
static Arm_Wait action_wait[2];

//竖取完毕：右臂先动，左臂延时 200ms 再动
static uint8_t vertical_done_wait;
static uint32_t vertical_done_tick;

/*-------------------------------- 姿态表 ---------------------------------*/
//关节 1~4 目标：关节1 单位度，关节2~4 弧度；第一维 0 左臂 1 右臂

//竖着取1层地块
static const float vertical_suck_pos[2][4] =
{
    {-139.00f, -0.55f, -0.00f, 1.38f},
    {76.20f, 0.60f, 3.13f, -0.35f},
};

//竖取完毕动作
static const float vertical_suck_done_pos[2][4] =
{
    {-111.00f, -0.55f, -0.0f, 1.375f},
    {38.40f, 0.55f, 3.13f, -0.34f},
};

//斜坡摆放位姿
static const float ramp_put_pos[2][4] =
{
    {-150.40f, -0.72f, -0.01f, 1.25f},
    {91.40f, 0.81f, 3.13f, -0.21f},
};

//吸球位置：只有左臂动
static const float suck_ball_pos[4] =
{
    -66.0f, -0.73f, -0.00f, -0.8f,
};

//取球完毕：只有左臂动
const float ball_done_pos[4] =
{
    -66.0f, -0.73f, -0.123f, 0.00f,
};

//取两个天空块(横着吸)
static const float sky_block_pos[2][4] =
{
    {-137.00f, -0.98f, -0.01f, -0.67f},
    {128.20f, 1.07f, -0.01f, -0.45f},
};

/*------------------------------ 内部接口声明 ------------------------------*/
static float Arm_JointPos(Arm *arm, uint8_t i);
static uint8_t Arm_JointStill(Arm *arm, uint8_t joint, Arm_JointWait *wait);
static void Arm_WaitBegin(Arm *arm, Arm_Wait *wait);
static uint8_t Arm_AllStill(Arm *arm, Arm_Wait *wait);
static void Arm_Suck(Arm *arm);
static void Arm_Release(Arm *arm);
static void Arm_Off(Arm *arm);
static void Arm_HomeStage(void);
static void Arm_ActionBegin(void);
static void Arm_ActionStage(void);

/*--------------------------------- 初始化 --------------------------------*/

void Up_Init(void)
{
    arm_set_home = 0; // 1为全臂标零点

    left_arm.id = 0U;
    right_arm.id = 1U;

    //关节1 大臂
    MG5010E_Init(&left_arm.joint1, &hfdcan3, 1, 36.0f);
    MG5010E_Init(&right_arm.joint1, &hfdcan3, 2, 36.0f);
    //上电先清一次电机故障标志
    MG5010E_ClearError(&left_arm.joint1);
    MG5010E_ClearError(&right_arm.joint1);

    //关节2 小臂，防止鬼蓄标零
    RS00_Init(&left_arm.joint2, 1, &hfdcan3, 23, mit);
    osDelay(1);
    RS00_Init(&right_arm.joint2, 1, &hfdcan3, 40, mit);
    osDelay(1);

    //关节3、4 腕部
    RS05_Init(&left_arm.joint3, arm_set_home, &hfdcan3, 14, mit);
    RS05_Init(&right_arm.joint3, arm_set_home, &hfdcan3, 22, mit);
    RS05_Init(&left_arm.joint4, arm_set_home, &hfdcan3, 25, mit);
    RS05_Init(&right_arm.joint4, arm_set_home, &hfdcan3, 24, mit);

    //防止5010启动失败
    for (uint8_t retry = 0U; retry < 3U; retry++)
    {
        MG5010E_ClearError(&left_arm.joint1);
        osDelay(5);
        MG5010E_ClearError(&right_arm.joint1);
        osDelay(5);
        MG5010E_Enable(&left_arm.joint1);
        osDelay(5);
        MG5010E_Enable(&right_arm.joint1);
        osDelay(5);
    }

    //RS00/RS05 依次使能
    RS00_Enable(&left_arm.joint2);
    osDelay(1);
    RS05_Enable(&left_arm.joint3);
    osDelay(1);
    RS05_Enable(&left_arm.joint4);
    osDelay(1);

    RS00_Enable(&right_arm.joint2);
    osDelay(1);
    RS05_Enable(&right_arm.joint3);
    osDelay(1);
    RS05_Enable(&right_arm.joint4);
    osDelay(1);

    //右臂底座 2006 滑台，和腿共用 board 6
    DJI_Init(&right_arm.slide, &hfdcan2, DJI_M2006, 6, 3);
    DJI_SignZero(&right_arm.slide);
    right_arm.has_slide = 1U;

    if (arm_set_home == 1) // MG5010 把当前位置设成原点，断电重上电才生效
    {
        MG5010E_SetOrigin(&left_arm.joint1);
        osDelay(50);
        MG5010E_SetOrigin(&right_arm.joint1);
        osDelay(50);
    }

    //末端气路
    left_arm.pump_port = GPIOA;
    left_arm.pump_pin = GPIO_PIN_8; // 左气泵
    left_arm.vac_port = GPIOC;
    left_arm.vac_pin = GPIO_PIN_11; // 左真空阀

    right_arm.pump_port = GPIOC;
    right_arm.pump_pin = GPIO_PIN_9; // 右气泵
    right_arm.vac_port = GPIOC;
    right_arm.vac_pin = GPIO_PIN_10; // 右真空阀

    Arm_Off(&left_arm);
    Arm_Off(&right_arm);

    //上电即回零
    Arm_Home(&left_arm);
    Arm_Home(&right_arm);
}

/*------------------------------- 周期调用接口 ------------------------------*/

//10ms 调一次，每 200ms 读一次大臂位置
void Arm_PosTick(void)
{
    static uint8_t div;

    if (++div < 20U)
        return;

    div = 0U;
    MG5010E_ReadPosition(&left_arm.joint1);
    MG5010E_ReadPosition(&right_arm.joint1);
}

//状态机每拍走一次：看 up_state 决定跑哪一路
void Arm_StageTick(void)
{
    if (up_state == eUpGround1 || up_state == eUpSuckSky2)
        Arm_HomeStage();
    else if (up_state == eUpVerticalDone)
    {
        if (vertical_done_wait != 0U)//等左臂 200ms 延时
        {
            if (HAL_GetTick() - vertical_done_tick < 200U)
                return;

            vertical_done_wait = 0U;
            Arm_MoveTo(&left_arm, vertical_suck_done_pos[0]);
            Arm_ActionBegin();//左臂开始动了再判断两臂到位
        }
        Arm_ActionStage();
    }
    else if (up_state == eUpSpirit)
    {
        if (home_step[0] == 0U)
            Arm_ActionStage();//摆好取灵石姿态后保持状态
        else
            Arm_HomeStage();//取灵石姿态回零
    }
}

//放下之后左臂 40ms、右臂 35ms 关气,左臂不好吐
void Arm_Suction_Off(void)
{
    if (left_arm.suction == 2U && (HAL_GetTick() - suction_off_tick[0] > 60U))
        Arm_Suction(&left_arm, 0U);

    if (right_arm.suction == 2U && (HAL_GetTick() - suction_off_tick[1] > 60U))
        Arm_Suction(&right_arm, 0U);
}

//微调步进：按选中的关节把右摇杆变成目标角增量
void Arm_FineTick(void)
{
    Arm *arm;
    float axis;
    float step;

    if (arm_fine == 0U || arm_fine_joint < 0 || Handle_Link() == 0U)
        return;

    arm = (arm_fine_joint < 4) ? &left_arm : &right_arm;
    axis = handle_data.x2; //前推为正

    if (axis > 200.0f)
        step = -1.0f; //往前
    else if (axis < -200.0f)
        step = 1.0f; //往后
    else
        return;

    if (arm_fine_joint < 2) //左臂前俩个关节反向
        step = -step;

    if ((arm_fine_joint & 3) == 0)
        step *= 0.1f; //关节1 是度
    else
        step *= 0.002f; //关节2~4 是弧度

    arm->target[arm_fine_joint & 3] += step;
    for (uint8_t i = 0U; i < 4U; i++)
        arm->interp.ms[i] = 0U;
}

void Arm_Send(Arm *arm)
{
    float cmd[4];

    if (arm_set_home) //标零模式只发标零帧，不动电机
        return;

    for (uint8_t i = 0U; i < 4U; i++)
    {
        cmd[i] = Interpolation_PositionCommand(&arm->interp.joint[i], arm->interp.last[i], arm->target[i],(arm->interp.ms[i] != 0U) ? 1U : 0U, arm->interp.ms[i]);
        arm->interp.last[i] = cmd[i];
    }

    MG5010E_SpeedPos(&arm->joint1, cmd[0], 17.0f);

    RS00_Mit(&arm->joint2, 0, cmd[1], 0, 27.0f, 4.0f, 0, 0);

    RS05_Mit(&arm->joint3, 0, cmd[2], 0, 18, 2, 0, 0);
    RS05_Mit(&arm->joint4, 0, cmd[3], 0, 25, 2, 0, 0);

    if (arm->has_slide)
        DJI_Position(&arm->slide, arm->slide_target);
}

/*------------------------------- 按键动作入口 ------------------------------*/

//竖着取地面1层块：两臂一起，右臂滑台到 440
void Arm_SuckGround1(void)
{
    up_state = eUpGround1;
    home_step[0] = 0U;
    home_step[1] = 0U;
    Arm_MoveTo(&left_arm, vertical_suck_pos[0]);
    Arm_MoveTo(&right_arm, vertical_suck_pos[1]);
    right_arm.slide_target = 440.0f;
    Arm_Suction(&left_arm, 1U);
    Arm_Suction(&right_arm, 1U);
}

//取二个天空块：两臂一起，吸住并保持状态
void Arm_SuckSky2(void)
{
    up_state = eUpSuckSky2;
    Arm_MoveTo(&left_arm, sky_block_pos[0]);
    Arm_MoveTo(&right_arm, sky_block_pos[1]);
    Arm_Suction(&left_arm, 1U);
    Arm_Suction(&right_arm, 1U);
}

//竖取完毕：右臂先动，左臂延时 200ms 再动，右臂滑台到 440
void Arm_VerticalSuckDone(void)
{
    up_state = eUpVerticalDone;
    Arm_MoveTo(&right_arm, vertical_suck_done_pos[1]);
    right_arm.slide_target = 440.0f;
    vertical_done_wait = 1U;
    vertical_done_tick = HAL_GetTick();
    Arm_Suction(&left_arm, 1U);
    Arm_Suction(&right_arm, 1U);
}

//取灵石：左臂摆取灵石姿态，开左吸盘
void Arm_SuckSpirit(void)
{
    up_state = eUpSpirit;
    home_step[0] = 0U;
    home_step[1] = 0U;
    Arm_ActionBegin();
    Arm_MoveTo(&left_arm, suck_ball_pos);
    Arm_Suction(&left_arm, 1U);
}

//回零：取地面块先等大臂稳住再放末端，其他直接回零
void Arm_HomeAll(void)
{
    if (up_state == eUpGround1)
    {
        for (uint8_t i = 0U; i < 2U; i++)
        {
            float pos[4];

            pos[0] = 0.0f;
            pos[1] = 0.0f;
            pos[2] = arm_list[i]->joint3.feedback.pos_fed; //末端先保持
            pos[3] = arm_list[i]->joint4.feedback.pos_fed;

            home_step[i] = 1U;
            Arm_WaitBegin(arm_list[i], &home_wait[i]);
            Arm_MoveTo(arm_list[i], pos); //回零直接到位
        }
    }
    else
    {
        Arm_Home(&left_arm);
        Arm_Home(&right_arm);
    }

}

//斜坡摆放：两臂到斜坡摆放位姿，右臂滑台到 440
void Arm_EnterRampPut(void)
{
    up_state = eUpIdle;
    Arm_MoveTo(&left_arm, ramp_put_pos[0]);
    Arm_MoveTo(&right_arm, ramp_put_pos[1]);
    right_arm.slide_target = 440.0f;
}

//左右气路一起切：只要有一个在吸着，下一次切就是两个一起关；都没吸才两个一起吸
void Arm_Suction_Toggle(void)
{
    if (left_arm.suction == 1U || right_arm.suction == 1U) // 有一个在吸 -> 两个一起关
    {
        Arm_Suction(&left_arm, 2U);
        Arm_Suction(&right_arm, 2U);
    }
    else // 有一个没吸或者都放着 -> 两个都吸
    {
        Arm_Suction(&left_arm, 1U);
        Arm_Suction(&right_arm, 1U);
    }
}

//滑台直接回 0
void Arm_SlideHome(void)
{
    right_arm.slide_target = 0.0f;
}

//右臂底座滑台两档切换
void Arm_SlideToggle(void)
{
    right_arm.slide_target = (right_arm.slide_target > 120.0f) ? 0.0f : 260.0f;
}

/*--------------------------------- 单臂接口 --------------------------------*/

//改目标位置
void Arm_MoveTo(Arm *arm, const float *pos)
{
    for (uint8_t i = 0U; i < 4U; i++)
        arm->interp.ms[i] = 0U;

    arm->target[0] = pos[0];
    arm->target[1] = pos[1];
    arm->target[2] = pos[2];
    arm->target[3] = pos[3];

}

//回零；取天空块先只动 5010，取灵石左臂关节 2 最后动
void Arm_Home(Arm *arm)
{
    float zero[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    if (up_state == eUpSpirit && arm == &left_arm)
    {
        home_step[0] = 1U;
        home_wait[0].tick = HAL_GetTick();
        zero[1] = left_arm.joint2.feedback.pos_fed;//关节2先保持，最后回零
    }
    else if (up_state == eUpSuckSky2)
    {
        home_step[arm->id] = 1U;
        home_wait[arm->id].tick = HAL_GetTick();
        zero[1] = arm->joint2.feedback.pos_fed;
        zero[2] = arm->joint3.feedback.pos_fed;
        zero[3] = arm->joint4.feedback.pos_fed;
    }

    Arm_MoveTo(arm, zero);
}

//微调函数
void Arm_Hold(Arm *arm)
{
    up_state = eUpIdle;
    home_step[0] = 0U;
    home_step[1] = 0U;
    
    for (uint8_t i = 0U; i < 4U; i++)
        arm->target[i] = Arm_JointPos(arm, i);

    for (uint8_t i = 0U; i < 4U; i++)
        arm->interp.ms[i] = 0U;
}

//0 全关 1 吸取 2 放下
void Arm_Suction(Arm *arm, uint8_t cmd)
{
    arm->suction = cmd;

    if (cmd == 1U)
        Arm_Suck(arm);
    else if (cmd == 2U)
    {
        Arm_Release(arm);
        suction_off_tick[arm->id] = HAL_GetTick();
    }
    else
        Arm_Off(arm);
}

/*-------------------------------- 分段状态机 -------------------------------*/

//回零：大臂 1、2 先回 0，稳住再让末端 3、4 回 0
static void Arm_HomeStage(void)
{
    if (up_state == eUpSpirit)//取灵石：17rpm=102°/s，10°约 0.1s，延时后 RS00 再回零
    {
        if (home_step[0] == 1U)
        {
            if (HAL_GetTick() - home_wait[0].tick < 100U)
                return;

            left_arm.target[1] = 0.0f;//RS00 开始回零
            Arm_WaitBegin(&left_arm, &home_wait[0]);
            home_step[0] = 2U;
            return;
        }

        if (home_step[0] == 2U)
        {
            if (Arm_AllStill(&left_arm, &home_wait[0]) == 0U)
                return;

            home_step[0] = 0U;
            home_step[1] = 0U;
            up_state = eUpIdle;
        }
        return;
    }

    for (uint8_t i = 0U; i < 2U; i++)
    {
        if (home_step[i] == 0U || home_step[i] == 3U) //没在回零 / 已经回完
            continue;

        if (home_step[i] == 1U && up_state == eUpSuckSky2)//取天空块：5010 先走 0.3s，其他关节再走
        {
            if (HAL_GetTick() - home_wait[i].tick < 300U)
                continue;

            arm_list[i]->target[1] = 0.0f;
            arm_list[i]->target[2] = 0.0f;
            arm_list[i]->target[3] = 0.0f;
            home_step[i] = 2U;
            Arm_WaitBegin(arm_list[i], &home_wait[i]);
            continue;
        }

        if (Arm_AllStill(arm_list[i], &home_wait[i]) == 0U)
            continue;

        if (home_step[i] == 1U) //大臂稳了，末端再回零
        {
            arm_list[i]->target[2] = 0.0f;
            arm_list[i]->target[3] = 0.0f;
            home_step[i] = 2U;
            Arm_WaitBegin(arm_list[i], &home_wait[i]);
            continue;
        }

        home_step[i] = 3U; //末端也稳了
    }

    if (home_step[0] == 3U && home_step[1] == 3U) //两臂都回完
    {
        home_step[0] = 0U;
        home_step[1] = 0U;
        up_state = eUpIdle;
    }
}

//普通取放开场：两臂都从当前这拍重新等
static void Arm_ActionBegin(void)
{
    Arm_WaitBegin(&left_arm, &action_wait[0]);
    Arm_WaitBegin(&right_arm, &action_wait[1]);
}

//普通取放：两臂都稳了回空闲
static void Arm_ActionStage(void)
{
    if (Arm_AllStill(&left_arm, &action_wait[0]) == 0U)
        return;

    if (Arm_AllStill(&right_arm, &action_wait[1]) == 0U)
        return;

    if (up_state != eUpSpirit)//取灵石到位保留状态，回零走分段
        up_state = eUpIdle;
}

/*--------------------------------- 底层动作 --------------------------------*/

//关节当前位置：索引 0~3
static float Arm_JointPos(Arm *arm, uint8_t i)
{
    if (i == 0U)
        return arm->joint1.pos;
    if (i == 1U)
        return arm->joint2.feedback.pos_fed;
    if (i == 2U)
        return arm->joint3.feedback.pos_fed;

    return arm->joint4.feedback.pos_fed;
}

//一个关节这一拍稳没稳：变化小于阈值算没动，连续 20 拍算稳
static uint8_t Arm_JointStill(Arm *arm, uint8_t joint, Arm_JointWait *wait)
{
    float pos = Arm_JointPos(arm, joint);
    float tol = (joint == 0U) ? 0.05f : 0.002f; //关节1 是度，其它是弧度

    if (fabsf(pos - wait->last_pos) < tol)
        wait->still++;
    else
        wait->still = 0U;

    wait->last_pos = pos;

    return (wait->still >= 20U) ? 1U : 0U;
}

//重新开始等：4 个关节都从现在这一拍记
static void Arm_WaitBegin(Arm *arm, Arm_Wait *wait)
{
    for (uint8_t i = 0U; i < 4U; i++)
    {
        wait->joint[i].still = 0U;
        wait->joint[i].last_pos = Arm_JointPos(arm, i);
    }

    wait->tick = HAL_GetTick();
}

//4 个关节都稳了没有；从开始等算起 3 秒还没稳就不等了
static uint8_t Arm_AllStill(Arm *arm, Arm_Wait *wait)
{
    uint8_t still = 1U;

    for (uint8_t i = 0U; i < 4U; i++)
    {
        if (Arm_JointStill(arm, i, &wait->joint[i]) == 0U)
            still = 0U;
    }

    if (still != 0U)
        return 1U;

    return ((HAL_GetTick() - wait->tick) > 3000U) ? 1U : 0U;
}

//吸取：气泵开、真空阀关
static void Arm_Suck(Arm *arm)
{
    HAL_GPIO_WritePin(arm->pump_port, arm->pump_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(arm->vac_port, arm->vac_pin, GPIO_PIN_RESET);
}

//放下：气泵关、真空阀开
static void Arm_Release(Arm *arm)
{
    HAL_GPIO_WritePin(arm->pump_port, arm->pump_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(arm->vac_port, arm->vac_pin, GPIO_PIN_SET);
}

//全关
static void Arm_Off(Arm *arm)
{
    HAL_GPIO_WritePin(arm->pump_port, arm->pump_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(arm->vac_port, arm->vac_pin, GPIO_PIN_RESET);
}
