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

//上吸盘：0 全关 1 吸取 2 放下
static uint8_t up_suction;
static uint32_t up_suction_tick;

//回零：0 空闲 1 等大臂1、2 2 等末端3、4 3 已稳
static uint8_t home_step[2];
static Arm_Wait home_wait[2];

//竖直摆放：0 空闲 1 等2、3、4 2 等抬关节1 3 等末端放完
static uint8_t vert_step;
static Arm_Wait vert_wait;

//普通取放收尾
static Arm_Wait action_wait[2];

//左臂存天空块：0 空闲 1 等到位 2 吸后等 1 秒 3 放左臂后等 1.5 秒 4 退出回到位 5 放开上吸盘后等 1.5 秒
static uint8_t sky_step;
static Arm_Wait sky_wait;

static void Arm_WaitBegin(Arm *arm, Arm_Wait *wait);

/*-------------------------------- 姿态表 ---------------------------------*/
//关节 1~4 目标：关节1 单位度，关节2~4 弧度；第一维 0 左臂 1 右臂

//吸取1层地块(从前面抓)
const float suck_block_pos[2][4] =
{
    {-150.0f, -1.15f, -0.00f, 1.1f},
    {139.0f, 1.1f, -0.05f, 1.38f},
};

//吸球位置：只有左臂动
const float suck_ball_pos[4] =
{
    -66.0f, -0.73f, -0.00f, -0.8f,
};

//取球完毕：只有左臂动
const float ball_done_pos[4] =
{
    -66.0f, -0.73f, -0.123f, 0.00f,
};

//取两个天空块(横着吸)
const float sky_block_pos[2][4] =
{
    {-137.00f, -0.98f, -0.01f, -0.67f},
    {128.20f, 1.07f, -0.01f, -0.45f},
};

//竖直放置等待
const float vertical_pos[2][4] =
{
    {-143.0f, -0.35f, -0.00f, 1.48f},
    {103.0f, 1.75f, -1.7f, 1.31f},
};

//竖直放置：只有右臂
const float vertical_put_pos[4] =
{
    105.0f, 1.76f, -1.7f, -1.36f,
};

//吸取二层地块 1
const float layer2_pos[2][4] =
{
    {-87.0f, -0.64f, -0.0f, 0.44f},
    {74.0f, 0.64f, -0.0f, 0.70f},
};

//存天空块：只有左臂动
const float store_sky_pos[4] =
{
    -4.0f, 1.15f, 0.0f, 2.07f,
};

/*------------------------------ 单臂基础动作 ------------------------------*/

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

//改目标位置
void Arm_MoveTo(Arm *arm, const float *pos)
{
    arm->vertical = 0U;

    for (uint8_t i = 0U; i < 4U; i++)
        arm->interp.ms[i] = 0U;

    arm->target[0] = pos[0];
    arm->target[1] = pos[1];
    arm->target[2] = pos[2];
    arm->target[3] = pos[3];

    if (arm == &right_arm) //右臂有新动作，就不等抬关节1了
        vert_step = 0U;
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
    vert_step = 0U;
    arm->vertical = 0U;
    
    for (uint8_t i = 0U; i < 4U; i++)
        arm->target[i] = Arm_JointPos(arm, i);

    for (uint8_t i = 0U; i < 4U; i++)
        arm->interp.ms[i] = 0U;
}

//按误差插值到 pos：4 个关节一起走一条曲线，时长取最大关节误差
static void Arm_InterpTo(Arm *arm, const float *pos)
{
    float err = 0.0f;
    float ms;

    Arm_MoveTo(arm, pos); //先把目标改掉，插值时长下面再定

    for (uint8_t i = 0U; i < 4U; i++)
    {
        float cur = Arm_JointPos(arm, i);
        float e = fabsf(pos[i] - cur);

        Interpolation_Init(&arm->interp.joint[i]); //从现在这一拍重新起曲线
        arm->interp.last[i] = cur;

        if (i == 0U) 
            e *= PI / 180.0f;

        if (e > err)
            err = e;
    }

    //五次多项式插值速度
    ms = 900.0f * err;

    if (ms < 250.0f)
        ms = 250.0f;

    if (ms > 1500.0f)
        ms = 1500.0f;

    arm->interp.ms[0] = (uint16_t)ms;
    arm->interp.ms[1] = (uint16_t)ms;
    arm->interp.ms[2] = (uint16_t)ms;
    arm->interp.ms[3] = (uint16_t)ms;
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

    RS00_Mit(&arm->joint2, 0, cmd[1], 0, arm->vertical ? 50.0f : 27.0f, arm->vertical ? 5.0f : 4.0f, 0, 0);

    RS05_Mit(&arm->joint3, 0, cmd[2], 0, 18, 2, 0, 0);
    RS05_Mit(&arm->joint4, 0, cmd[3], 0, 25, 2, 0, 0);

    if (arm->has_slide)
        DJI_Position(&arm->slide, arm->slide_target);
}

/*-------------------------------- 末端气路 -------------------------------*/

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

//上吸盘：0 全关 1 吸取 2 放下
static void Up_Suction(uint8_t cmd)
{
    up_suction = cmd;

    if (cmd == 1U)
    {
        HAL_GPIO_WritePin(up_air_GPIO_Port, up_air_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(up_realair_GPIO_Port, up_realair_Pin, GPIO_PIN_RESET);
    }
    else if (cmd == 2U)
    {
        HAL_GPIO_WritePin(up_air_GPIO_Port, up_air_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(up_realair_GPIO_Port, up_realair_Pin, GPIO_PIN_SET);
        up_suction_tick = HAL_GetTick();
    }
    else
    {
        HAL_GPIO_WritePin(up_air_GPIO_Port, up_air_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(up_realair_GPIO_Port, up_realair_Pin, GPIO_PIN_RESET);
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

/*------------------------------ 分段状态机 -------------------------------*/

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

//竖直摆放：等待位稳住以后，末端再放下来
static void Arm_VerticalStage(void)
{
    if (vert_step == 0U)
        return;

    if (Arm_AllStill(&right_arm, &vert_wait) == 0U)
        return;

    if (vert_step == 1U)//等待位稳了，末端放下来
    {
        Arm_InterpTo(&right_arm, vertical_put_pos);

        vert_step = 2U;
        Arm_WaitBegin(&right_arm, &vert_wait);
        return;
    }

    vert_step = 0U; //放好了，收工
    up_state = eUpIdle;
}

//存天空块：左臂到位稳住 → 上吸盘吸 → 1 秒后放左臂 → 1.5 秒后回零
static void Arm_StoreSkyStage(void)
{
    if (sky_step == 0U)
        return;

    if (sky_step == 1U)//等左臂到位
    {
        if (Arm_AllStill(&left_arm, &sky_wait) == 0U)
            return;

        Up_Suction(1U);//上吸盘吸住
        sky_wait.tick = HAL_GetTick();
        sky_step = 2U;
        return;
    }

    if (sky_step == 2U)//1 秒后放左臂吸盘
    {
        if (HAL_GetTick() - sky_wait.tick < 1000U)
            return;

        Arm_Suction(&left_arm, 2U);
        sky_wait.tick = HAL_GetTick();
        sky_step = 3U;
        return;
    }

    if (sky_step == 4U)//退出：回到存块位吸住
    {
        if (Arm_AllStill(&left_arm, &sky_wait) == 0U)
            return;

        Up_Suction(2U);//放开上吸盘
        sky_wait.tick = HAL_GetTick();
        sky_step = 5U;
        return;
    }

    if (HAL_GetTick() - sky_wait.tick < 1500U)//1.5 秒后收尾
        return;

    Arm_Home(&left_arm);

    if (sky_step == 3U)//存完：重新开成吸取状态，留着再按
        Arm_Suction(&left_arm, 1U);

    sky_step = 0U;
    up_state = eUpIdle;
}

//状态机每拍走一次：看 up_state 决定跑哪一路
void Arm_StageTick(void)
{
    if (up_state == eUpGround1 || up_state == eUpSuckSky2)
        Arm_HomeStage();
    else if (up_state == eUpGround2)
        Arm_ActionStage();
    else if (up_state == eUpSpirit)
    {
        if (home_step[0] == 0U)
            Arm_ActionStage();//摆好取灵石姿态后保持状态
        else
            Arm_HomeStage();//取灵石姿态回零
    }
    else if (up_state == eUpVertical)
    {
        Arm_VerticalStage();
    }
    else if (up_state == eUpStoreSky)
        Arm_StoreSkyStage();
}

/*------------------------------ 按键动作入口 ------------------------------*/

//吸地面1层块：两臂一起
void Arm_SuckGround1(void)
{
    up_state = eUpGround1;
    home_step[0] = 0U;
    home_step[1] = 0U;
    Arm_MoveTo(&left_arm, suck_block_pos[0]);
    Arm_MoveTo(&right_arm, suck_block_pos[1]);
    Arm_Suction(&left_arm, 1U);
    Arm_Suction(&right_arm, 1U);
}

//取二个天空块：两臂一起，状态和原来存天空块一样一直保持
void Arm_SuckSky2(void)
{
    up_state = eUpSuckSky2;
    Arm_MoveTo(&left_arm, sky_block_pos[0]);
    Arm_MoveTo(&right_arm, sky_block_pos[1]);
    Arm_Suction(&left_arm, 1U);
    Arm_Suction(&right_arm, 1U);
}

//取大地二层块：两臂一起
void Arm_SuckGround2(void)
{
    up_state = eUpGround2;
    Arm_ActionBegin();
    Arm_MoveTo(&left_arm, layer2_pos[0]);
    Arm_MoveTo(&right_arm, layer2_pos[1]);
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

    if (up_state == eUpStoreSky)//存块状态回零：停分段、退状态，上吸盘不动
    {
        sky_step = 0U;
        up_state = eUpIdle;
    }
}

//存天空块：左臂先进存块位，稳了交给上吸盘
void Arm_EnterStoreSky(void)
{
    up_state = eUpStoreSky;
    sky_step = 1U;
    Arm_WaitBegin(&left_arm, &sky_wait);
    Arm_MoveTo(&left_arm, store_sky_pos);
}

//存天空块：退出，回存块位吸住，稳了放开上吸盘
void Arm_ExitStoreSky(void)
{
    up_state = eUpStoreSky;
    sky_step = 4U;
    Arm_WaitBegin(&left_arm, &sky_wait);
    Arm_MoveTo(&left_arm, store_sky_pos);
    Arm_Suction(&left_arm, 1U);
}

//竖直摆放：左臂直接到等待位，右臂四个关节一起插值到等待位
void Arm_EnterVertical(void)
{
    float pos[4];

    up_state = eUpVertical;

    Arm_MoveTo(&left_arm, vertical_pos[0]);

    //2、3、4 按原来的速度插值过去（时长仍按这三个的最大误差算）
    pos[0] = right_arm.target[0];
    pos[1] = vertical_pos[1][1];
    pos[2] = vertical_pos[1][2];
    pos[3] = vertical_pos[1][3];
    Arm_InterpTo(&right_arm, pos);

    //大臂跟它们一起动，只把它的时长拉到 1800ms
    right_arm.target[0] = vertical_pos[1][0];
    right_arm.interp.ms[0] = 1800U;
    right_arm.vertical = 1U;

    vert_step = 1U;
    Arm_WaitBegin(&right_arm, &vert_wait);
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

//单侧松开：第一次放右臂，第二次放左臂，第三次开始回到整体切换（原 PC2，按键绑定已取消，保留备用）
static uint8_t one_side; //0 放右臂 1 放左臂 2 已放完

void Arm_Suction_One(void)
{
    if (one_side == 0U)
    {
        Arm_Suction(&right_arm, 2U);
        one_side = 1U;
    }
    else if (one_side == 1U)
    {
        Arm_Suction(&left_arm, 2U);
        one_side = 2U;
    }
    else
    {
        Arm_Suction_Toggle();
        one_side = 0U;
        return;
    }
}

//只切左吸盘，逻辑和整体切换一样
void Arm_Suction_Left(void)
{
    if (left_arm.suction == 1U) // 吸着 -> 放下
    {
        Arm_Suction(&left_arm, 2U);
    }
    else // 开着或已放下 -> 吸
    {
        Arm_Suction(&left_arm, 1U);
    }
}

//只切右吸盘
void Arm_Suction_Right(void)
{
    if (right_arm.suction == 1U) // 吸着 -> 放下
    {
        Arm_Suction(&right_arm, 2U);
    }
    else // 开着或已放下 -> 吸
    {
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

/*-------------------------------- 位置读取 -------------------------------*/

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

/*--------------------------------- 初始化 --------------------------------*/

//一臂 RS00/RS05 依次使能，中间给 1ms
static void Arm_EnableRS(Arm *arm)
{
    RS00_Enable(&arm->joint2);
    osDelay(1);
    RS05_Enable(&arm->joint3);
    osDelay(1);
    RS05_Enable(&arm->joint4);
    osDelay(1);
}

void Up_Init(void)
{
    arm_set_home = 0; // 1: 只标零，把臂摆到零位烧一次，标完改回 0 再烧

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

    // 0x9B 只清错误，不会把处于关闭状态的电机切回运行状态。
    // 上电阶段重复发送，避免单帧因总线竞争或电机尚未启动而丢失。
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

    Arm_EnableRS(&left_arm);
    Arm_EnableRS(&right_arm);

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
