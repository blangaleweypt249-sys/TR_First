#include "helm_chassis.h"
#include "mymain.h"

#define motor_diameter 0.043 // 轮子半径

VESC vesc_motor[4];
DJI_Motor helm_motor[4];
PID pid_CarAnale;
Angle car_angle;
Helm_chassis helm_chassis;

calibration helm_calibration_data = {0}; // 光电门
volatile uint8_t ready_target_initialized = 0U;

float wrap_pi(float angle)
{
    if (angle > PI || angle < -PI)
    {
        angle = fmodf(angle, 2.0f * PI);
        if (angle > PI)
        {
            angle -= 2.0f * PI;
        }
        else if (angle < -PI)
        {
            angle += 2.0f * PI;
        }
    }
    return angle;
}

float wrap_angle(float angle)
{
    if (angle > 180.0f || angle < -180.0f)
    {
        angle = fmodf(angle, 360.0f);
        if (angle > 180.0f)
        {
            angle -= 360.0f;
        }
        else if (angle < -180.0f)
        {
            angle += 360.0f;
        }
    }
    return angle;
}

void Min_Angle(float *delta, float *speed)
{
    if (*delta > ((PI / 2.0f)+(2.0f * PI / 180.0f)))
    {
        *delta -= PI;
        *speed *= -1.0f;
    }
    else if (*delta < -((PI / 2.0f)+(2.0f * PI / 180.0f)))
    {
        *delta += PI;
        *speed *= -1.0f;
    }
    else
    {
        *speed *= 1.0f;
    }
}

//最小yaw角优化
float Min_Angle_Target(float actual, float target)
{
    if (actual - target > PI)
        target += 2.0f * PI;
    else if (actual - target < -PI)
        target -= 2.0f * PI;

    return target;
}

float CosKspeed(float set_angle, float actual_angle)
{
    float delta = wrap_angle(set_angle - actual_angle) * (PI / 180.0f);

    if (delta > PI / 2.0f)
    {
        delta = PI / 2.0f;
    }
    else if (delta < -PI / 2.0f)
    {
        delta = -PI / 2.0f;
    }
    else if (fabsf(delta) < 0.05f)
    {
        delta = 0.0f;
    }
    float cos_angle = cosf(delta);
    if (cos_angle < 0.0f)
    {
        cos_angle = 0.0f;
    }

    return cos_angle * cos_angle * cos_angle;
}

void helm_calculate(Speed *body_speed, Helm_chassis *helm_chassises)
{
    if (body_speed->vx == 0.0f && body_speed->vy == 0.0f && fabsf(body_speed->vw) < 0.01f)
    {
        for (uint8_t i = 0; i < 4; i++)
        {
            helm_chassises->helm_speed[i] = 0.0f;
        }
        helm_chassises->helm_angle[0] = atan2f(+half_dy, -half_dx);
        helm_chassises->helm_angle[1] = atan2f(+half_dy, +half_dx);
        helm_chassises->helm_angle[2] = atan2f(-half_dy, +half_dx);
        helm_chassises->helm_angle[3] = atan2f(-half_dy, -half_dx);
    }
    else
    {
        helm_chassises->helm_angle[0] = atan2f(body_speed->vy + half_dy * body_speed->vw, body_speed->vx - half_dx * body_speed->vw);
        helm_chassises->helm_angle[1] = atan2f(body_speed->vy + half_dy * body_speed->vw, body_speed->vx + half_dx * body_speed->vw);
        helm_chassises->helm_angle[2] = atan2f(body_speed->vy - half_dy * body_speed->vw, body_speed->vx + half_dx * body_speed->vw);
        helm_chassises->helm_angle[3] = atan2f(body_speed->vy - half_dy * body_speed->vw, body_speed->vx - half_dx * body_speed->vw);

        helm_chassises->helm_speed[0] = -sqrtf(powf(body_speed->vy + half_dy * body_speed->vw, 2) + powf(body_speed->vx - half_dx * body_speed->vw, 2)) * 60.0f * 14.0f / ((2.0f * PI) * motor_diameter);
        helm_chassises->helm_speed[1] = sqrtf(powf(body_speed->vy + half_dy * body_speed->vw, 2) + powf(body_speed->vx + half_dx * body_speed->vw, 2)) * 60.0f * 14.0f / ((2.0f * PI) * motor_diameter);
        helm_chassises->helm_speed[2] = -sqrtf(powf(body_speed->vy - half_dy * body_speed->vw, 2) + powf(body_speed->vx + half_dx * body_speed->vw, 2)) * 60.0f * 14.0f / ((2.0f * PI) * motor_diameter);
        helm_chassises->helm_speed[3] = sqrtf(powf(body_speed->vy - half_dy * body_speed->vw, 2) + powf(body_speed->vx - half_dx * body_speed->vw, 2)) * 60.0f * 14.0f / ((2.0f * PI) * motor_diameter);
    }

    for (uint8_t i = 0; i < 4; i++)
    {
        float desired_angle = wrap_pi(helm_chassises->helm_angle[i]);
        float feedback_angle = helm_motor[i].Feedback_angle * (PI / 180.0f);
        float normalized_feedback_angle = wrap_pi(feedback_angle);

        helm_chassises->actual_helm_angle[i] = normalized_feedback_angle;

        helm_chassises->delta[i] = wrap_pi(desired_angle - normalized_feedback_angle);
        Min_Angle(&helm_chassises->delta[i], &helm_chassises->helm_speed[i]);

        helm_chassises->helm_angle[i] = feedback_angle + helm_chassises->delta[i];
        helm_chassises->set_angle[i] = (helm_chassises->helm_angle[i] / PI) * 180.0f; // 转角度
    }
}

void Helm_Calibration(void)
{
    uint32_t tick = HAL_GetTick();

    static const float helm_search_dir[4] = { 1.0f, 1.0f, 1.0f, -1.0f };

    while (!helm_calibration_data.all_helm_success_flag)
    {
        for (uint8_t i = 0; i < 4; i++)
        {
            if (helm_calibration_data.helm_calibration_flag[i])
                continue;

            GPIO_PinState pin_state;

            switch (i)
            {
                case 0: pin_state = HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_4); break;
                case 1: pin_state = HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_5); break;
                case 2: pin_state = HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_3); break;
                default: pin_state = HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_1); break;
            }

            if (pin_state == GPIO_PIN_SET)
            {
                DJI_Speed(&helm_motor[i], 0.0f);
                DJI_SignZero(&helm_motor[i]);
                helm_motor[i].calibration_valid = true;
                helm_calibration_data.helm_calibration_flag[i] = true;
            }
            else
            {
                /* 3、4号反向寻找校准位置 */
                DJI_Speed(&helm_motor[i], 20.0f * helm_search_dir[i]);
            }
        }

        helm_calibration_data.all_helm_success_flag =
            helm_calibration_data.helm_calibration_flag[0] &&
            helm_calibration_data.helm_calibration_flag[1] &&
            helm_calibration_data.helm_calibration_flag[2] &&
            helm_calibration_data.helm_calibration_flag[3];

        if (HAL_GetTick() - tick > 5000U) //5s 还找不齐就不等
            break;

        osDelay(1);
    }

    for (uint8_t i = 0; i < 4; i++)
        DJI_ToZero(&helm_motor[i]);

    osDelay(50);

    tick = HAL_GetTick();
    for (;;)
    {
        uint8_t zero_done = 1U;

        for (uint8_t i = 0; i < 4; i++)
        {
            DJI_ToZero(&helm_motor[i]);
            if ((helm_motor[i].status & DJI_ZEROED) == 0U)
                zero_done = 0U;
        }

        if (zero_done || (HAL_GetTick() - tick > 5000U))
            break;

        osDelay(10);
    }

    car_angle.target_angle = 0.0f;//上电默认锁 0 度
    ready_target_initialized = 1U;
}

//速度规划，主要是防止起步打滑或者是起步歪刹车歪的问题
float speed_planning(float target, float *last_target, float accel_step, float decel_step)
{
    float current = *last_target;
    float delta = target - current;
    float step;

    if (current > 0.0f)
    {
        step = (target > current) ? accel_step : decel_step;
    }
    else if (current < 0.0f)
    {
        step = (target < current) ? accel_step : decel_step;
    }
    else
    {
        step = accel_step;
    }

    if (fabsf(delta) <= step)
    {
        *last_target = target;
    }
    else
    {
        *last_target += (delta > 0.0f) ? step : -step;
    }

    return *last_target;
}

void World_to_body(Speed *world_speed, Speed *body_speed, float imu_angle)
{
    if (world_speed->vx > 0.008f && world_speed->vx < 0.03f)
        world_speed->vx = 0.04f;
    else if (world_speed->vx < -0.008f && world_speed->vx > -0.03f)
        world_speed->vx = -0.04f;

    if (world_speed->vy > 0.008f && world_speed->vy < 0.03f)
        world_speed->vy = 0.04f;
    else if (world_speed->vy < -0.008f && world_speed->vy > -0.03f)
        world_speed->vy = -0.04f;

    if(fabsf(world_speed->vx) <= 0.008f)
        world_speed->vx = 0.0f;
    if(fabsf(world_speed->vy) <= 0.008f)
        world_speed->vy = 0.0f;

    float cos_angle = cosf(imu_angle);
    float sin_angle = sinf(imu_angle);

    body_speed->vx = world_speed->vx * cos_angle + world_speed->vy * sin_angle;
    body_speed->vy = -world_speed->vx * sin_angle + world_speed->vy * cos_angle;
    body_speed->vw = world_speed->vw;
}

void car_angle_maintain(Speed *world_speed, Angle *angle)
{
    static uint8_t angle_hold;
    float err = wrap_pi(angle->target_angle - angle->actual_angle);
    float dead = pid_CarAnale.pid_dead;

    if (err > PI / 2.0f)//误差最多给 90°，再大也按 90° 算
        err = PI / 2.0f;
    else if (err < -PI / 2.0f)
        err = -PI / 2.0f;

    angle->angle_out = calc_pid(&pid_CarAnale, 0.0f, err);
    world_speed->vw = angle->angle_out;

    if (fabsf(err) < dead)
        angle_hold = 1U;
}
// 舵向堵转保护
bool Helm_Stall_Check(DJI_Motor *motor, uint8_t i)
{
    static uint16_t stall_cnt[4];
    static uint16_t protect_cnt[4];
    static float last_angle[4];

    if (motor == NULL || i >= 4U)
    {
        return false;
    }

    if (protect_cnt[i] > 0U)//堵转后 1s 只发停止，这段不判
    {
        protect_cnt[i]--;
        last_angle[i] = motor->Feedback_angle;
        return true;
    }

    if (fabsf((float)motor->Feedback_current) > 9000.0f &&
        fabsf(motor->Feedback_angle - last_angle[i]) < 1.0f)
    {
        stall_cnt[i]++;
    }
    else
    {
        stall_cnt[i] = 0U;
    }
    last_angle[i] = motor->Feedback_angle;

    if (stall_cnt[i] >= 40U)//连续 40 拍（200ms）判堵转
    {
        stall_cnt[i] = 0U;
        protect_cnt[i] = 200U;
        return true;
    }

    return false;
}

//速度太小舵轮起不来
void Helm_SpeedMin(Speed *speed)
{
    if (speed->vx > 0.008f && speed->vx < 0.03f)
        speed->vx = 0.04f;
    else if (speed->vx < -0.008f && speed->vx > -0.03f)
        speed->vx = -0.04f;

    if (speed->vy > 0.008f && speed->vy < 0.03f)
        speed->vy = 0.04f;
    else if (speed->vy < -0.008f && speed->vy > -0.03f)
        speed->vy = -0.04f;

    if (fabsf(speed->vx) <= 0.008f)
        speed->vx = 0.0f;
    if (fabsf(speed->vy) <= 0.008f)
        speed->vy = 0.0f;
}

//底盘输出：算舵向和轮速，堵转保护后发四轮
void Helm_Output(Speed *body_speed, uint8_t running)
{
    helm_calculate(body_speed, &helm_chassis);

    for (uint8_t i = 0U; i < 4U; i++)
    {
        if (Helm_Stall_Check(&helm_motor[i], i))
            DJI_Stop(&helm_motor[i]);//堵转，立刻 0 电流
        else
            DJI_Position(&helm_motor[i], helm_chassis.set_angle[i]);
    }

    for (uint8_t i = 0U; i < 4U; i++)
    {
        if (running == 0U)
            vesc_set_rpm(&vesc_motor[i], 0.0f);//锁车/失联直接给0
        else
            vesc_set_rpm(&vesc_motor[i], helm_chassis.helm_speed[i] *
                CosKspeed(helm_chassis.set_angle[i], wrap_angle(helm_motor[i].Feedback_angle)));
    }
}
