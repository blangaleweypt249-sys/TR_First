#include "mymain.h"
#include "tim.h"
#include "usart.h"
#include <string.h>
#include <math.h>

volatile int16_t adcBuffer[7]; //摇杆1 x/y、摇杆2 x/y、右肩、左肩、电池
volatile remote_data remoteData; 

static uint8_t beep_ms;//还要响多少毫秒，0 就是不响

void Beep_Request(void)
{
    beep_ms = 50U;//50ms
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 31110);
}

static void Beep_Task(void)
{
    if (beep_ms == 0U)
        return;

    beep_ms--;
    if (beep_ms == 0U)
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0U);
}

//上排 PC4 PA7 PA6 PA3 PA4 PC2 ｜ 左半 PB11 PB10 PB12 PB13 PB14 PB15 PD8 PD9 ｜ 右半 PE4 PE3 PE1 PE0 PB7 PD2 PB5 PB6
static GPIO_TypeDef *key_port[22] = {
    GPIOC, GPIOA, GPIOA, GPIOA, GPIOA, GPIOC,
    GPIOB, GPIOB, GPIOB, GPIOB, GPIOB, GPIOB, GPIOD, GPIOD,
    GPIOE, GPIOE, GPIOE, GPIOE, GPIOB, GPIOD, GPIOB, GPIOB
};
static const uint16_t key_pin[22] = {
    GPIO_PIN_4, GPIO_PIN_7, GPIO_PIN_6, GPIO_PIN_3, GPIO_PIN_4, GPIO_PIN_2,
    GPIO_PIN_11, GPIO_PIN_10, GPIO_PIN_12, GPIO_PIN_13, GPIO_PIN_14, GPIO_PIN_15, GPIO_PIN_8, GPIO_PIN_9,
    GPIO_PIN_4, GPIO_PIN_3, GPIO_PIN_1, GPIO_PIN_0, GPIO_PIN_7, GPIO_PIN_2, GPIO_PIN_5, GPIO_PIN_6
};

//上一次的按键状态
static uint8_t key_last[22];
//消抖计数
static uint8_t key_count[22];

static void Key_Scan(void)
{
    for (uint8_t i = 0; i < 22; i++)
    {
        uint8_t level = (HAL_GPIO_ReadPin(key_port[i], key_pin[i]) == GPIO_PIN_RESET);

        if (level != key_last[i])
        {
            key_count[i]++;
            if (key_count[i] >= 5U) //5ms消抖
            {
                if (i < 6U || level)
                    Beep_Request();
                key_last[i] = level;
                key_count[i] = 0U;
                remoteData.key[i] = level;
            }
            else
            {
                remoteData.key[i] = key_last[i];
            }
        }
        else
        {
            key_count[i] = 0U;
            remoteData.key[i] = level;
        }
    }
}

//单轴 ADC 归一到 -1~1
static float Rock_Axis(uint16_t rock, uint16_t center, uint16_t min, uint16_t max)
{
    float k;

    if (rock >= center)
    {
        k = (float)(rock - center) / (float)(max - center);
        if (k > 1.0f)
            k = 1.0f;
    }
    else
    {
        k = -(float)(center - rock) / (float)(center - min);
        if (k < -1.0f)
            k = -1.0f;
    }

    return k;
}

//圆形死区 + 三次曲线，输出 -1000~1000
static void Rock_Shape(float x, float y, float *out_x, float *out_y)
{
    const float dead = 0.02f; //死区半径
    const float expo = 0.5f;  //非线性程度：0 线性，1 全是三次项
    float mag = sqrtf(x * x + y * y);
    float k;

    if (mag <= dead) //斜推也只按圆的半径算，斜角不会再比单轴灵
    {
        *out_x = 0.0f;
        *out_y = 0.0f;
        return;
    }

    k = (mag - dead) / (1.0f - dead); //死区外重新映射到 0~1
    if (k > 1.0f)
        k = 1.0f;

    k = (1.0f - expo) * k + expo * k * k * k; //三次曲线

    *out_x = x / mag * k * 1000.0f;
    *out_y = y / mag * k * 1000.0f;
}

//肩键：0 空闲 1 按下 2 下拨
//实测 左肩 上3722 按下2046 下484，右肩 上484 按下2054 下3725，左右镜像
static uint8_t Shoulder_Level(uint16_t raw, uint8_t is_left)
{
    if (raw < 300U) //空闲
        return 0U;

    if (raw < 1300U) //低档：左肩下拨、右肩上拨
        return is_left ? 2U : 0U;

    if (raw < 2900U) //中间：按下
        return 1U;

    return is_left ? 0U : 2U; //高档：左肩上拨、右肩下拨
}

//摇杆整体逆时针转个角度：正前方推会带一点左向，补偿底盘装偏
static void Rock_Rotate(float *x, float *y, float deg)
{
    float a = deg * 0.017453292f;
    float c = cosf(a);
    float s = sinf(a);
    float x0 = *x;

    *x = x0 * c - *y * s;
    *y = x0 * s + *y * c;
}

void ScanTask(void *argument)
{
    uint16_t adc_f[7]; //滤波后的两路摇杆 + 两路肩键 + 电池
    uint8_t sh_raw[2]; //肩键原始档位
    static uint8_t sh_level[2]; //消抖后的肩键档位
    static uint8_t sh_count[2];
    float stick_x;
    float stick_y;

    (void)argument;

    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);//启动蜂鸣器 PWM
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0U);

    for (uint8_t i = 0; i < 22; i++)
    {
        key_last[i] = (HAL_GPIO_ReadPin(key_port[i], key_pin[i]) == GPIO_PIN_RESET);
        key_count[i] = 0U;
    }

    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adcBuffer, 7);
    osDelay(2);//等第一次转换完成，不然上电第一帧读到0，摇杆会满量程

    for (uint8_t i = 0; i < 7U; i++)
        adc_f[i] = (uint16_t)adcBuffer[i];

    for (;;)
    {
        Key_Scan();
        Beep_Task();

        //取上一拍已经转完的采样，再做1/4新值滤波，压掉静止噪声
        for (uint8_t i = 0; i < 7U; i++)
        adc_f[i] = (uint16_t)((adc_f[i] * 3U + (uint16_t)adcBuffer[i]) >> 2);

        Rock_Shape(Rock_Axis(adc_f[3], 2058, 2, 4095), //前后：前推为正
                   -Rock_Axis(adc_f[2], 2043, 2, 4095),//左右：左推为正
                   &stick_x, &stick_y);
        Rock_Rotate(&stick_x, &stick_y, -1.5f);//左摇杆整体逆时针偏 1.5°（遥控器 x 前推为负，所以取负）
        remoteData.x = stick_x;
        remoteData.y = stick_y;

        Rock_Shape(Rock_Axis(adc_f[1], 2022, 2, 4095),
                   -Rock_Axis(adc_f[0], 2080, 2, 4095),
                   &stick_x, &stick_y);
        remoteData.x2 = stick_x;
        remoteData.y2 = stick_y;

        sh_raw[0] = Shoulder_Level(adc_f[5], 1U);//左肩 PB1
        sh_raw[1] = Shoulder_Level(adc_f[4], 0U);//右肩 PA0

        //肩键消抖：连续 20ms 不变才认，滤掉上拨路过中间档那 3~6ms 的瞬态
        for (uint8_t i = 0; i < 2U; i++)
        {
            if (sh_raw[i] == sh_level[i])
            {
                sh_count[i] = 0U;
            }
            else
            {
                sh_count[i]++;
                if (sh_count[i] >= 20U)
                {
                    sh_level[i] = sh_raw[i];
                    sh_count[i] = 0U;
                }
            }
            remoteData.shoulder[i] = sh_level[i];
        }
        remoteData.vbat = adc_f[6];

        HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adcBuffer, 7);//启动下一次，下一拍再取

        osDelay(1);
    }
}

static uint8_t tx_frame[25];//0xAA + xy x2y2 + 肩2 + 键4 + 校验 + 0xBB

void TransmitTask(void *argument)
{
    float x;
    float y;
    float x2;
    float y2;
    uint8_t keys[4];
    uint8_t sum;

    (void)argument;

    for (;;)
    {
        x = remoteData.x;
        y = remoteData.y;
        x2 = remoteData.x2;
        y2 = remoteData.y2;

        memset(keys, 0, sizeof(keys));
        for (uint8_t i = 0; i < 22U; i++)
        {
            if (remoteData.key[i])
                keys[i >> 3] |= (uint8_t)(1U << (i & 7U));
        }

        tx_frame[0] = 0xAA;
        memcpy(&tx_frame[1], &x, sizeof(float));
        memcpy(&tx_frame[5], &y, sizeof(float));
        memcpy(&tx_frame[9], &x2, sizeof(float));
        memcpy(&tx_frame[13], &y2, sizeof(float));
        tx_frame[17] = remoteData.shoulder[0];
        tx_frame[18] = remoteData.shoulder[1];
        memcpy(&tx_frame[19], keys, sizeof(keys));

        sum = 0;
        for (uint8_t i = 1U; i < 23U; i++)
            sum += tx_frame[i];
        tx_frame[23] = sum;
        tx_frame[24] = 0xBB;

        HAL_UART_Transmit(&huart3, tx_frame, sizeof(tx_frame), 5U);//WTL2422Z 透传，直接发
        osDelay(10);//100Hz
    }
}
