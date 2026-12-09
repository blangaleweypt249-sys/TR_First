#include "100A.h"
#include "cmsis_os.h"
#include "usart.h"

//100A数据更新周期0.5ms
#define GYRO_DT_SEC 0.0005f

Imu_100A imu_100A;

//状态量都放文件作用域
static float last_gyro_speed;   //上一帧角速度，梯形积分用
static float speed_hist[3];     //3 点中值
static uint8_t speed_idx;       //写指针 0..2
static uint8_t speed_n;         //已经填了几个
static float still_buf[32];     //约 16ms，判静止用
static uint8_t still_idx;
static uint8_t still_n;
static uint16_t boot_cnt;       //开机前 1 秒不积分
static float cal_buf[150];      //开机 1.5 秒的零偏样本
static uint16_t cal_n;
static uint32_t cal_tick;
static bool cal_done;

void Imu_Init(Imu_100A *imu, UART_HandleTypeDef *huart, UART_HandleTypeDef *huart_master)
{
    imu->huart = huart;
    imu->huart_master = huart_master;
    RingBuffer_Init(&imu->ring, imu->ring_buf, sizeof(imu->ring_buf));

    HAL_UARTEx_ReceiveToIdle_DMA(imu->huart, imu->rx, sizeof(imu->rx));
    __HAL_DMA_DISABLE_IT(imu->huart->hdmarx, DMA_IT_HT);

    HAL_UARTEx_ReceiveToIdle_DMA(imu->huart_master, imu->clear_rx, sizeof(imu->clear_rx));
    __HAL_DMA_DISABLE_IT(imu->huart_master->hdmarx, DMA_IT_HT);

    cal_tick = HAL_GetTick();//从这开始算 1.5 秒
}

bool Imu_ReadData(Imu_100A *imu, const uint8_t data[8])
{
    uint32_t orginal_speed;
    uint16_t orginal_temp;

    if ((data[0] != 0x80U) ||
        (((data[1] | data[2] | data[3] | data[4] | data[6] | data[7]) & 0x80U) != 0U) ||
        ((data[1] ^ data[2] ^ data[3] ^ data[4]) != data[5]))
    {
        return false;
    }
    //解析原始角速度
    orginal_speed = ((uint32_t)(data[1] & 0x7FU) << 21) |
                    ((uint32_t)(data[2] & 0x7FU) << 14) |
                    ((uint32_t)(data[3] & 0x7FU) << 7) |
                    ((uint32_t)(data[4] & 0x7FU));
    if ((orginal_speed & 0x08000000U) != 0U)
    {
        orginal_speed |= 0xF0000000U;
    }

    imu->orginal_speed = (int32_t)orginal_speed;
    imu->gyro_speed = (float)imu->orginal_speed / 14078.5f;
    //解析原始温度
    orginal_temp = (uint16_t)(((uint16_t)(data[6] & 0x7FU) << 7) |
                              ((uint16_t)(data[7] & 0x7FU)));
    if ((orginal_temp & 0x2000U) != 0U)
    {
        orginal_temp |= 0xC000U;
    }

    imu->orginal_temp = (int16_t)orginal_temp;
    imu->gyro_temp = (float)imu->orginal_temp * 0.0625f;

    if (imu->num[0] >= 1000)
        imu->num[0] = 0;
    else
        imu->num[0]++;

    return true;
}

//开机 1.5 秒每 10ms 取一个样本，中位数当零偏，采完就一直出数
bool Imu_Calibration(Imu_100A *imu)
{
    uint16_t i, j, want;
    float key;

    if (cal_done)
        return true;

    want = (uint16_t)((HAL_GetTick() - cal_tick) / 10U);
    if (want > cal_n && cal_n < 150U)
        cal_buf[cal_n++] = imu->gyro_speed;

    if ((HAL_GetTick() - cal_tick) < 1500U)
        return false;

    //插入排序取中位数，微动那一两下落在两端，直接忽略
    for (i = 1U; i < cal_n; i++)
    {
        key = cal_buf[i];
        j = i;
        while (j > 0U && cal_buf[j - 1U] > key)
        {
            cal_buf[j] = cal_buf[j - 1U];
            j--;
        }
        cal_buf[j] = key;
    }

    if (cal_n > 0U)
        imu->basic_speed = cal_buf[cal_n / 2U];

    cal_done = true;
    Imu_ClearYaw(imu);
    return true;
}

void Imu_Calc(Imu_100A *imu)
{
    float a, b, c, gyro_speed = imu->gyro_speed - imu->basic_speed;

    //2kHz 下 2000 帧约 1 秒，这段时间角度不动
    if (boot_cnt < 2000U)
    {
        boot_cnt++;
        last_gyro_speed = gyro_speed;
        return;
    }

    //3点中值，剔掉单点尖峰
    speed_hist[speed_idx] = gyro_speed;
    speed_idx = (uint8_t)((speed_idx + 1U) % 3U);
    if (speed_n < 3U)
        speed_n++;
    if (speed_n == 3U)
    {
        a = speed_hist[0];
        b = speed_hist[1];
        c = speed_hist[2];
        if (a > b)
            gyro_speed = (b > c) ? b : ((a > c) ? c : a);
        else
            gyro_speed = (a > c) ? a : ((b > c) ? c : b);
    }

    //静止检测：短窗口峰峰值小才跟零偏；微动时窗口被打散，自动不跟
    still_buf[still_idx] = imu->gyro_speed;
    still_idx = (uint8_t)((still_idx + 1U) % 32U);
    if (still_n < 32U)
    {
        still_n++;
    }
    else
    {
        float win_min = still_buf[0];
        float win_max = still_buf[0];
        float win_sum = 0.0f;

        for (uint8_t i = 0U; i < 32U; i++)
        {
            if (still_buf[i] < win_min)
                win_min = still_buf[i];
            if (still_buf[i] > win_max)
                win_max = still_buf[i];
            win_sum += still_buf[i];
        }

        if ((win_max - win_min) < 0.05f)//噪声只有 0.003，峰峰值小于 0.05 才算真没动
            imu->basic_speed += (win_sum / 32.0f - imu->basic_speed) * 0.0005f;//τ 约 1 秒
    }

    if (fabsf(gyro_speed) < 0.03f)
        gyro_speed = 0.0f;
    imu->yaw = wrap_angle(imu->yaw + (gyro_speed + last_gyro_speed) * 0.5f * GYRO_DT_SEC);
    last_gyro_speed = gyro_speed;
}

void Imu_ClearYaw(Imu_100A *imu)
{
    imu->yaw = 0.0f;
    last_gyro_speed = 0.0f;
}

void Imu_SendRad(Imu_100A *imu)
{
    float_u8 angle;

    if (imu->huart_master->gState != HAL_UART_STATE_READY)
    {
        return;
    }
    //角度转弧度
    AngleToRad(imu->yaw, &angle.f);
    imu->tx[0] = 0x1AU;
    for (uint8_t i = 0U; i < 4U; i++)
    {
        imu->tx[i + 1U] = angle.u8[i];
    }
    imu->tx[5] = My_CrcSum(&imu->tx[1], 4U);
    imu->tx[6] = 0xA1U;
    (void)HAL_UART_Transmit_DMA(imu->huart_master, imu->tx, sizeof(imu->tx));
}

//陀螺收包 / 主控清零
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == imu_100A.huart)
    {
        if (Size > 0)
        {
            (void)WriteBuffer(&imu_100A.ring, imu_100A.rx, Size);
            osSemaphoreRelease(RxsuccessHandle);
        }
        HAL_UARTEx_ReceiveToIdle_DMA(imu_100A.huart, imu_100A.rx, sizeof(imu_100A.rx));
        __HAL_DMA_DISABLE_IT(imu_100A.huart->hdmarx, DMA_IT_HT);
    }
    else if (huart == imu_100A.huart_master)
    {
        //主控清零 A5 5A 01 FE：先在收到的字节里找，前面带没带哑字节都能认
        for (uint8_t i = 0U; i + 4U <= Size; i++)
        {
            if ((imu_100A.clear_rx[i] == 0xA5U) && (imu_100A.clear_rx[i + 1U] == 0x5AU) &&
                (imu_100A.clear_rx[i + 2U] == 0x01U) && (imu_100A.clear_rx[i + 3U] == 0xFEU))
            {
                osSemaphoreRelease(ClearYawHandle);
                break;
            }
        }
        HAL_UARTEx_ReceiveToIdle_DMA(imu_100A.huart_master, imu_100A.clear_rx, sizeof(imu_100A.clear_rx));
        __HAL_DMA_DISABLE_IT(imu_100A.huart_master->hdmarx, DMA_IT_HT);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == imu_100A.huart)
    {
        HAL_UARTEx_ReceiveToIdle_DMA(imu_100A.huart, imu_100A.rx, sizeof(imu_100A.rx));
        __HAL_DMA_DISABLE_IT(imu_100A.huart->hdmarx, DMA_IT_HT);
    }
    else if (huart == imu_100A.huart_master)
    {
        HAL_UARTEx_ReceiveToIdle_DMA(imu_100A.huart_master, imu_100A.clear_rx, sizeof(imu_100A.clear_rx));
        __HAL_DMA_DISABLE_IT(imu_100A.huart_master->hdmarx, DMA_IT_HT);
    }
}
