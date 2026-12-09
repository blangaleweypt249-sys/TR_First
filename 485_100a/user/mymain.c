#include "mymain.h"
#include "WpLib.h"

//1 表示离线 0 表示在线，连续 timeout 次没新帧就判离线
static bool Check_State(int *num, int timeout)
{
    if (num[0] == num[1])
        num[2]++;
    else
    {
        num[2]--;
        if (num[2] < 0)
            num[2] = 0;
    }

    num[1] = num[0];

    if (num[2] >= timeout)
    {
        num[2] = timeout - 1;
        return true;
    }

    return false;
}

void ImuCalcTask(void *argument)
{
    uint8_t frame[8];
    bool has_new_angle;
    uint32_t last_tick_pa2 = 0;//记录PA2上一次翻转的时间

    (void)argument;

    for (;;)
    {
        if (osSemaphoreAcquire(RxsuccessHandle, osWaitForever) == osOK)
        {
            has_new_angle = false;
            if (osSemaphoreAcquire(ClearYawHandle, 0U) == osOK)
            {
                Imu_ClearYaw(&imu_100A);
                has_new_angle = true;
            }
            while (FindTrueData(&imu_100A.ring, frame) != 0U)
            {
                if (Imu_ReadData(&imu_100A, frame))
                {
                    //解析正常闪烁
                    if (osKernelGetTickCount() - last_tick_pa2 >= 500)
                    {
                        //HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_2);
                        last_tick_pa2 = osKernelGetTickCount();
                    }
                    if (Imu_Calibration(&imu_100A))//采样校准
                    {
                        Imu_Calc(&imu_100A);
                        has_new_angle = true;
                    }
                }
            }
            if (has_new_angle)
                osSemaphoreRelease(CalcOKHandle);
        }
        osDelay(1);
    }
}

void ImuTransTask(void *argument)
{
    uint32_t last_tick_pa1 = 0;//记录PA1上一次翻转的时间

    (void)argument;

    for (;;)
    {
        if (osSemaphoreAcquire(CalcOKHandle, osWaitForever) == osOK)
        {
            Imu_SendRad(&imu_100A);
            //发送正常闪烁
            if (osKernelGetTickCount() - last_tick_pa1 >= 500)
            {
                //HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_1);
                last_tick_pa1 = osKernelGetTickCount();
            }
        }
        osDelay(1);
    }
}

void StateCheckTask(void *argument)
{
    bool state;
    uint32_t last_tick_pa0 = 0;//记录PA0上一次翻转的时间

    (void)argument;

    for (;;)
    {
        state = Check_State(imu_100A.num, 10);
        if (state)
        {
            //离线则熄灭
            //HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_SET);
        }
        else
        {
            //在线则闪烁
            if (osKernelGetTickCount() - last_tick_pa0 >= 500)
            {
                //HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_0);
                last_tick_pa0 = osKernelGetTickCount();
            }
        }
        osDelay(5);
    }
}
