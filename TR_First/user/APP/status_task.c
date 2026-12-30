#include "status_task.h"
#include "mymain.h"
#include "init_task.h"
#include "location_task.h"
#include "net_task.h"
#include "W5500.h"

Device_Offline_State_t Device_Offline_State;

bool Check_State(int *num, int timeout)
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

//灯语：断联红，遥控卡顿黄，DT35 定距蓝，lidar 定位粉，正常紫（雷达掉线才闪）
static void Led_Tick(void)
{
    static uint8_t led_color = 0xFFU;
    uint8_t color;

    if (Handle_Link() == 0U)        //400ms 没帧，断联
        color = 0U;                 //红
    else if (Handle_Gap() > 100U)   //100ms 没新帧，遥控卡顿/掉频
        color = 1U;                 //黄
    else if (Locate_Busy() != 0U && locate_source == eLocateByLidar)//lidar 定位中
        color = 4U;                 //粉
    else if (Locate_Busy() != 0U)   //DT35 定距中
        color = 2U;                 //蓝
    else
    {
        color = 3U;                 //紫
        if (lidar.valid == 0U && ((HAL_GetTick() / 250U) & 1U) != 0U)//雷达掉线就闪
            color = 6U;
    }

    if (color == led_color)
        return;

    if (color != led_color)
    {
        led_color = color;

        if (color == 0U)
            WS2812B_SetAll(&ws2812b, 32U, 0U, 0U);         //红
        else if (color == 1U)
            WS2812B_SetAll(&ws2812b, 32U, 32U, 0U);        //黄
        else if (color == 2U)
            WS2812B_SetAll(&ws2812b, 0U, 0U, 32U);         //蓝
        else if (color == 3U)
            WS2812B_SetAll(&ws2812b, 32U, 0U, 32U);        //紫 = 红 + 蓝
        else if (color == 4U)
            WS2812B_SetAll(&ws2812b, 32U, 8U, 16U);        //粉 = 红 + 一点蓝
        else
            WS2812B_SetAll(&ws2812b, 0U, 0U, 0U);          //灭
    }

    WS2812B_Show(&ws2812b);
}

//CAN 恢复 + 各外设掉线检测
void StatusTask(void *argument)
{
    (void)argument;

    while (boot_done == 0U)//等外设和机构初始化完成
        osDelay(10);

    for (;;)
    {
        RecoverCANBus();
        Device_Offline_State.w5500_offline = !w5500.online;

        Device_Offline_State.imu_state = Check_State(imu_num, STATE_TIMEOUT_COUNT);
        Device_Offline_State.dt35_state[0] = Check_State(dt35_front.dt35_num, STATE_TIMEOUT_COUNT);
        Device_Offline_State.dt35_state[1] = Check_State(dt35_back.dt35_num, STATE_TIMEOUT_COUNT);
        Device_Offline_State.dt35_state[2] = Check_State(dt35_left.dt35_num, STATE_TIMEOUT_COUNT);
        Device_Offline_State.dt35_state[3] = Check_State(dt35_right.dt35_num, STATE_TIMEOUT_COUNT);
        for (uint8_t i = 0; i < 4; i++)
        {
            //0为离线，1为在线
            Device_Offline_State.dji_2006_state[i] = Check_State(helm_motor[i].num, STATE_TIMEOUT_COUNT);
            Device_Offline_State.vesc_motor_state[i] = Check_State(vesc_motor[i].num, STATE_TIMEOUT_COUNT);
        }

        Led_Tick();//灯语

        osDelay(5);
    }
}
