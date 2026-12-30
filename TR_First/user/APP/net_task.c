#include "net_task.h"
#include "mymain.h"
#include "init_task.h"
#include "W5500.h"
#include "WpLib.h"
#include "Up_control.h"
#include "helm_chassis.h"
#include "chassis_task.h"
#include "location_task.h"
#include "imu_100A.h"
#include "Handle.h"
#include <string.h>

Lidar lidar;
uint8_t w5500_tx_buf[W5500_TX_MAX];//0x5A + 124 字节信息 + CRC16 + 0xA5
static uint32_t net_tx_ms;
static uint32_t net_retry_ms;
static uint32_t net_reopen_ms;

//回传目标速度、区域、状态、舵轮、VESC、IMU、两臂目标、遥控和雷达坐标，小端
static void Net_SendReport(void)
{
    uint16_t crc;
    uint32_t keys = 0U;
    uint8_t region = 0U;

    if (lidar.valid == 0U)
        region = 2U;//雷达无效，区域未知
    else if (Locate_RampOn(lidar.x, lidar.y))
        region = 1U;//斜坡
    else
        region = 0U;//地面

    w5500_tx_buf[0] = 0x5AU;

    //车体目标速度：vx/vy m/s，vw rad/s
    memcpy(&w5500_tx_buf[1], &body_speed.vx, sizeof(float));
    memcpy(&w5500_tx_buf[5], &body_speed.vy, sizeof(float));
    memcpy(&w5500_tx_buf[9], &body_speed.vw, sizeof(float));
    w5500_tx_buf[13] = region;
    w5500_tx_buf[14] = (uint8_t)locate_mode;
    w5500_tx_buf[15] = Locate_SkyDir();

    //舵向实际角度（度，-180~180）、C610 电流原始值（A = raw * 0.001），轮向 VESC 机械转速 rpm、电流 A
    for (uint8_t i = 0U; i < 4U; i++)
    {
        float angle = wrap_angle(helm_motor[i].Feedback_angle);

        memcpy(&w5500_tx_buf[16U + i * 4U], &angle, sizeof(float));
        memcpy(&w5500_tx_buf[32U + i * 2U], &helm_motor[i].Feedback_current, sizeof(int16_t));
        memcpy(&w5500_tx_buf[40U + i * 4U], &vesc_motor[i].feedback.rpm, sizeof(float));
        memcpy(&w5500_tx_buf[56U + i * 4U], &vesc_motor[i].feedback.current, sizeof(float));
    }

    //IMU 角度，弧度
    memcpy(&w5500_tx_buf[72], &Imu_angle, sizeof(Imu_angle));

    //机械臂目标：先左臂 4 个再右臂 4 个，1 号度、2~4 号弧度
    memcpy(&w5500_tx_buf[76], left_arm.target, sizeof(left_arm.target));
    memcpy(&w5500_tx_buf[92], right_arm.target, sizeof(right_arm.target));

    //遥控：当前电平位图，bit0~21 对应 HandleKeyId，bit31 在线
    for (uint8_t i = 0U; i < 22U; i++)
    {
        if (handle_key[i].key != 0U)
            keys |= 1UL << i;
    }
    if (Handle_Link() != 0U)
        keys |= 1UL << 31;
    memcpy(&w5500_tx_buf[108], &keys, sizeof(keys));

    //雷达坐标：x/y m，yaw rad；valid=0 时坐标是最后收到的旧值
    memcpy(&w5500_tx_buf[112], &lidar.x, sizeof(float));
    memcpy(&w5500_tx_buf[116], &lidar.y, sizeof(float));
    memcpy(&w5500_tx_buf[120], &lidar.yaw, sizeof(float));
    w5500_tx_buf[124] = lidar.valid;

    crc = crc16(&w5500_tx_buf[1], 124U);
    w5500_tx_buf[125] = (uint8_t)crc;
    w5500_tx_buf[126] = (uint8_t)(crc >> 8);
    w5500_tx_buf[127] = 0xA5U;

    W5500_Send(&w5500, w5500_tx_buf, sizeof(w5500_tx_buf));
}

//W5500：没配好就 100ms 探一次，配好后 5ms 轮询收包
void NetTask(void *argument)
{
    (void)argument;
    bool ready = false;

    while (boot_done == 0U)//等外设和机构初始化完成
        osDelay(10);

    for (;;)
    {
        if (ready)
            ready = W5500_Poll(&w5500);
        else
        {
            ready = W5500_Init(&w5500, &hspi6, W5500_CS_GPIO_Port, W5500_CS_Pin);
            net_retry_ms = HAL_GetTick();
            net_reopen_ms = net_retry_ms;
        }

        lidar.x = w5500.x_mm / 1000.0f;
        lidar.y = w5500.y_mm / 1000.0f;
        lidar.z = w5500.z_mm / 1000.0f;
        lidar.yaw = (float)w5500.yaw_urad / 1000000.0f;
        lidar.valid = w5500.valid;
        lidar.last_ms = w5500.pose_ms;//100Hz 位姿，定位里按这个判超时

        if (ready && w5500.online != 0U)
        {
            net_retry_ms = HAL_GetTick();//在线就一直刷新重试起点
            net_reopen_ms = net_retry_ms;
        }
        else if (ready)
        {
            if ((w5500.phy & 1U) == 0U)
            {
                net_retry_ms = HAL_GetTick();//链路没通先等 PHY 协商，不能反复复位
                net_reopen_ms = net_retry_ms;
            }
            else
            {
                //链路通但一直没合法帧：先每 200ms 轻量重开 socket，1s 还不行再硬复位重初始化
                if ((uint32_t)(HAL_GetTick() - net_retry_ms) >= 200U &&
                    (uint32_t)(HAL_GetTick() - net_reopen_ms) >= 200U)
                {
                    if (W5500_Reopen(&w5500) == 0U)
                        ready = false;
                    net_reopen_ms = HAL_GetTick();
                }

                if (ready && (uint32_t)(HAL_GetTick() - net_retry_ms) >= 1000U)
                {
                    ready = false;
                    net_retry_ms = HAL_GetTick();
                }
            }
        }

        if (ready && w5500.online != 0U && w5500.peer_port != 0U &&
            (uint32_t)(HAL_GetTick() - net_tx_ms) >= 50U)//20Hz 回传
        {
            net_tx_ms = HAL_GetTick();
            Net_SendReport();
        }

        osDelay(ready ? 5U : 100U); 
    }
}
