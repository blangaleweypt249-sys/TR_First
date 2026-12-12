#include "net_task.h"
#include "mymain.h"
#include "init_task.h"
#include "W5500.h"

Lidar lidar;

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
            ready = W5500_Init(&w5500, &hspi6, W5500_CS_GPIO_Port, W5500_CS_Pin);

        lidar.x = w5500.x_mm / 1000.0f;
        lidar.y = w5500.y_mm / 1000.0f;
        lidar.z = w5500.z_mm / 1000.0f;
        lidar.yaw = (float)w5500.yaw_urad / 1000000.0f;
        lidar.valid = w5500.valid;
        lidar.last_ms = w5500.pose_ms;//100Hz 位姿，定位里按这个判超时

        osDelay(ready ? 5U : 100U); 
    }
}
