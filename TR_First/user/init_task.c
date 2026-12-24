#include "init_task.h"
#include "mymain.h"
#include "Up_control.h"
#include "Leg.h"
#include "usart.h"
#include "location_task.h"

volatile uint8_t boot_done;

//外设：电机结构体、三路 CAN、串口、flash
static void Periph_Init(void)
{
    Vesc_Init(&vesc_motor[0], &hfdcan1, 52);
    Vesc_Init(&vesc_motor[1], &hfdcan1, 51);
    Vesc_Init(&vesc_motor[2], &hfdcan1, 53);
    Vesc_Init(&vesc_motor[3], &hfdcan1, 54);

    // 舵初始化，4块小板各带1个2006
    DJI_Init(&helm_motor[0], &hfdcan1, DJI_M2006, 1, 1);
    DJI_Init(&helm_motor[1], &hfdcan1, DJI_M2006, 2, 1);
    DJI_Init(&helm_motor[2], &hfdcan1, DJI_M2006, 3, 1);
    DJI_Init(&helm_motor[3], &hfdcan1, DJI_M2006, 4, 1);

    Leg_Init();

    pid_init(&pid_CarAnale, 0.0f, 5.0f, 0.05f, 15.0f, 3.3f, 0.2f, 0.0f);
    //左侧 DT35 定距：pid 输出是 mm/s，函数里再除 1000 变 m/s
    pid_init(&pid_dt35_left, 0.0f, 2.0f, 0.0f, 0.3f, 2500.0f, 0.0f, 1.0f);
    pid_init(&pid_dt35_front, 0.0f, 4.0f, 0.0f, 0.8f, 4000.0f, 0.0f, 1.0f);
    //lidar 定位：x/y 位置环，输入 m，输出 m/s
    pid_init(&pid_lidar_x, 0.0f, 4.0f, 0.0f, 0.3f, 4.7f, 0.0f, 0.0f);
    pid_init(&pid_lidar_y, 0.0f, 3.0f, 0.0f, 0.3f, 2.5f, 0.0f, 0.0f);

    W25Q128_Init(&w25q128, &hspi1, SPI1_NSS_GPIO_Port, SPI1_NSS_Pin);

    WS2812B_Init(&ws2812b, WS2812B_LED_NUM);

    FDCAN1_Init();
    FDCAN2_Init();
    FDCAN3_Init();

    Leg_Clear();

    //三路串口：遥控、DT35、IMU
    Bsp_Uart_Init();
}

//初始化任务
void InitTask(void *argument)
{
    (void)argument;

    Periph_Init();

    osDelay(2000);//等电机上电完成，冷启动时电机比主控晚醒

    Up_Init();//机构零点、清错、使能

    Helm_Calibration();//舵轮回零，找光电门

    boot_done = 1U;//电机和机构都完成了


    osThreadExit();
}
