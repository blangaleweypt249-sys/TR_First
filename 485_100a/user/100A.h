#ifndef GYRO_100A_H
#define GYRO_100A_H

#include "WpLib.h"
#include "cmsis_os.h"
#include "usart.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    //外设
    UART_HandleTypeDef *huart;         //陀螺 USART1
    UART_HandleTypeDef *huart_master;  //主控 USART3
    RingBuffer_t ring;                 //陀螺收包缓存
    uint8_t ring_buf[128];             //收包缓存区
    uint8_t rx[8];                     //陀螺 DMA 收包
    uint8_t clear_rx[8];               //主控清零帧，留余量
    uint8_t tx[7];                     //发主控的角度帧

    //最近一次数据
    int32_t orginal_speed;
    int16_t orginal_temp;
    float basic_speed;                 //零偏
    float gyro_speed;                  //角速度，°/s
    float gyro_temp;                   //温度，°C
    float yaw;                         //积分角度，度
    int num[3];                        //在线检测
}Imu_100A;

extern Imu_100A imu_100A;

//收发和任务之间的信号量，freertos.c 里创建
extern osSemaphoreId_t RxsuccessHandle;
extern osSemaphoreId_t ClearYawHandle;

void Imu_Init(Imu_100A *imu, UART_HandleTypeDef *huart, UART_HandleTypeDef *huart_master);
bool Imu_ReadData(Imu_100A *imu, const uint8_t data[8]);
bool Imu_Calibration(Imu_100A *imu);
void Imu_Calc(Imu_100A *imu);
void Imu_ClearYaw(Imu_100A *imu);
void Imu_SendRad(Imu_100A *imu);

#endif
