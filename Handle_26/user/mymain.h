#ifndef __MYMAIN_H__
#define __MYMAIN_H__

#include "main.h"
#include "adc.h"
#include "cmsis_os.h"

typedef struct
{
    float x;          //摇杆1 左右 -1000~1000
    float y;          //摇杆1 上下
    float x2;         //摇杆2 左右
    float y2;         //摇杆2 上下
    uint8_t shoulder[2]; //肩键：0 空闲 1 按下 2 下拨
    uint16_t vbat;    //电池分压原始值
    uint8_t key[22];  //22 个按键，1 按下
} remote_data;

extern volatile remote_data remoteData;
extern volatile int16_t adcBuffer[7];

void ScanTask(void *argument);
void TransmitTask(void *argument);
void Beep_Request(void);

#endif
