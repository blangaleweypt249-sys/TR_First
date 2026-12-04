#ifndef __HANDLE_H__
#define __HANDLE_H__

#include "main.h"
#include "stdint.h"
#include "cmsis_os2.h"
#include <stdbool.h>

#define HANDLE_FRAME_SIZE 25U

//新遥控一共 22 个键（Handle_26 只扫描 22 路，帧里 22~26 位恒为 0）
//位号就是遥控按键顺序：上排6个、左半8个、右半8个
typedef enum
{
    eKeyUp1 = 0,        //PC4 锁车
    eKeyUp2,            //PA7 空
    eKeyUp3,            //PA6 空
    eKeyUp4,            //PA3 空
    eKeyUp5,            //PA4 两个吸盘
    eKeyUp6,            //PC2 单侧松开
    eKeyLeft1 = 6,      //PB11 取地面一层
    eKeyLeft2,          //PB10 取地面二层
    eKeyLeft3,          //PB12 取灵石
    eKeyLeft4,          //PB13 机械臂回零
    eKeyLeft5,          //PB14 交接
    eKeyLeft6,          //PB15 空
    eKeyLeft7,          //PD8 取天空
    eKeyLeft8,          //PD9 后腿 0/14
    eKeyRight1 = 14,    //PE4 取大地
    eKeyRight2,         //PE3 取天空块
    eKeyRight3,         //PE1 取灵石
    eKeyRight4,         //PE0 对准斜坡
    eKeyRight5,         //PB7 斜坡吸附
    eKeyRight6,         //PD2 竖直摆放
    eKeyRight7,         //PB5 滑台
    eKeyRight8,         //PB6 一键回零
}HandleKeyId;

typedef struct
{
    uint8_t key;    //当前电平
    uint8_t state;  //上次处理过的电平
}HandleKey;

extern HandleKey handle_key[22U];

uint8_t Handle_KeyRelease(HandleKeyId id);  //松开那一拍触发一次
uint8_t Handle_KeyChange(HandleKeyId id);   //状态一变触发一次
uint8_t Handle_Link(void);                  //1 遥控在线：400ms 内有有效帧
uint32_t Handle_Gap(void);                  //离上一帧多久了，单位 ms

typedef struct 
{
  float x;
  float y;
  float x2;
  float y2;
  uint8_t up_key[6];
  uint8_t left_key[8];
  uint8_t right_key[8];
  uint8_t shoulder[2];    //肩键只有 0/1：1 按下
  int num[3];
}HandleData;

void Handle_Analysis(uint8_t *data);
void Handle_RxFeed(const uint8_t *data, uint16_t size);
//int16_t Rock_trans(uint16_t rock);

extern uint8_t receive_handle[25];
extern osMessageQueueId_t handleQueueHandle;
extern HandleData handle_data;
extern bool handle_lock;
extern int16_t handle_value[4]; // 测试遥控数据

#endif
