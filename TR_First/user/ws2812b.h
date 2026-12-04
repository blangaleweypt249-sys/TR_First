#ifndef __WS2812B_H__
#define __WS2812B_H__

#include "main.h"
#include "tim.h"

#define WS2812B_LED_NUM 28U

//WS2812B 灯带：TIM16_CH1N 出 PWM 波形，DMA 搬 CCR，数据脚 PB6
//TIM16 / PB6 / DMA1_Stream6 在 CubeMX 里配，生成代码在 tim.c
typedef struct
{
    TIM_HandleTypeDef *htim;
    uint16_t leds;          //灯珠数
    uint16_t *buf;          //一个位一项，直接写 CCR1
    uint16_t len;           //一帧多少项，末尾 80 项是复位
    uint16_t low;           //0 码的 CCR
    uint16_t high;          //1 码的 CCR
}WS2812B;

extern WS2812B ws2812b;

void WS2812B_Init(WS2812B *ws, uint16_t leds);
void WS2812B_SetPixel(WS2812B *ws, uint16_t i, uint8_t r, uint8_t g, uint8_t b);
void WS2812B_SetAll(WS2812B *ws, uint8_t r, uint8_t g, uint8_t b);
void WS2812B_Clear(WS2812B *ws);
void WS2812B_Show(WS2812B *ws);     //一帧：GRB，高位在前

#endif
