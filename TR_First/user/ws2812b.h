#ifndef __WS2812B_H__
#define __WS2812B_H__

#include "main.h"

#define WS2812B_LED_NUM 20U

//WS2812B 灯带：软件模拟 PWM，数据脚 PC6(LED)
typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
    uint8_t *buf;           //GRB，3 字节一盏
    uint16_t leds;
    uint32_t t0h;           //0 码高电平周期数
    uint32_t t0l;
    uint32_t t1h;           //1 码高电平周期数
    uint32_t t1l;
}WS2812B;

extern WS2812B ws2812b;

void WS2812B_Init(WS2812B *ws, GPIO_TypeDef *port, uint16_t pin);
void WS2812B_SetPixel(WS2812B *ws, uint16_t i, uint8_t r, uint8_t g, uint8_t b);
void WS2812B_SetAll(WS2812B *ws, uint8_t r, uint8_t g, uint8_t b);
void WS2812B_Clear(WS2812B *ws);
void WS2812B_Show(WS2812B *ws);     //发一帧：GRB，高位在前

#endif
