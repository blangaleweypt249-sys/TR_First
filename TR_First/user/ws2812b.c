#include "ws2812b.h"

//一个位一项 CCR，末尾多留 80 项低电平给灯带复位
static uint16_t ws2812b_buf[WS2812B_LED_NUM * 24U + 80U];
static uint8_t ws2812b_color[WS2812B_LED_NUM][3];

WS2812B ws2812b;

//一个字节铺成 8 个 CCR 值，高位在前
static void WS2812B_Encode(uint16_t *buf, uint8_t data)
{
    for (uint8_t bit = 0U; bit < 8U; bit++)
    {
        if ((data & (0x80U >> bit)) != 0U)
            buf[bit] = ws2812b.high;
        else
            buf[bit] = ws2812b.low;
    }
}

void WS2812B_Init(WS2812B *ws, uint16_t leds)
{
    uint32_t period = (uint32_t)htim16.Init.Period + 1U;//一位 1.25us

    ws->htim = &htim16;
    ws->leds = leds;
    ws->buf = ws2812b_buf;
    ws->len = (uint16_t)(leds * 24U + 80U);

    //0 码占 28%，1 码占 56%
    ws->low = (uint16_t)((period * 28U) / 100U);
    ws->high = (uint16_t)((period * 56U) / 100U);

    SET_BIT(TIM16->CCER, TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC1NP);//CH1N 使能，且和 CH1 同相
    __HAL_TIM_MOE_ENABLE(&htim16);
    TIM16->CCR1 = 0U;
}

void WS2812B_SetPixel(WS2812B *ws, uint16_t i, uint8_t r, uint8_t g, uint8_t b)
{
    if (i >= ws->leds)
        return;

    ws2812b_color[i][0] = g;
    ws2812b_color[i][1] = r;
    ws2812b_color[i][2] = b;
}

void WS2812B_SetAll(WS2812B *ws, uint8_t r, uint8_t g, uint8_t b)
{
    for (uint16_t i = 0U; i < ws->leds; i++)
    {
        WS2812B_SetPixel(ws, i, r, g, b);
    }
}

void WS2812B_Clear(WS2812B *ws)
{
    WS2812B_SetAll(ws, 0U, 0U, 0U);
}

//一帧发完再补 80 项低电平复位，DMA 走完才返回
void WS2812B_Show(WS2812B *ws)
{
    DMA_HandleTypeDef *hdma = ws->htim->hdma[TIM_DMA_ID_CC1];
    uint16_t n = 0U;

    for (uint16_t i = 0U; i < ws->leds; i++)
    {
        WS2812B_Encode(&ws->buf[n], ws2812b_color[i][0]);//G
        n += 8U;
        WS2812B_Encode(&ws->buf[n], ws2812b_color[i][1]);//R
        n += 8U;
        WS2812B_Encode(&ws->buf[n], ws2812b_color[i][2]);//B
        n += 8U;
    }

    for (; n < ws->len; n++)//末尾拉低，给灯带复位
        ws->buf[n] = 0U;

    TIM16->CCR1 = 0U;
    TIM16->CNT = 0U;
    __HAL_TIM_ENABLE_DMA(ws->htim, TIM_DMA_CC1);
    (void)HAL_DMA_Start(hdma, (uint32_t)ws->buf, (uint32_t)&TIM16->CCR1, ws->len);
    __HAL_TIM_ENABLE(ws->htim);

    (void)HAL_DMA_PollForTransfer(hdma, HAL_DMA_FULL_TRANSFER, 10U);

    __HAL_TIM_DISABLE(ws->htim);
    __HAL_TIM_DISABLE_DMA(ws->htim, TIM_DMA_CC1);
    TIM16->CCR1 = 0U;
}
