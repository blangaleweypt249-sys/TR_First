#include "ws2812b.h"

static uint8_t ws2812b_buf[WS2812B_LED_NUM * 3U];

WS2812B ws2812b;

//空转 cycles 个内核周期，给 WS2812B 数位用
static void WS2812B_Delay(uint32_t cycles)
{
    uint32_t start = DWT->CYCCNT;

    while ((DWT->CYCCNT - start) < cycles)
    {
    }
}

void WS2812B_Init(WS2812B *ws, GPIO_TypeDef *port, uint16_t pin)
{
    GPIO_InitTypeDef gpio = {0};

    ws->port = port;
    ws->pin = pin;
    ws->buf = ws2812b_buf;
    ws->leds = WS2812B_LED_NUM;

    //400ns / 850ns / 800ns / 450ns 换成内核周期数
    ws->t0h = (uint32_t)((uint64_t)SystemCoreClock * 400U / 1000000000ULL);
    ws->t0l = (uint32_t)((uint64_t)SystemCoreClock * 850U / 1000000000ULL);
    ws->t1h = (uint32_t)((uint64_t)SystemCoreClock * 800U / 1000000000ULL);
    ws->t1l = (uint32_t)((uint64_t)SystemCoreClock * 450U / 1000000000ULL);

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    gpio.Pin = pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(port, &gpio);
    HAL_GPIO_WritePin(ws->port, ws->pin, GPIO_PIN_RESET);
}

void WS2812B_SetPixel(WS2812B *ws, uint16_t i, uint8_t r, uint8_t g, uint8_t b)
{
    if (i >= ws->leds)
        return;

    ws->buf[i * 3U] = g;
    ws->buf[i * 3U + 1U] = r;
    ws->buf[i * 3U + 2U] = b;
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

//软件模拟 PWM：一位 1.25us，一帧发完再补 300us 以上低电平复位
void WS2812B_Show(WS2812B *ws)
{
    uint32_t primask = __get_PRIMASK();
    uint8_t *p = ws->buf;

    __disable_irq();//发帧期间不能让中断打断数位

    for (uint16_t i = 0U; i < ws->leds; i++)
    {
        for (uint8_t c = 0U; c < 3U; c++)
        {
            uint8_t data = *p++;

            for (uint8_t bit = 0x80U; bit != 0U; bit >>= 1U)
            {
                ws->port->BSRR = ws->pin;//高电平

                if ((data & bit) != 0U)
                {
                    WS2812B_Delay(ws->t1h);
                    ws->port->BSRR = (uint32_t)ws->pin << 16U;
                    WS2812B_Delay(ws->t1l);
                }
                else
                {
                    WS2812B_Delay(ws->t0h);
                    ws->port->BSRR = (uint32_t)ws->pin << 16U;
                    WS2812B_Delay(ws->t0l);
                }
            }
        }
    }

    __set_PRIMASK(primask);

    HAL_Delay(1);//帧尾低电平复位，300us 以上
}
