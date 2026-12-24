#include "WpLib.h"
#include "dt35.h"

#define PI 3.14159265358979323846f

uint8_t My_CrcSum(uint8_t *data, uint8_t len)//注意此处从0开始计算
{
    uint16_t crc = 0;
    for (uint8_t i = 0; i < len; i++)
    {
        crc += data[i];
    }
    crc &= 0xFF;
    return crc;
}

//CRC16：初始 0xFFFF，多项式 0xA001
uint16_t crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;

    for (size_t i = 0; i < length; i++)
    {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8U; j++)
        {
            if (crc & 0x0001U)
                crc = (crc >> 1) ^ 0xA001U;
            else
                crc >>= 1;
        }
    }
    return crc;
}

void RadToAngle(float rad, float *angle)
{
    *angle = rad * 180.0f / PI;
}

void AngleToRad(float angle, float *rad)
{
    *rad = angle * PI / 180.0f;
}

//一阶低通：输出 = 上次输出 + (输入 - 上次输出) * k，k 越小越平滑
float smooth(float input, float *last, float k)
{
    *last += (input - *last) * k;

    return *last;
}
