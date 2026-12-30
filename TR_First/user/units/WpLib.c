#include "WpLib.h"
#include "dt35.h"
#include <math.h>
#include <string.h>

#define MIN_LENGTH 8U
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

float wrap_pi(float angle)
{
    if (angle > PI || angle < -PI)
    {
        angle = fmodf(angle, 2.0f * PI);
        if (angle > PI)
        {
            angle -= 2.0f * PI;
        }
        else if (angle < -PI)
        {
            angle += 2.0f * PI;
        }
    }
    return angle;
}

float wrap_angle(float angle)
{
    if (angle > 180.0f || angle < -180.0f)
    {
        angle = fmodf(angle, 360.0f);
        if (angle > 180.0f)
        {
            angle -= 360.0f;
        }
        else if (angle < -180.0f)
        {
            angle += 360.0f;
        }
    }
    return angle;
}

void Min_Angle(float *delta, float *speed)
{
    if (*delta > ((PI / 2.0f)+(2.0f * PI / 180.0f)))
    {
        *delta -= PI;
        *speed *= -1.0f;
    }
    else if (*delta < -((PI / 2.0f)+(2.0f * PI / 180.0f)))
    {
        *delta += PI;
        *speed *= -1.0f;
    }
    else
    {
        *speed *= 1.0f;
    }
}

//最小yaw角优化
float Min_Angle_Target(float actual, float target)
{
    if (actual - target > PI)
        target += 2.0f * PI;
    else if (actual - target < -PI)
        target -= 2.0f * PI;

    return target;
}

//一阶低通：输出 = 上次输出 + (输入 - 上次输出) * k，k 越小越平滑
float smooth(float input, float *last, float k)
{
    *last += (input - *last) * k;

    return *last;
}

void RingBuffer_Init(RingBuffer_t *rb, uint8_t *buf, uint16_t size)
{
    rb->buffer = buf;
    rb->size = size;
    rb->readIndex = 0U;
    rb->writeIndex = 0U;
}

void AddReadIndex(RingBuffer_t *rb, uint16_t length)
{
    uint16_t newIndex = (uint16_t)(rb->readIndex + length);
    rb->readIndex = newIndex % rb->size;
}

uint8_t ReadBuffer(RingBuffer_t *rb, uint16_t i)
{
    uint16_t index = i % rb->size;
    return rb->buffer[index];
}

uint16_t GetBufferLength(RingBuffer_t *rb)
{
    uint16_t readIndex = rb->readIndex;
    uint16_t writeIndex = rb->writeIndex;

    if (writeIndex == readIndex)
    {
        return 0U;
    }

    if ((writeIndex + 1U == readIndex) || (writeIndex == rb->size - 1U && readIndex == 0U))
    {
        return rb->size;
    }

    if (readIndex <= writeIndex)                                     
    {
        return writeIndex - readIndex;
    }
    else
    {
        return rb->size - readIndex + writeIndex;
    }
}

uint16_t GetRemain(RingBuffer_t *rb)
{
    return rb->size - GetBufferLength(rb);
}

uint8_t WriteBuffer(RingBuffer_t *rb, uint8_t *data, uint16_t length)
{
    // 剩余空间不够写
    // GetRemain 包含预留位，因此相等时也不能写入
    if (GetRemain(rb) <= length)
    {
        return 0U; // 丢弃此帧
    }

    if (rb->writeIndex + length < rb->size)
    {
        memcpy(rb->buffer + rb->writeIndex, data, length);
        rb->writeIndex += length;
    }
    else
    {
        uint16_t firstLength = rb->size - rb->writeIndex;
        memcpy(rb->buffer + rb->writeIndex, data, firstLength);
        memcpy(rb->buffer, data + firstLength, length - firstLength);
        rb->writeIndex = length - firstLength;
    }
    return (uint8_t)length; 
}

void RingBuffer_Clear(RingBuffer_t *rb)
{
    rb->readIndex = 0U;
    rb->writeIndex = 0U;
}

// 取一个字节，队列空返回0
uint8_t RingBuffer_Pop(RingBuffer_t *rb, uint8_t *data)
{
    if (rb->readIndex == rb->writeIndex)
    {
        return 0U;
    }
    *data = rb->buffer[rb->readIndex];
    AddReadIndex(rb, 1U);
    return 1U;
}

uint8_t FindTrueData(RingBuffer_t *rb, uint8_t *data)
{
    uint8_t crc;

    while (1)
    {
        if (GetBufferLength(rb) < MIN_LENGTH)
        {
            return 0U;
        }
        if(ReadBuffer(rb, rb->readIndex) != 0x80U)
        {
            AddReadIndex(rb, 1U);
            continue;
        }
        crc = 0U;
        for(uint8_t i=1U; i<5U; i++)
        {
            crc ^= ReadBuffer(rb, rb->readIndex + i);
        }
        if(crc != ReadBuffer(rb, rb->readIndex + 5U))
        {
            AddReadIndex(rb, 1U);
            continue;
        }

        for(uint8_t i=0U; i<8U; i++)
        {
            data[i] = ReadBuffer(rb, rb->readIndex + i);
        }
        AddReadIndex(rb, 8U);
        return 1U;
    }
}
