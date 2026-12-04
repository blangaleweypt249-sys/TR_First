#include "Handle.h"
#include "usart.h"
#include <string.h>

static uint8_t handle_stream[64];
static uint16_t handle_stream_len;
uint8_t receive_handle[25];

HandleData handle_data;
bool handle_lock;
static uint32_t handle_last_tick;   //上一帧时间
static uint8_t handle_sync_num;     //上电/重连后还要对齐几帧

HandleKey handle_key[22U];

int16_t handle_value[4]; // 测试遥控数据

//链路超过 400ms 没有有效帧就算断了，这是遥控在线判断的唯一依据
uint8_t Handle_Link(void)
{
    return (HAL_GetTick() - handle_last_tick) < 400U;
}

//离上一帧多久了，单位 ms
uint32_t Handle_Gap(void)
{
    return HAL_GetTick() - handle_last_tick;
}

//松开那一拍触发一次
uint8_t Handle_KeyRelease(HandleKeyId id)
{
    if (!Handle_Link())//链路断了只对齐状态，不报边沿，免得回来补一个假动作
    {
        handle_key[id].state = handle_key[id].key;
        return 0U;
    }

    if (handle_key[id].key == 1U)
    {
        handle_key[id].state = 1U;
        return 0U;
    }
    if (handle_key[id].state == 1U)
    {
        handle_key[id].state = 0U;
        return 1U;
    }
    return 0U;
}

//状态一变触发一次
uint8_t Handle_KeyChange(HandleKeyId id)
{
    if (!Handle_Link())//同上
    {
        handle_key[id].state = handle_key[id].key;
        return 0U;
    }

    if (handle_key[id].key != handle_key[id].state)
    {
        handle_key[id].state = handle_key[id].key;
        return 1U;
    }
    return 0U;
}

void Handle_RxFeed(const uint8_t *data, uint16_t size)
{
    while (size--)
    {
        if (handle_stream_len >= sizeof(handle_stream))
        {
            handle_stream_len = 0;
        }

        handle_stream[handle_stream_len++] = *data++;

        while (handle_stream_len >= HANDLE_FRAME_SIZE)
        {
            if (handle_stream[0] == 0xAA &&
                handle_stream[HANDLE_FRAME_SIZE - 1U] == 0xBB)
            {
                (void)osMessageQueuePut(handleQueueHandle,handle_stream, 0U, 0U);
                handle_stream_len -= HANDLE_FRAME_SIZE;
                memmove(handle_stream,&handle_stream[HANDLE_FRAME_SIZE],handle_stream_len);
            }
            else
            {
                memmove(handle_stream,&handle_stream[1],--handle_stream_len);
            }
        }
    }
}

void Handle_Analysis(uint8_t *data)
{
    uint16_t crc = 0;

    if (data[0] == 0xAA && data[HANDLE_FRAME_SIZE - 1U] == 0xBB)
    {
        for (uint8_t i = 1; i <= HANDLE_FRAME_SIZE - 3U; i++)
        {
            crc += data[i];
        }

        if ((crc & 0xFF) == data[HANDLE_FRAME_SIZE - 2U])
        {
            // 遥控器已经发的是 -1000 到 1000
            memcpy(&handle_data.x, &data[1], sizeof(float));
            memcpy(&handle_data.y, &data[5], sizeof(float));
            memcpy(&handle_data.x2, &data[9], sizeof(float));
            memcpy(&handle_data.y2, &data[13], sizeof(float));
            memcpy(handle_data.shoulder, &data[17], 2);

            //摇杆值必须落在 ±1000 内，顺便挡掉 NaN；乱码凑出来的 float 基本都过不了这一关
            if (!(handle_data.x >= -1000.0f && handle_data.x <= 1000.0f)) return;
            if (!(handle_data.y >= -1000.0f && handle_data.y <= 1000.0f)) return;

            handle_value[0] = (int16_t)handle_data.x;
            handle_value[1] = (int16_t)handle_data.y;
            handle_value[2] = handle_data.shoulder[0];
            handle_value[3] = handle_data.shoulder[1];

            memset(handle_data.up_key, 0, sizeof(handle_data.up_key));
            memset(handle_data.left_key, 0, sizeof(handle_data.left_key));
            memset(handle_data.right_key, 0, sizeof(handle_data.right_key));
            for (uint8_t i = 0; i < 22U; i++)
            {
                uint8_t pressed = (uint8_t)((data[19U + (i >> 3)] >> (i & 7U)) & 1U);
                handle_key[i].key = pressed;
                if (i < 6U)
                    handle_data.up_key[i] = pressed;        //顶部6个开关
                else if (i < 14U)
                    handle_data.left_key[i - 6U] = pressed;  //左半8个
                else
                    handle_data.right_key[i - 14U] = pressed;//右半8个
            }

            if (handle_data.num[0] >= 1000)
                handle_data.num[0] = 0;
            else
                handle_data.num[0]++;

            //遥控器上电或断线重连：头几帧只对齐按键电平，不然会被当成拨了一次开关
            if (handle_last_tick == 0U || HAL_GetTick() - handle_last_tick > 400U)
                handle_sync_num = 5U;
            handle_last_tick = HAL_GetTick();

            if (handle_sync_num != 0U)
            {
                handle_sync_num--;
                for (uint8_t i = 0; i < 22U; i++)
                    handle_key[i].state = handle_key[i].key;
            }
        }
    }
}


// int16_t Rock_trans(uint16_t rock) // 把遥控器数值映射到-1000到1000
// {
//     int16_t value = 0;

//     if (rock >= 2195)
//     {
//         value = (rock - 2195) * 1000.0f / (4095 - 2195);

//         if (value > 1000)
//             value = 1000;
//     }
//     else if (rock < 1900)
//     {
//         value = -(1900 - rock) * 1000.0f / 1900;

//         if (value < -1000)
//             value = -1000;
//     }

//     return value;
// }
