#ifndef __W5500_H__
#define __W5500_H__

#include "main.h"
#include "spi.h"

#define W5500_TX_MAX 128U//回传帧最长：0x5A + 124 字节信息 + CRC16 + 0xA5

typedef struct
{
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    uint8_t version;      //0x04 正常
    uint8_t phy;          //PHYCFGR，位 0 是链路
    uint8_t online;       //500ms 内收到过合法帧
    uint8_t valid;        //500ms 内收到过 0x03 位姿
    uint8_t error;        //SPI 出错，NetTask 重初始化
    uint16_t peer_port;   //电脑发来的 UDP 源端口
    uint32_t frames;
    uint32_t drop;
    uint32_t tx_frames;
    uint32_t tx_drop;
    uint32_t last_ms;
    uint32_t pose_ms;
    uint32_t seq;
    uint64_t pose_us;
    int32_t x_mm;
    int32_t y_mm;
    int32_t z_mm;
    int32_t yaw_urad;
} W5500;

extern W5500 w5500;
extern uint8_t w5500_buf[8U + 64U];//收包缓冲，调试 watch

uint8_t W5500_Init(W5500 *w, SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port, uint16_t cs_pin);
uint8_t W5500_Poll(W5500 *w);
uint8_t W5500_Reopen(W5500 *w);
uint8_t W5500_Send(W5500 *w, const uint8_t *buf, uint16_t len);

#endif
